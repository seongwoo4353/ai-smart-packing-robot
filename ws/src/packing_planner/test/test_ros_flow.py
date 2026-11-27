"""ROS 2 통합 시험: planner + 가짜 인지 + 가짜 /pack 을 한 프로세스에 띄우고 실제 /order 토픽으로 주문한다.

ROS 가 source 되어 있고 packing_interfaces 가 빌드되어 있을 때만 실행된다 (아니면 건너뜀).
  source /opt/ros/jazzy/setup.bash && source ~/cobot2/ws/install/setup.bash
  cd ~/cobot2/ws/src/packing_planner && python3 -m pytest test/test_ros_flow.py -v
다른 ROS 프로그램과 섞이지 않게 별도 ROS_DOMAIN_ID 를 쓴다.
"""
import json
import os
import random
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("packing_interfaces.action")

from rclpy.executors import MultiThreadedExecutor          # noqa: E402
from rclpy.parameter import Parameter                      # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String                            # noqa: E402

from packing_interfaces.msg import PackingPlan             # noqa: E402
from packing_planner.packing_planner_node import PlannerNode  # noqa: E402
from packing_planner.sim_nodes import FakePack, FakePerception  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Harness:
    """노드 묶음 + 주문 보내기 + 결과 모으기."""

    def __init__(self, fail_at=-1, fail_reason="GRASP_FAILED", inventory=None, box_pose=None, auto_select=False):
        inv = json.dumps(inventory or {"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}, ensure_ascii=False)   # 실제 물건
        over = [Parameter("service_timeout_s", value=0.5), Parameter("pack_timeout_s", value=30.0),
                # 아래 시험들은 고른 상자 고정 규칙 기준. 상자 자동 선택(기본 true, 2026-11-27 오후)은 test_auto_select_* 에서
                Parameter("box.auto_select", value=auto_select)]
        if box_pose:                                        # 상자 위치는 실측 전 가정값이라 시험마다 바꿔 볼 수 있게
            over += [Parameter("box_pose.x", value=box_pose[0]), Parameter("box_pose.y", value=box_pose[1])]
        self.planner = PlannerNode(parameter_overrides=over)
        self.perception = FakePerception(parameter_overrides=[Parameter("default_inventory", value=inv)])
        self.pack = FakePack(parameter_overrides=[Parameter("step_s", value=0.05),
                                                  Parameter("fail_at", value=fail_at),
                                                  Parameter("fail_reason", value=fail_reason)])
        self.client = rclpy.create_node("test_client")
        self.order_pub = self.client.create_publisher(String, "/order", 10)
        self.previews, self.alerts = [], []
        self.client.create_subscription(PackingPlan, "/plan/preview", self.previews.append, LATCHED)
        self.client.create_subscription(String, "/alert", lambda m: self.alerts.append(json.loads(m.data)), 10)
        self.executor = MultiThreadedExecutor(num_threads=6)
        for n in (self.planner, self.perception, self.pack, self.client):
            self.executor.add_node(n)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self._wait(lambda: self.order_pub.get_subscription_count() > 0, 5, "/order 구독 연결")

    BOX_ID = {"small": "1", "medium": "2", "large": "2-1"}

    def order(self, items, order_id="T-1", box="medium"):
        """음성 노드와 같은 형식. box: small | medium | large (None = 상자 안 고름)."""
        msg = {"order_id": order_id, "order_status": "ok", "mode": "simple", "raw_text": "시험 주문",
               "items": [{"name": n, "count": c} for n, c in items.items()], "conditions": [], "question": ""}
        if box:
            msg.update(box=box, box_id=self.BOX_ID[box], box_source="ui")
        self.order_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))

    def _wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return
            time.sleep(0.05)
        raise AssertionError(f"시간 초과: {what} (alerts={self.alerts})")

    def wait_pack_success(self, timeout=30):
        self._wait(lambda: any(r.success for _, r in self.pack.history), timeout, "/pack 성공")

    def wait_alert(self, timeout=15):
        self._wait(lambda: self.alerts, timeout, "/alert")

    def close(self):
        if self.planner._busy.acquire(timeout=30):          # 처리 중인 주문이 끝난 뒤 정리
            self.planner._busy.release()
        self.executor.shutdown()
        for n in (self.planner, self.perception, self.pack, self.client):
            n.destroy_node()


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(150, 200))   # 다른 ROS 프로그램과 분리
    os.environ.pop("CYCLONEDDS_URI", None)                        # 64MB 버퍼 설정 없이 기본값으로
    os.environ["PACKING_PLANNER_CONFIG"] = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                                        "config")  # 소스의 시드 (설치본이 예전 것일 수 있음)
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def harness(request):
    h = Harness(**getattr(request, "param", {}))
    yield h
    h.close()


def test_order_to_pack_success(harness):
    harness.order({"빼빼로": 1, "마이쮸": 1})
    harness.wait_pack_success()
    plan, result = harness.pack.history[-1]
    assert result.success and len(plan.items) == 2 and plan.box_id in ("1", "2", "2-1")
    for it in plan.items:                                   # TCP 자세 대신 집기 위치 · 놓을 자리 · 쥐는 방향
        assert it.pick_pose.header.frame_id == "shelf" and it.pick_pose.pose.position.y < 0
        assert it.grip_axis_on_object in ("length", "width") and it.grip_axis_in_box in ("x", "y")
        assert 0 < it.gripper_grip_width_mm < it.gripper_open_width_mm <= 110
        assert it.place_center_mm.z == pytest.approx(it.placement_min_corner_mm.z)   # 바닥면 중심
    assert harness.previews and harness.previews[-1].order_id == "T-1"
    assert harness.alerts == []
    assert harness.pack.violations == []                     # 제어 쪽 check_tasks 로 본 goal 도 약속에 맞음


def test_real_set_all_four_in_box2(harness):
    """실제 4종 1개씩: 몽쉘은 세워 둔 채로, 빼빼로는 밀어서 세워 2호에 (2026-11-27)."""
    harness.order({"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}, box="medium")
    harness.wait_pack_success()
    plan, result = harness.pack.history[-1]
    assert result.success and plan.box_id == "2" and len(plan.items) == 4
    tipped = [it for it in plan.items if it.tipped]
    assert [it.product_id for it in tipped] == ["pepero_almond"] and tipped[0].tip_axis in ("length", "width")
    assert harness.pack.violations == [] and harness.alerts == []


def test_ui_box_choice_is_used(harness):
    harness.order({"빼빼로": 1}, box="small")
    harness.wait_pack_success()
    assert harness.pack.history[-1][0].box_id == "1"


def test_box_too_small_alert_and_no_switch(harness):
    """결정사항 2026-11-27: 고른 상자에 안 들어가면 바꾸지 않고 /alert box_too_small, 주문 중단."""
    harness.order({"오레오": 1}, box="small")
    harness.wait_alert()
    a = harness.alerts[0]
    assert a["kind"] == "box_too_small" and a["code"] == "BOX_TOO_SMALL" and a["order_id"] == "T-1"
    assert "더 큰 상자로 바꾸세요" in a["text"] and harness.pack.history == []


def test_box_not_selected_alert(harness):
    harness.order({"빼빼로": 1}, box=None)
    harness.wait_alert()
    assert harness.alerts[0]["kind"] == "box_not_selected" and harness.pack.history == []


@pytest.mark.parametrize("harness,items", [
    ({"fail_at": 1, "fail_reason": "GRASP_FAILED"}, {"빼빼로": 1, "오레오": 1, "마이쮸": 1}),
    # 막은 자리 말고 다른 자리로 옮겨야 하므로 상자 전체가 도달 범위 안에 있도록 상자를 가깝게 둔다.
    # 기본 가정값 (0.45, -0.30) 이면 2호 먼 쪽 절반이 724mm 밖이라 INVALID_PLAN 이 된다 (box_pose 실측 필요)
    ({"fail_at": 0, "fail_reason": "IK_FAILED", "box_pose": (0.25, -0.20)}, {"마이쮸": 1, "빼빼로": 1}),
], indirect=["harness"])
def test_pack_failure_then_replan(harness, items):
    # 2호(UI 선택). 막은 자리 때문에 남은 자리가 없으면 REPLAN_NO_SPACE → /alert 로 멈춘다 (아래 시험)
    harness.order(items, box="medium")
    harness.wait_pack_success()
    goals = [p for p, _ in harness.pack.history]
    assert len(goals) == 2 and not goals[0].is_replan and goals[1].is_replan
    assert harness.pack.violations == []
    first_fail = harness.pack.history[0][1]
    assert set(goals[1].fixed_instance_ids) == set(first_fail.completed_instance_ids)


@pytest.mark.parametrize("harness", [{"fail_at": 0, "fail_reason": "IK_FAILED"}], indirect=True)
def test_replan_no_space_in_small_box_sends_alert(harness):
    harness.order({"빼빼로": 1, "마이쮸": 1}, box="small")
    harness.wait_alert(timeout=30)
    assert harness.alerts[0]["code"] == "REPLAN_NO_SPACE" and harness.alerts[0]["kind"] == "plan_failed"
    assert len(harness.pack.history) == 1


def test_unknown_item_sends_alert(harness):
    harness.order({"계란": 2})
    harness.wait_alert()
    assert harness.alerts[0]["order_id"] == "T-1" and harness.alerts[0]["code"] == "UNKNOWN_PRODUCT"
    assert harness.pack.history == []


@pytest.mark.parametrize("harness", [{"auto_select": True}], indirect=True)
def test_auto_select_picks_smallest_box_without_user_choice(harness):
    """상자 자동 선택 (결정 2026-11-27 오후): 상자를 안 골라도 다 들어가는 가장 작은 상자 → /alert box_selected."""
    harness.order({"마이쮸": 1}, box=None)
    harness.wait_pack_success()
    plan = harness.previews[-1]
    assert plan.box_id == "1"
    assert [a["kind"] for a in harness.alerts] == ["box_selected"]
    assert harness.alerts[0]["text"].startswith("1호 상자를 사용합니다")
