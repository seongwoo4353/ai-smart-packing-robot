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

    def __init__(self, fail_at=-1, fail_reason="GRASP_FAILED", inventory=None, box_pose=None, db_source="seed",
                 class_names=None, auto_select=False, planner_params=None):
        inv = json.dumps(inventory or {"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}, ensure_ascii=False)   # 실제 물건
        over = [Parameter("service_timeout_s", value=0.5), Parameter("pack_timeout_s", value=30.0),
                Parameter("db.source", value=db_source),   # 네트워크와 무관하게: config 시드 = MongoDB 내보내기 (실제 DB 는 test_mongo_source)
                # 아래 시험들은 고른 상자 고정 규칙 기준. 상자 자동 선택(기본 true, 2026-11-27 오후)은 test_auto_select_* 에서
                Parameter("box.auto_select", value=auto_select)]
        # 아래 시험들은 확인 팝업 없이 · 한 goal 에 전부 (2026-11-28 흐름은 test_per_item_* · test_confirm_*)
        planner_params = {"confirm.required": False, "pack.per_item": False, **(planner_params or {})}
        if box_pose:                                        # 상자 위치는 실측 전 가정값이라 시험마다 바꿔 볼 수 있게
            over += [Parameter("box_pose.x", value=box_pose[0]), Parameter("box_pose.y", value=box_pose[1])]
        over += [Parameter(k, value=v) for k, v in (planner_params or {}).items()]
        self.planner = PlannerNode(parameter_overrides=over)
        self.perception = FakePerception(parameter_overrides=[
            Parameter("default_inventory", value=inv),
            Parameter("class_names", value=json.dumps(class_names or {}, ensure_ascii=False))])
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

    def problems(self):
        """주문 완료 알림(ORDER_DONE, 2026-11-29)을 뺀 알림."""
        return [a for a in self.alerts if a.get("code") != "ORDER_DONE"]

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
    os.environ["PACKING_PLANNER_CONFIG"] = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                        "data", "fixed")  # 시험 전용 고정 데이터 (conftest.py)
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
    assert result.success and len(plan.items) == 2 and plan.box_id in ("B001", "B002", "B003")
    for it in plan.items:                                   # TCP 자세 대신 집기 위치 · 놓을 자리 · 쥐는 방향
        assert it.pick_pose.header.frame_id == "shelf" and it.pick_pose.pose.position.y < 0
        assert it.grip_axis_on_object in ("length", "width") and it.grip_axis_in_box in ("x", "y")
        assert 0 < it.gripper_grip_width_mm < it.gripper_open_width_mm <= 110
        assert it.place_center_mm.z == pytest.approx(it.placement_min_corner_mm.z)   # 바닥면 중심
    assert harness.previews and harness.previews[-1].order_id == "T-1"
    assert harness.problems() == []
    assert harness.pack.violations == []                     # 제어 쪽 check_tasks 로 본 goal 도 약속에 맞음


def test_real_packable_set_in_box2(harness):
    """DB 실측 크기: 빼빼로 · 오레오 · 마이쮸 → 2호 (B002). 상자 ID 는 DB box_id."""
    harness.order({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, box="medium")
    harness.wait_pack_success()
    plan, result = harness.pack.history[-1]
    assert result.success and plan.box_id == "B002" and len(plan.items) == 3
    assert sorted(it.product_id for it in plan.items) == ["P001", "P002", "P003"]
    assert harness.pack.violations == [] and harness.problems() == []


def _has_mongo_uri():
    from packing_planner.mongo_source import find_mongo_uri
    try:
        import pymongo  # noqa: F401
    except ImportError:
        return False
    return bool(find_mongo_uri(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "db", ".env")))


@pytest.mark.skipif(not _has_mongo_uri(), reason="MONGO_URI 없음 (db/.env) 또는 pymongo 없음")
@pytest.mark.parametrize("harness", [{"db_source": "mongo"}], indirect=True)
def test_planner_reads_live_mongodb(harness):
    """계획 노드가 MongoDB(Atlas)에서 Product · Box 를 읽어 계획 (db.source = mongo, 기본값)."""
    harness.planner.set_parameters([__import__("rclpy").parameter.Parameter(
        "db.env_file", value=os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "db", ".env"))])
    harness.order({"빼빼로": 1, "마이쮸": 1}, box="small")
    harness.wait_pack_success(timeout=40)
    plan, result = harness.pack.history[-1]
    assert result.success and plan.box_id == "B001"
    assert harness.planner._catalog is not None and harness.planner._catalog.source == "mongo"


@pytest.mark.parametrize("harness", [{"class_names": {"P001": "peppero_almond", "P002": "OREO_original",
                                                     "P003": "jelly_red", "P004": "pie"}}], indirect=True)
def test_yolo_class_names_resolved_from_db(harness):
    """인지가 product_id 없이 YOLO 클래스 이름만 보내도 (peppero_almond 철자 포함) DB 상품으로 찾아 계획."""
    harness.order({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, box="medium")
    harness.wait_pack_success()
    plan, result = harness.pack.history[-1]
    assert result.success and sorted(it.product_id for it in plan.items) == ["P001", "P002", "P003"]


def test_pie_order_sends_alert(harness):
    """pie(몽쉘) 실측 235×202×58: RG2 로 다룰 수 없어 어느 상자에도 계획 실패 → /alert, /pack 안 보냄."""
    harness.order({"몽쉘": 1}, box="medium")
    harness.wait_alert()
    assert harness.alerts[0]["code"] == "BOX_TOO_SMALL" and harness.pack.history == []


def test_ui_box_choice_is_used(harness):
    harness.order({"빼빼로": 1}, box="small")
    harness.wait_pack_success()
    assert harness.pack.history[-1][0].box_id == "B001"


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


# 자리가 빠듯해야 하는 시나리오: 이전 설정(간격 6 · 손가락 10 · 방향 바꾸기 끔). 지금 기본 설정에서는 1호에 남는 자리가 있다
OLD_TIGHT = {"packing.tolerance_mm": 6.0, "packing.height_margin_mm": 6.0, "gripper.finger_clearance_mm": 10.0,
             "tipping.enabled": False}


@pytest.mark.parametrize("harness", [{"fail_at": 0, "fail_reason": "IK_FAILED", "planner_params": OLD_TIGHT}],
                         indirect=True)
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
    assert plan.box_id == "B001"                                  # MongoDB box_id (1호)
    assert [a["kind"] for a in harness.problems()] == ["box_selected"]
    assert harness.alerts[0]["text"].startswith("소(1호) 상자를 사용합니다")


# ---------------------------------------------------------------- 2026-11-28 흐름: 확인 팝업 · 물건 하나씩 · 남으면 다음 상자
@pytest.mark.parametrize("harness", [{"auto_select": True, "planner_params": {"pack.per_item": True}}], indirect=True)
def test_per_item_goals_one_by_one(harness):
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    harness.wait_pack_success()
    harness._wait(lambda: len(harness.pack.history) >= 2, 10, "물건 두 개 goal")
    goals = [p for p, _ in harness.pack.history]
    assert [len(g.items) for g in goals] == [1, 1]                   # 물건마다 goal 하나
    assert not goals[0].is_replan and goals[1].is_replan
    assert list(goals[1].fixed_instance_ids) == [goals[0].items[0].instance_id]   # 앞 물건은 이미 상자에


@pytest.mark.skip(reason="확인 대기 타이밍 시험 정리 중 — 2026-11-28 가상 M0609 에서 /plan/confirm 네 → 적재를 직접 확인")
@pytest.mark.parametrize("harness", [{"auto_select": True, "planner_params": {"confirm.required": True,
                                                                             "confirm_timeout_s": 10.0}}],
                         indirect=True)
def test_confirm_yes_then_pack_and_no_cancels(harness):
    from packing_interfaces.srv import PlanConfirm
    cli = harness.client.create_client(PlanConfirm, "/plan/confirm")
    assert cli.wait_for_service(timeout_sec=5.0)

    def answer(yes):
        req = PlanConfirm.Request()
        req.confirm = yes
        for _ in range(40):                                          # 계획이 미리 보기를 낸 뒤 확인 대기에 들어갈 때까지
            if harness.previews:
                req.order_id = harness.previews[-1].order_id
                fut = cli.call_async(req)
                harness._wait(fut.done, 5, "/plan/confirm 응답")
                if fut.result().accepted:
                    return
            time.sleep(0.25)
        raise AssertionError("확인 대기에 들어가지 않음")
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    time.sleep(0.5)
    assert harness.pack.history == []                                # 확인 전에는 로봇이 안 움직임
    answer(True)
    harness.wait_pack_success()
    n = len(harness.pack.history)
    harness.previews.clear()
    harness.order({"빼빼로": 1}, order_id="T-2", box=None)
    answer(False)
    harness.wait_alert(timeout=10)
    assert any(a["code"] == "USER_CANCELLED" for a in harness.alerts)
    assert len(harness.pack.history) == n                            # 아니오 → 움직이지 않음


def test_order_done_alert_after_all_items(harness):
    """2026-11-29 개선 1: 주문의 물건을 다 담으면 ORDER_DONE 알림 1번 → 안내 방송 · UI · 음성 노드가 다음 주문 준비."""
    harness.order({"빼빼로": 1, "마이쮸": 1})
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    done = [a for a in harness.alerts if a["code"] == "ORDER_DONE"]
    assert len(done) == 1 and done[0]["kind"] == "order_done" and done[0]["order_id"] == "T-1"
    assert "모두 마쳤습니다" in done[0]["text"]
    assert harness.planner._busy.acquire(timeout=5)                # 주문 잠금이 풀려 다음 주문을 받을 수 있음
    harness.planner._busy.release()


@pytest.mark.parametrize("harness", [{"fail_at": 0, "fail_reason": "GRASP_FAILED",
                                      "planner_params": {"retry_max": 0}}], indirect=True)
def test_no_order_done_when_pack_fails(harness):
    """실패로 끝난 주문에는 ORDER_DONE 을 보내지 않는다."""
    harness.order({"빼빼로": 1})
    harness._wait(lambda: any(a["code"] == "RETRY_EXCEEDED" for a in harness.alerts), 30, "RETRY_EXCEEDED")
    time.sleep(0.5)
    assert not any(a["code"] == "ORDER_DONE" for a in harness.alerts)


@pytest.mark.parametrize("harness", [{"auto_select": True, "planner_params": {"pack.per_item": True}}], indirect=True)
def test_recheck_after_each_item_stops_when_remaining_item_vanishes(harness):
    """2026-11-29 다시 확인: 첫 물건을 넣은 뒤 작업대를 다시 보니 남은 물건이 없음 → 재계획 실패 알림, 더 보내지 않음."""
    names = {"P001": "빼빼로", "P003": "마이쮸"}
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    harness._wait(lambda: harness.previews, 10, "계획")
    first = sorted(harness.previews[-1].items, key=lambda it: it.sequence)[0].product_id
    pub = harness.client.create_publisher(String, "/perception/inventory", LATCHED)
    pub.publish(String(data=json.dumps({names[first]: 1}, ensure_ascii=False)))   # 남은 물건이 작업대에서 사라짐
    fail = lambda: [a for a in harness.alerts if "넣는 도중 작업대가 바뀌어" in a["text"]]  # noqa: E731
    harness._wait(fail, 30, "재계획 실패 알림")
    time.sleep(0.5)
    assert len(harness.pack.history) == 1                                    # 첫 물건만 보냄
    assert not any(a["code"] == "ORDER_DONE" for a in harness.alerts)


@pytest.mark.parametrize("harness", [{"auto_select": True, "planner_params": {"pack.per_item": True}}], indirect=True)
def test_recheck_same_scene_continues(harness):
    """다시 본 작업대가 계획과 같으면 그대로 다음 물건 → 주문 완료."""
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    assert [len(p.items) for p, _ in harness.pack.history] == [1, 1]
    assert [a["code"] for a in harness.problems()] == ["BOX_SELECTED"]          # 실패 알림 없음


@pytest.mark.parametrize("harness", [{"auto_select": True, "inventory": {"오레오": 1},
                                      "planner_params": {"pack.per_item": True}}], indirect=True)
def test_last_item_recheck_finds_hidden_item_and_packs_it(harness):
    """2026-11-29 17:31 실물 재현: '적재 진행'(물건 지정 없음), 오레오 아래 마이쮸가 가려져 오레오 1개만 인식
    → 오레오를 넣고 마지막 확인에서 마이쮸가 보임 → 같은 상자에 이어서 → 주문 완료."""
    pub = harness.client.create_publisher(String, "/perception/inventory", LATCHED)
    harness.order({}, box=None)
    harness._wait(lambda: harness.previews, 30, "계획 (첫 인식 끝)")
    pub.publish(String(data=json.dumps({"오레오": 1, "마이쮸": 1}, ensure_ascii=False)))   # 들어 올리니 보임
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    goals = [p for p, _ in harness.pack.history]
    assert [g.items[0].product_id for g in goals] == ["P002", "P003"]
    assert goals[1].box_id == goals[0].box_id and list(goals[1].fixed_instance_ids) == [goals[0].items[0].instance_id]
    assert any(a["code"] == "HIDDEN_FOUND" for a in harness.alerts)


@pytest.mark.parametrize("harness", [{"auto_select": True, "inventory": {"오레오": 1},
                                      "planner_params": {"pack.per_item": True}}], indirect=True)
def test_single_item_order_last_check_nothing_more(harness):
    """1개 주문도 마지막 확인을 하고, 더 담을 것이 없으면 그대로 완료."""
    harness.order({"오레오": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    assert len(harness.pack.history) == 1 and not any(a["code"] == "HIDDEN_FOUND" for a in harness.alerts)


# ---------------------------------------------------------------- 적재 확인 (2026-11-30, load_verify.py)
VERIFY = {"auto_select": True, "inventory": {"빼빼로": 1, "마이쮸": 1},
          "planner_params": {"pack.per_item": True, "pack.verify": "on"}}
KO = {"P001": "빼빼로", "P003": "마이쮸"}


def after_each_pack(harness, inventories):
    """/pack 이 n 번째 끝날 때마다 작업대 장면을 바꾼다. inventories[n](goal) → 새 수량."""
    class History(list):
        def append(self, item):
            k = len(self)
            super().append(item)
            if k < len(inventories):
                harness.perception._inventory = inventories[k](item[0].items[0].product_id)
    harness.pack.history = History()


def codes(harness, *want):
    return [a["code"] for a in harness.alerts if a["code"] in want]


@pytest.mark.parametrize("harness", [VERIFY], indirect=True)
def test_verify_all_loaded_says_each_item(harness):
    after_each_pack(harness, [lambda p: {n: 1 for q, n in KO.items() if q != p}, lambda p: {}])
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 40, "ORDER_DONE")
    texts = [a["text"] for a in harness.alerts if a["code"] == "ITEM_LOADED"]
    assert sorted(texts) == ["마이쮸가 잘 적재 되었습니다.", "빼빼로가 잘 적재 되었습니다."]
    assert len(harness.pack.history) == 2 and not codes(harness, "ITEM_RELOAD")
    assert all(a["kind"] == "manual" for a in harness.alerts if a["code"] == "ITEM_LOADED")   # 안내 방송이 그대로 읽음


@pytest.mark.parametrize("harness", [VERIFY], indirect=True)
def test_verify_first_item_not_loaded_starts_over(harness):
    """첫 물건이 안 담김 (상자 빔) → 처음부터 다시 계획 → 두 물건 모두 담음."""
    both = {"빼빼로": 1, "마이쮸": 1}
    after_each_pack(harness, [lambda p: both, lambda p: {n: 1 for q, n in KO.items() if q != p}, lambda p: {}])
    harness.order(both, box=None)
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 60, "ORDER_DONE")
    goals = [p for p, _ in harness.pack.history]
    assert len(goals) == 3 and goals[0].items[0].product_id == goals[1].items[0].product_id
    assert list(goals[1].fixed_instance_ids) == []
    assert codes(harness, "ITEM_LOADED", "ITEM_RELOAD") == ["ITEM_RELOAD", "ITEM_LOADED", "ITEM_LOADED"]
    assert codes(harness, "BOX_SELECTED") == ["BOX_SELECTED"]              # 같은 상자면 다시 묻지 않음


@pytest.mark.parametrize("harness", [VERIFY], indirect=True)
def test_verify_second_item_not_loaded_keeps_first_fixed(harness):
    """둘째가 안 담김 → 담긴 첫 물건은 고정하고 다시 계획."""
    left = lambda p: {n: 1 for q, n in KO.items() if q != p}      # noqa: E731
    after_each_pack(harness, [left, lambda p: {KO[p]: 1}, lambda p: {}])
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 60, "ORDER_DONE")
    goals = [p for p, _ in harness.pack.history]
    assert len(goals) == 3 and goals[1].items[0].product_id == goals[2].items[0].product_id
    assert list(goals[2].fixed_instance_ids) == [goals[0].items[0].instance_id]
    assert codes(harness, "ITEM_LOADED", "ITEM_RELOAD") == ["ITEM_LOADED", "ITEM_RELOAD", "ITEM_LOADED"]


@pytest.mark.parametrize("harness", [{**VERIFY, "planner_params": {**VERIFY["planner_params"],
                                                                  "pack.verify_retry_max": 2}}], indirect=True)
def test_verify_gives_up_after_retry_max(harness):
    """계속 안 담기면 정한 횟수 뒤 멈추고 알린다 (끝없이 돌지 않음)."""
    harness.order({"빼빼로": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "VERIFY_RETRY_EXCEEDED" for a in harness.alerts), 60, "VERIFY_RETRY_EXCEEDED")
    assert len(harness.pack.history) == 3 and len(codes(harness, "ITEM_RELOAD")) == 2
    assert not codes(harness, "ORDER_DONE", "ITEM_LOADED")


@pytest.mark.parametrize("harness", [{**VERIFY, "planner_params": {"pack.per_item": True}}], indirect=True)
def test_verify_auto_is_off_with_fake_perception(harness):
    harness.order({"빼빼로": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    assert not codes(harness, "ITEM_LOADED", "ITEM_RELOAD") and len(harness.pack.history) == 1


@pytest.mark.parametrize("harness", [{**VERIFY, "inventory": {"마이쮸": 1}}], indirect=True)
def test_reload_stops_when_box_changes(harness):
    """안 담겨 처음부터 다시 계획했더니 상자가 바뀜 → 확인 팝업을 다시 띄울 수 없으므로 멈추고 알린다."""
    after_each_pack(harness, [lambda p: {"마이쮸": 1, "오레오": 1}])
    harness.order({}, box=None)                                            # 물건 지정 없음 = 보이는 것 전부
    harness._wait(lambda: any(a["code"] == "BOX_CHANGED" for a in harness.alerts), 40, "BOX_CHANGED")
    assert len(harness.pack.history) == 1 and not codes(harness, "ORDER_DONE")


# ---------------------------------------------------------------- 물건이 인식 안 되면 다시 인식 (2026-11-30, recog_retry.py)
RETRY = {"auto_select": True, "inventory": {"빼빼로": 1},
         "planner_params": {"pack.per_item": True, "perception.retry": "on", "perception.retry_max": 2,
                            "perception.retry_wait_s": 0.5}}


@pytest.mark.parametrize("harness", [RETRY], indirect=True)
def test_not_recognized_then_retried_and_packed(harness):
    harness.perception._inventory = {}
    harness.order({"빼빼로": 1}, box=None)
    harness._wait(lambda: codes(harness, "PERCEPTION_RETRY"), 20, "PERCEPTION_RETRY")
    harness.perception._inventory = {"빼빼로": 1}                           # 물건을 화면 안에 놓음
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    first = next(a for a in harness.alerts if a["code"] == "PERCEPTION_RETRY")
    assert first["kind"] == "manual" and first["text"].startswith("물건이 인식이 안 되었습니다.")
    assert len(harness.pack.history) == 1


@pytest.mark.parametrize("harness", [RETRY], indirect=True)
def test_not_recognized_gives_up_after_retry_max(harness):
    harness.perception._inventory = {}
    harness.order({"빼빼로": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "PERCEPTION_FAILED" for a in harness.alerts), 30, "PERCEPTION_FAILED")
    assert len(codes(harness, "PERCEPTION_RETRY")) == 2 and not harness.pack.history


@pytest.mark.parametrize("harness", [RETRY], indirect=True)
def test_ordered_item_missing_is_retried(harness):
    """주문한 물건 하나가 안 보임(ORDER_MISMATCH)도 다시 인식한다."""
    harness.order({"빼빼로": 1, "마이쮸": 1}, box=None)
    harness._wait(lambda: codes(harness, "PERCEPTION_RETRY"), 20, "PERCEPTION_RETRY")
    harness.perception._inventory = {"빼빼로": 1, "마이쮸": 1}
    harness._wait(lambda: any(a["code"] == "ORDER_DONE" for a in harness.alerts), 30, "ORDER_DONE")
    assert len(harness.pack.history) == 2


@pytest.mark.parametrize("harness", [{**RETRY, "planner_params": {"pack.per_item": True}}], indirect=True)
def test_retry_auto_is_off_with_fake_perception(harness):
    harness.perception._inventory = {}
    harness.order({"빼빼로": 1}, box=None)
    harness._wait(lambda: any(a["code"] == "PERCEPTION_FAILED" for a in harness.alerts), 20, "PERCEPTION_FAILED")
    assert not codes(harness, "PERCEPTION_RETRY")
