"""ROS 2 시험: /order → planner → /pack → pack_sim_server(backend=rviz) → 결과 · RViz 표시.
ROS 가 source 되어 있고 packing_interfaces 가 빌드되어 있을 때만 실행 (아니면 건너뜀)."""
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
from visualization_msgs.msg import MarkerArray             # noqa: E402

from pack_control_sim.pack_sim_server import PackSimServer  # noqa: E402
from packing_planner.packing_planner_node import PlannerNode  # noqa: E402
from packing_planner.sim_nodes import FakePerception       # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.fixture(scope="module")
def ros():
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(201, 230))
    os.environ.pop("CYCLONEDDS_URI", None)
    rclpy.init()
    planner = PlannerNode(parameter_overrides=[Parameter("service_timeout_s", value=0.5),
                                               Parameter("db.source", value="seed"),   # 시드 = MongoDB 내보내기
                                               Parameter("confirm.required", value=False),
                                               Parameter("pack.per_item", value=False)])   # 한 goal 에 전부
    perception = FakePerception()
    sim = PackSimServer(parameter_overrides=[Parameter("speed_mm_s", value=100000.0)])
    client = rclpy.create_node("test_client")
    pub = client.create_publisher(String, "/order", 10)
    got = {"alerts": [], "markers": []}
    client.create_subscription(String, "/alert", lambda m: got["alerts"].append(json.loads(m.data)), 10)
    client.create_subscription(MarkerArray, "/pack_sim/markers", lambda m: got["markers"].append(m), LATCHED)
    ex = MultiThreadedExecutor(num_threads=6)
    for n in (planner, perception, sim, client):
        ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    end = time.monotonic() + 5
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        time.sleep(0.05)
    yield planner, sim, pub, got
    ex.shutdown()
    rclpy.shutdown()


def _order(pub, items, box):
    msg = {"order_id": "SIM-1", "order_status": "ok", "mode": "simple", "raw_text": "시험",
           "items": [{"name": n, "count": c} for n, c in items.items()], "conditions": [], "question": "",
           "box": box, "box_id": {"small": "1", "medium": "2", "large": "2-1"}[box], "box_source": "ui"}
    pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))


def _wait(cond, timeout=60):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.1)
    return False


def test_db_packable_set_simulated_in_rviz_backend(ros):
    planner, sim, pub, got = ros
    _order(pub, {"빼빼로": 1, "오레오": 1, "마이쮸": 1}, "medium")
    assert _wait(lambda: sim.history), f"결과 없음 (alerts={got['alerts']})"
    plan, result = sim.history[-1]
    assert result.success and result.completed_count == 3 and plan.box_id == "B002"
    # 상자 자동 선택 안내 · 주문 완료 안내(2026-11-29 PR 44)만 있음
    assert [a for a in got["alerts"] if a["kind"] not in ("box_selected", "order_done")] == []
    last = got["markers"][-1]
    ns = {m.ns for m in last.markers}
    assert {"box", "items", "tcp_path", "gripper"} <= ns
    # 다 놓인 뒤: 물건 4개 모두 상자 근처(로봇 베이스 기준 x 0.45~0.71, y −0.30~−0.13)에 있어야 함
    items = [m for m in last.markers if m.ns == "items"]
    # 상자 안 (2026-11-28 기본 상자 자리: 작업대 Y+ 쪽, plan.box_pose 기준)
    bx, by = plan.box_pose.position.x, plan.box_pose.position.y
    ix, iy = plan.box_inner_mm.x / 1000, plan.box_inner_mm.y / 1000
    assert len(items) == 3 and all(bx < m.pose.position.x < bx + ix and by < m.pose.position.y < by + iy for m in items)
