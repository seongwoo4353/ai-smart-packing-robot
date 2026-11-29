"""인지 노드 시험: 측정 결과 → SceneObject 변환, 서비스 응답, 제어 · 계획이 그 값을 받는지. 카메라 · YOLO · 로봇은 가짜."""
import json
import math
import os
import random
import sys
import threading
import time

import pytest

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for pkg in ("robot_control", "perception", "packing_planner"):
    if os.path.join(SRC, pkg) not in sys.path:
        sys.path.insert(0, os.path.join(SRC, pkg))

from robot_control.camera_scan import ScanObject, ScanResult   # noqa: E402
from robot_control.task import ItemSpec                          # noqa: E402

from perception.scene import inventory, quat_from_yaw_deg, scene_from_scan, stable_pick   # noqa: E402


def fake_scan():
    s = ScanResult()
    s.objects = [ScanObject("OREO_original(0.93)", (0, 0, 1, 1), None, True, "", 50.0),
                 ScanObject("egg(0.70)", (0, 0, 1, 1), None, False, "모르는 물건"),
                 ScanObject("peppero_almond(0.88)", (0, 0, 1, 1), None, True, "", 25.0)]
    s.items = [ItemSpec("oreo_1", "OREO_original", (220.0, 50.0, 50.0), (684.3, -101.0), 90.0, kind="oreo"),
               ItemSpec("pepero_1", "pepero_almond", (160.0, 85.0, 25.0), (653.4, -184.6), 0.0, kind="pepero")]
    s.rejected = ["egg(0.70): 모르는 물건"]
    return s


def test_scene_from_scan_positions_center_height_and_yaw():
    items = scene_from_scan(fake_scan(), table_z_mm=34.8)
    assert [i.class_name for i in items] == ["OREO_original", "peppero_almond"]
    assert [i.product_id for i in items] == ["OREO_original", "pepero_almond"]
    oreo = items[0]
    assert oreo.confidence == pytest.approx(0.93)
    assert oreo.position_m == pytest.approx((0.6843, -0.101, (34.8 + 25.0) / 1000.0))   # z = 물건 중심
    assert oreo.quat == pytest.approx(quat_from_yaw_deg(90.0)) and oreo.dims_m == pytest.approx((0.22, 0.05, 0.05))


def test_inventory_uses_order_names():
    assert inventory(scene_from_scan(fake_scan(), 34.8)) == {"오레오": 1, "빼빼로": 1}


def test_stable_pick():
    a, b = ("A",), ("A", "B")
    assert stable_pick([a, a, b, b, b], 3) == 4 and stable_pick([a, (), a, a], 3) == -1


def test_control_adapter_accepts_scene_object():
    """제어 pack_server 가 인지 결과(SceneObject)를 그대로 받을 수 있는지 (robot_control.perception_adapter)."""
    pytest.importorskip("packing_interfaces.msg")
    from packing_interfaces.msg import SceneObject
    from robot_control.config import load_config
    from robot_control.perception_adapter import PerceptionConfig, scene_object_to_item
    it = scene_from_scan(fake_scan(), 34.8)[1]
    o = SceneObject()
    o.instance_id, o.class_name, o.product_id, o.confidence, o.frame_id = "X-1", it.class_name, it.product_id, 0.88, "shelf"
    o.pose.position.x, o.pose.position.y, o.pose.position.z = it.position_m
    o.pose.orientation.x, o.pose.orientation.y, o.pose.orientation.z, o.pose.orientation.w = it.quat
    spec, _warn = scene_object_to_item(o, "shelf", PerceptionConfig.from_config(load_config()))
    assert spec.kind == "pepero" and spec.center_mm == pytest.approx((653.4, -184.6), abs=0.01)


def test_service_returns_objects_and_inventory(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("packing_interfaces.srv")
    from packing_interfaces.srv import PerceptionObjects
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from perception.perception_node import PerceptionNode

    os.environ["ROS_DOMAIN_ID"] = str(random.randint(150, 230))
    rclpy.init()
    try:
        node = PerceptionNode()
        monkeypatch.setattr(node, "scan", lambda: (fake_scan(), 34.8))   # 카메라 · YOLO · 로봇 대신
        client = rclpy.create_node("perception_test_client")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        inv = []
        client.create_subscription(String, "/perception/inventory", lambda m: inv.append(json.loads(m.data)), latched)
        cli = client.create_client(PerceptionObjects, "/perception/objects")
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        ex.add_node(client)
        threading.Thread(target=ex.spin, daemon=True).start()
        assert cli.wait_for_service(timeout_sec=5.0)
        req = PerceptionObjects.Request()
        req.order_id = "T1"
        fut = cli.call_async(req)
        end = time.monotonic() + 5
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        res = fut.result()
        assert res.success and res.header.frame_id == "shelf" and "제외 1개" in res.message
        assert [o.instance_id for o in res.objects] == ["T1-CAM-001", "T1-CAM-002"]
        yaw = 2 * math.atan2(res.objects[0].pose.orientation.z, res.objects[0].pose.orientation.w)
        assert math.degrees(yaw) == pytest.approx(90.0)
        end = time.monotonic() + 3
        while not inv and time.monotonic() < end:
            time.sleep(0.02)
        assert inv[-1] == {"오레오": 1, "빼빼로": 1}

        # 실패하면 success=false + 이유 (계획은 PERCEPTION_FAILED 로 알림)
        def boom():
            raise RuntimeError("카메라 영상 없음")
        monkeypatch.setattr(node, "scan", boom)
        req2 = PerceptionObjects.Request()
        req2.order_id = "T2"
        fut = cli.call_async(req2)
        end = time.monotonic() + 10
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        assert fut.done(), "두 번째 요청 응답 없음"
        assert fut.result().success is False and "카메라 영상 없음" in fut.result().message
        ex.shutdown()
    finally:
        rclpy.try_shutdown()
