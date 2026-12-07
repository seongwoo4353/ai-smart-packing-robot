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

from robot_control.camera_scan import Measurement, ScanObject, ScanResult   # noqa: E402
from robot_control.task import ItemSpec                          # noqa: E402

from perception.scene import inventory, quat_from_yaw_deg, scene_from_scan, stable_pick   # noqa: E402


def fake_scan():
    s = ScanResult()
    oreo_m = Measurement(center_mm=(684.3, -101.0), yaw_deg=90.0, size_mm=(224.0, 55.0), top_z_mm=34.8 + 52.0, points=900)
    s.objects = [ScanObject("OREO_original(0.93)", (0, 0, 1, 1), oreo_m, True, "", 50.0),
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
    assert oreo.quat == pytest.approx(quat_from_yaw_deg(90.0))
    assert oreo.dims_m == pytest.approx((0.224, 0.055, 0.052))          # 잰 값 (오검출 · 방향 판단용)
    assert items[1].dims_m == pytest.approx((0.16, 0.085, 0.025))       # 못 잰 물건 → robot.yaml 크기


def test_planner_packs_with_db_size_but_sees_standing_from_measurement():
    """계획 [1단계]: 잰 크기로 위 축을 정하고 크기는 DB 값. 세워진 빼빼로(잰 높이 ≈ 85)는 세운 방향으로 인식."""
    pytest.importorskip("packing_planner.planner")
    from packing_planner.box_selector import measure_from_pose
    from packing_planner.planner import _match_db_dims
    db = (164.0, 88.0, 25.0)                                             # DB P001
    lying = _match_db_dims(measure_from_pose((0.166, 0.095, 0.026), quat_from_yaw_deg(0.0))[:3], db)
    standing = _match_db_dims(measure_from_pose((0.166, 0.027, 0.086), quat_from_yaw_deg(0.0))[:3], db)
    assert lying == (164.0, 88.0, 25.0) and standing == (164.0, 25.0, 88.0)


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


def test_scene_msg_encode_and_subsample():
    import base64
    import json
    import numpy as np
    from perception.scene_msg import encode_scene, subsample
    pts, rgb = np.random.rand(100, 3) * 100, np.zeros((100, 3), np.uint8)
    p2, c2 = subsample(pts, rgb, 30)
    assert len(p2) == len(c2) == 30
    d = json.loads(encode_scene(p2, c2, [], seq=2, table_z_mm=1.0, image_jpg=b"abc"))
    assert d["points"]["n"] == 30 and len(base64.b64decode(d["points"]["xyz_b64"])) == 360
    assert base64.b64decode(d["image"]["jpg_b64"]) == b"abc"


def test_frame_report_names_edge_sides_and_counts():
    from types import SimpleNamespace as D
    from perception.scene import edge_sides, frame_report
    shape = (720, 1280, 3)
    pep = D(class_name="peppero_almond", confidence=0.96, bbox=(860, 290, 1070, 635))
    oreo = D(class_name="OREO_original", confidence=0.94, bbox=(445, 630, 585, 718))
    corner = D(class_name="jelly_red", confidence=0.70, bbox=(2, 700, 100, 719))
    assert edge_sides(pep.bbox, shape, 10) == []
    assert edge_sides(oreo.bbox, shape, 10) == ["아래"]
    assert edge_sides(corner.bbox, shape, 10) == ["왼쪽", "아래"]
    text = frame_report([pep, oreo], shape, 10)
    assert "peppero_almond 0.96" in text and "OREO_original 0.94(가장자리: 아래)" in text
    assert frame_report([], shape, 10) == "인식 0개"


def test_db_item_sizes_overrides_yaml_and_falls_back():
    from perception.scene import db_item_sizes
    items = {"oreo": {"product_id": "OREO_original", "size_mm": [220.0, 52.0, 50.0]},
             "pepero": {"product_id": "pepero_almond", "size_mm": [160.0, 85.0, 25.0]},
             "monshell": {"product_id": "pie", "size_mm": [230.0, 200.0, 55.0]}}
    db = {"OREO_original": {"size": [222, 52, 52]},
          "pepero_almond": {"size": [88, 164, 25]},        # 긴 변이 뒤에 와도 [긴 변, 짧은 변, 높이] 로
          "jelly_red": {"size": [126, 31, 12]}}             # robot.yaml 에 없는 상품은 무시
    sizes, missing = db_item_sizes(items, db)
    assert sizes == {"oreo": [222.0, 52.0, 52.0], "pepero": [164.0, 88.0, 25.0]}
    assert missing == ["pie"]
    bad = {"OREO_original": {"size": [222, None, 52]}}     # 크기가 비면 DB 에 없는 것으로
    assert db_item_sizes(items, bad) == ({}, ["OREO_original", "pepero_almond", "pie"])


def test_apply_sizes_db_then_yaml_restore():
    from perception.scene import apply_item_sizes
    yaml_items = {"oreo": {"product_id": "OREO_original", "size_mm": [220.0, 52.0, 50.0]},
                  "monshell": {"product_id": "pie", "size_mm": [230.0, 200.0, 55.0]}}
    cfg_items = {k: dict(v) for k, v in yaml_items.items()}
    apply_item_sizes(cfg_items, yaml_items, {"oreo": [222.0, 52.0, 52.0]})
    assert cfg_items["oreo"]["size_mm"] == [222.0, 52.0, 52.0] and cfg_items["oreo"]["size_source"] == "DB"
    assert cfg_items["monshell"]["size_mm"] == [230.0, 200.0, 55.0] and cfg_items["monshell"]["size_source"] == "robot.yaml"
    apply_item_sizes(cfg_items, yaml_items, {})                    # DB 실패 → robot.yaml 로 되돌림
    assert cfg_items["oreo"]["size_mm"] == [220.0, 52.0, 50.0] and cfg_items["oreo"]["size_source"] == "robot.yaml"
    assert yaml_items["oreo"]["size_mm"] == [220.0, 52.0, 50.0]   # 원본은 그대로
