"""3D 화면 계산 (scene_view) · 장면 형식 (perception.scene_msg / integration_mock.scene_sim) 시험. ROS 없이."""
import base64
import json
import math
import os
import sys
from types import SimpleNamespace as N

import numpy as np
import pytest

from ui.plan_view import plan_summary
from ui.scene_view import box_to_base, decode_scene, plan_3d, rough_path

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def V(x=0.0, y=0.0, z=0.0):
    return N(x=x, y=y, z=z)


def Q(yaw_deg=0.0):
    a = math.radians(yaw_deg) / 2
    return N(x=0.0, y=0.0, z=math.sin(a), w=math.cos(a))


def _item(seq, pick_m, center_mm, size_mm, tipped=False):
    return N(sequence=seq, instance_id=f"I{seq}", product_id="P001", tipped=tipped, place_method="",
             placement_min_corner_mm=V(), placed_size_mm=V(*size_mm), place_center_mm=V(*center_mm),
             pick_pose=N(header=N(frame_id="shelf"), pose=N(position=V(*pick_m), orientation=Q(30))))


def _plan(items, yaw=0.0, origin_m=(0.5, -0.2, 0.01)):
    return N(order_id="O1", box_id="B001", box_inner_mm=V(200, 150, 100), box_pose=N(position=V(*origin_m), orientation=Q(yaw)),
             items=items, space_utilization=0.3, is_replan=False, warnings=[], pack_mode="simple")


def test_box_to_base_rotates_and_offsets():
    f = {"origin_mm": [500.0, -200.0, 10.0], "yaw_deg": 90.0}
    x, y, z = box_to_base(f, 100.0, 0.0, 5.0)
    assert (round(x, 6), round(y, 6), z) == (500.0, -100.0, 15.0)


def test_plan_3d_place_in_base_and_path_clears_wall():
    msg = _plan([_item(1, (0.3, -0.1, 0.01), (50, 40, 0), (160, 90, 20))])
    v = plan_3d(msg)
    it = v["items"][0]
    assert it["place_mm"] == pytest.approx([550.0, -160.0, 10.0])
    assert it["pick_mm"] == pytest.approx([300.0, -100.0, 10.0])
    assert it["pick_yaw_deg"] == pytest.approx(30.0)
    path = it["path_mm"]
    assert len(path) == 4 and path[0] == it["pick_mm"]
    wall_top = 10.0 + 100.0
    assert path[1][2] == path[2][2] and path[1][2] >= wall_top + 80.0 - 1e-6
    assert path[3] == pytest.approx([550.0, -160.0, 20.0])          # 놓일 물건 가운데 높이


def test_plan_summary_has_view3d_and_items_sorted():
    msg = _plan([_item(2, (0.3, 0, 0.01), (0, 0, 0), (10, 10, 10)), _item(1, (0.2, 0, 0.01), (0, 0, 0), (10, 10, 10))])
    s = plan_summary(msg)
    assert [i["seq"] for i in s["view3d"]["items"]] == [1, 2]
    assert s["view3d"]["box"]["inner_mm"] == [200, 150, 100]


def test_rough_path_goes_over_taller_item():
    p = rough_path([0, 0, 50], 100, [300, 0, 0], 20, wall_top_z=60, clearance=10)
    assert p[1][2] == 100 + 10                                         # 집은 물건 윗면(50+50)이 벽보다 높음


def _encode(n=5, image=None):
    pts = np.arange(n * 3, dtype="<f4").reshape(n, 3)
    rgb = np.full((n, 3), 7, np.uint8)
    return json.dumps({"version": 1, "seq": 4, "stamp": 1.0, "source": "mock", "order_id": "O1", "table_z_mm": 0.0,
                       "objects": [], "points": {"n": n, "xyz_b64": base64.b64encode(pts.tobytes()).decode(),
                                                 "rgb_b64": base64.b64encode(rgb.tobytes()).decode()},
                       "image": {"jpg_b64": base64.b64encode(image).decode()} if image else None})


def test_decode_scene_splits_points_and_image():
    meta, data, jpg = decode_scene(_encode(5, b"\xff\xd8jpg"))
    assert meta["n_points"] == 5 and meta["has_image"] and jpg == b"\xff\xd8jpg"
    assert len(data) == 5 * 15
    xyz = np.frombuffer(data[:60], "<f4").reshape(5, 3)
    assert xyz[1].tolist() == [3.0, 4.0, 5.0] and data[60:] == bytes([7] * 15)


def test_decode_scene_rejects_wrong_size():
    d = json.loads(_encode(5))
    d["points"]["n"] = 6
    with pytest.raises(ValueError):
        decode_scene(json.dumps(d))


def test_mock_scene_round_trip():
    sys.path.insert(0, os.path.join(SRC, "integration_mock"))
    try:
        from integration_mock.scene_sim import encode_scene, synthetic_scene
    finally:
        sys.path.pop(0)
    objs = [{"class_name": "OREO_original", "center_mm": [300.0, 0.0, 0.0], "size_mm": [60.0, 50.0, 40.0], "yaw_deg": 20.0}]
    pts, rgb = synthetic_scene(objs, table_z_mm=5.0)
    meta, data, jpg = decode_scene(encode_scene(pts, rgb, objs, seq=1, table_z_mm=5.0))
    xyz = np.frombuffer(data[:meta["n_points"] * 12], "<f4").reshape(-1, 3)
    assert jpg is None and meta["n_points"] == len(pts) > 100
    assert xyz[:, 2].max() == pytest.approx(45.0, abs=0.01)           # 윗면 = 작업면 + 높이
