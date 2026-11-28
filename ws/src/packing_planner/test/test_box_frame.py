"""상자 놓는 좌표계 (DB Box.corners) · 시작 시 작업대 배치 제약 (2026-11-28)."""
import math

import pytest

from packing_planner.box_frame import (box_pose_from_corners, box_poses_from_specs, box_region, check_table_layout,
                                       overlap, rect)
from packing_planner.grasp import SceneObj
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, plan_in_boxes, table_layout_problems, to_box
from packing_planner.sim_scene import inventory_to_scene
from packing_planner.transforms import yaw_from_quat
from packing_planner.workbench import BOARD_X_MM, BOARD_Y_MM

PRODUCTS = load_product_seed(*seed_paths())
SPECS = load_box_seed(seed_paths()[0])
B003 = [(333.25, 324.90, 35.13), (665.68, 314.28, 36.77), (333.65, 74.22, 35.04), (677.61, 74.56, 35.99)]


def test_seed_boxes_have_db_corners():
    assert all(len(b.corners) == 4 for b in SPECS)


def test_box_pose_from_corners_b003():
    p = box_pose_from_corners(B003, 340, 245)
    assert abs(math.degrees(p.yaw)) < 2.0                                   # 긴 변이 로봇 X 방향
    assert p.z == pytest.approx(sum(c[2] for c in B003) / 4 / 1000)         # 꼭짓점 z 평균
    reg = box_region(p, (340, 245))
    cx = sum(x for x, _ in reg) / 4
    cy = sum(y for _, y in reg) / 4
    assert (cx, cy) == pytest.approx((sum(c[0] for c in B003) / 4, sum(c[1] for c in B003) / 4))   # 가운데 맞춤
    # 꼭짓점 순서가 달라도 같은 결과
    q = box_pose_from_corners([B003[3], B003[0], B003[2], B003[1]], 340, 245)
    assert (q.x, q.y, q.yaw) == pytest.approx((p.x, p.y, p.yaw))


def test_box_poses_from_specs_all_boxes_on_y_plus():
    poses = box_poses_from_specs(SPECS)
    assert set(poses) == {"B001", "B002", "B003"}
    assert all(p.y > 0 for p in poses.values())


def test_overlap():
    a = rect(0, 0, 10, 10, 0)
    assert overlap(a, rect(15, 0, 10, 10, 0)) and not overlap(a, rect(25, 0, 10, 10, 0))
    assert not overlap(a, rect(20, 0, 10, 10, 0))                           # 딱 맞닿음은 안 겹침


def _scene(objs):
    return [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, yaw_from_quat(o.quat),
                     (0, 0, 0), o.quat, "PR") for o in objs]


def test_fake_perception_layout_satisfies_constraints():
    poses = box_poses_from_specs(SPECS)
    keep = [box_region(poses[b.box_id], to_box(b).inner_mm, 10.0) for b in SPECS]
    objs, warns = inventory_to_scene({"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}, PRODUCTS, keepout=keep)
    assert len(objs) == 4, warns
    cfg = PlannerConfig(box_poses=poses, table_check="error", board_mm=(BOARD_X_MM, BOARD_Y_MM))
    assert table_layout_problems(_scene(objs), PRODUCTS, SPECS, cfg) == []


def test_table_check_rejects_overlap_box_spot_and_off_board():
    poses = box_poses_from_specs(SPECS)
    cfg = PlannerConfig(box_poses=poses, table_check="error", board_mm=(BOARD_X_MM, BOARD_Y_MM))
    q = (0.0, 0.0, 0.0, 1.0)
    objs = [SceneObj("A", "P001", 0.9, 0.274, -0.074, 0.05, 0.0, (0, 0, 0), q),
            SceneObj("B", "P003", 0.9, 0.300, -0.074, 0.04, 0.0, (0, 0, 0), q),        # A 와 겹침
            SceneObj("C", "P002", 0.9, 0.500, 0.200, 0.06, 0.0, (0, 0, 0), q),         # 상자 놓는 자리 안
            SceneObj("D", "P003", 0.9, 0.300, -0.320, 0.04, 0.0, (0, 0, 0), q)]        # 판 밖 (Y −326 넘음)
    probs = table_layout_problems(objs, PRODUCTS, SPECS, cfg)
    assert any("겹침" in p for p in probs) and any("상자 놓는 자리" in p for p in probs) and any("판 밖" in p for p in probs)
    res = plan_in_boxes({"P001": 1, "P003": 2, "P002": 1}, objs, PRODUCTS, SPECS, cfg)
    assert not res.success and res.error_code == "TABLE_LAYOUT_INVALID"


def test_plan_uses_per_box_db_pose():
    poses = box_poses_from_specs(SPECS)
    keep = [box_region(poses[b.box_id], to_box(b).inner_mm, 10.0) for b in SPECS]
    objs, _ = inventory_to_scene({"빼빼로": 1, "마이쮸": 1}, PRODUCTS, keepout=keep)
    from packing_planner.grasp import MotionConfig
    cfg = PlannerConfig(box_poses=poses, table_check="error", board_mm=(BOARD_X_MM, BOARD_Y_MM),
                        motion=MotionConfig(enforce_negative_y=False, table_z_m=0.0348))
    res = plan_in_boxes({"P001": 1, "P003": 1}, _scene(objs), PRODUCTS, SPECS, cfg)
    assert res.success and res.box.box_id == "B001"
    bp = poses["B001"]
    for it in res.items:                                   # 놓는 자리가 1호 놓는 자리 안 (로봇 베이스)
        x, y, _ = it.poses["place"].position
        reg = box_region(bp, res.box.inner_mm)
        xs, ys = [p[0] for p in reg], [p[1] for p in reg]
        assert min(xs) - 1 <= x * 1000 <= max(xs) + 1 and min(ys) - 1 <= y * 1000 <= max(ys) + 1
