"""상자는 '물건이 다 들어가는 가장 작은 것' — 로봇 거리 때문에 큰 상자로 바뀌지 않는다 (2026-11-29).

이전: 집으러 갈 때 높이를 상자 높이로 잡은 3차원 거리를 봐서, 먼 물건은 2호 ↔ 2-1호가 카메라 오차 2 mm 로 바뀌었다.
"""
import math
import random
from dataclasses import replace

import pytest

from packing_planner.box_frame import box_poses_from_specs
from packing_planner.grasp import MotionConfig, SceneObj, is_reachable
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, plan_in_boxes
from packing_planner.transforms import BoxPose

PRODUCTS, BOXES = load_product_seed(*seed_paths()), load_box_seed(seed_paths()[0])
ORDER = {"P001": 1, "P002": 1, "P003": 1}
BASE = PlannerConfig(box_poses=box_poses_from_specs(BOXES), box_pose=BoxPose(0.28, 0.06, 0.0348, 0.0))


def _cfg(clearance=15.0):
    return replace(BASE, motion=replace(BASE.motion, table_z_m=0.0348, finger_axis="x", enforce_negative_y=False),
                   gripper=replace(BASE.gripper, finger_clearance_mm=clearance, open_margin_mm=15.0))


def _scene(oreo_x, rnd=None):
    out = []
    for k, (pid, (x, y)) in enumerate({"P002": (oreo_x, -100), "P001": (450, -190), "P003": (450, -270)}.items()):
        n = (lambda s: rnd.gauss(0, s)) if rnd else (lambda s: 0.0)
        yaw = math.radians(n(1.0))
        out.append(SceneObj(f"CAM-{k}", pid, 0.95, (x + n(2)) / 1000, (y + n(2)) / 1000, 0.05, yaw, (0.0, 0.0, 0.0),
                            (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)), "PR"))
    return out


def test_reach_is_horizontal_distance_from_base():
    c = MotionConfig()
    r = c.reach_max_mm / 1000.0
    assert is_reachable((r - 0.001, 0.0, 0.05), c) and is_reachable((r - 0.001, 0.0, 0.40), c)   # 높이와 상관없음
    assert not is_reachable((r + 0.001, 0.0, 0.05), c)


@pytest.mark.parametrize("clearance", [0.0, 15.0])
@pytest.mark.parametrize("x", [560, 640, 652, 660, 690])
def test_same_smallest_box_wherever_item_is(x, clearance):
    cfg, rnd = _cfg(clearance), random.Random(x)
    got = {plan_in_boxes(ORDER, _scene(x, rnd), PRODUCTS, BOXES, cfg).box.box_id for _ in range(4)}
    assert got == {"B002"}


def test_too_far_item_alerts_instead_of_bigger_box():
    res = plan_in_boxes(ORDER, _scene(735), PRODUCTS, BOXES, _cfg())
    assert res.error_code == "UNREACHABLE" and "CAM-0" in res.message and res.box is None


def test_place_out_of_reach_does_not_switch_to_bigger_box():
    """2호 자리만 멀리 옮김: 들어가는 가장 작은 상자(2호)를 못 놓으면 2-1호로 바꾸지 않고 알린다."""
    cfg = _cfg()
    far = {**cfg.box_poses, "B002": BoxPose(0.75, 0.15, 0.036, 0.0)}
    res = plan_in_boxes(ORDER, _scene(560), PRODUCTS, BOXES, replace(cfg, box_poses=far))
    assert res.error_code == "UNREACHABLE" and "B002" in res.message
    assert not any(t.startswith("B003") for t in res.box_traces)
