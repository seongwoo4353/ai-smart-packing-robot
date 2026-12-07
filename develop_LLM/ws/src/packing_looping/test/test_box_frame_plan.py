"""계획 · 잠금 · 상자 구역이 상자 yaw 를 씀 (docs/2026-12-03-상자찾기-설계.md '좌표')."""
import math

import pytest

from packing_looping.adapters import PackingPlanner, Product
from packing_looping.box_locate.frame import BoxPose, to_base, to_box
from packing_looping.contracts import PlanStep, Scene, Track
from packing_looping.planning.bin_packing import Box

ORIGIN = (333.6, 74.2, 35.7)


def planner_with_plan():
    pl = PackingPlanner({"cup": Product((60.0, 50.0, 40.0), 100.0)}, [Box("B003", (340.0, 245.0, 100.0))],
                        {"B003": ORIGIN})
    scene = Scene(0.0, (Track("t1", "cup", (550.0, -150.0, 0.0), conf=1.0),))
    plan = pl.plan("o1", 1, [("cup#1", "cup")], [], scene)
    pl.adopt(plan)
    return pl, plan


def test_zero_yaw_unchanged():
    pl, _ = planner_with_plan()
    p = pl.cur.placements["cup#1"]
    x, y, z = pl.cur.slot_center("cup#1")
    assert (x, y) == pytest.approx((ORIGIN[0] + p.pos_mm[0] + p.size_mm[0] / 2, ORIGIN[1] + p.pos_mm[1] + p.size_mm[1] / 2))


def test_slot_center_rotates_with_box_yaw():
    pl, _ = planner_with_plan()
    yaw0 = pl.cur.slot_yaw("cup#1")
    pl.set_box_pose(BoxPose(300.0, 70.0, math.radians(10)))
    p = pl.cur.placements["cup#1"]
    x, y, z = pl.cur.slot_center("cup#1")
    ex = to_base(BoxPose(300.0, 70.0, math.radians(10)), p.pos_mm[0] + p.size_mm[0] / 2, p.pos_mm[1] + p.size_mm[1] / 2)
    assert (x, y) == pytest.approx(ex) and z == pytest.approx(ORIGIN[2] + p.pos_mm[2])
    assert pl.cur.slot_yaw("cup#1") == pytest.approx(yaw0 + math.radians(10))


def test_set_box_pose_moves_cur_and_next_plan():
    pl, _ = planner_with_plan()
    pl.set_box_pose(BoxPose(320.0, 60.0, math.radians(-2)))
    assert pl.cur.box_origin[:2] == (320.0, 60.0) and pl.cur.box_origin[2] == ORIGIN[2]
    assert pl.cur.box_yaw == pytest.approx(math.radians(-2))
    bp = pl.box_pose()
    assert (bp.x, bp.y, bp.yaw) == pytest.approx((320.0, 60.0, math.radians(-2)))
    scene = Scene(0.0, (Track("t2", "cup", (550.0, -150.0, 0.0), conf=1.0),))
    plan2 = pl.plan("o2", 1, [("cup#1", "cup")], [], scene)
    pl.adopt(plan2)
    assert pl.cur.box_origin[:2] == (320.0, 60.0) and pl.cur.box_yaw == pytest.approx(math.radians(-2))


def test_plan_steps_carry_in_box():
    pl, plan = planner_with_plan()
    s = plan.steps[0]
    p = pl.cur.placements["cup#1"]
    assert s.in_box[:2] == pytest.approx((p.pos_mm[0] + p.size_mm[0] / 2, p.pos_mm[1] + p.size_mm[1] / 2))


def test_lock_uses_box_frame():
    pl, plan = planner_with_plan()
    pose = BoxPose(330.0, 70.0, math.radians(5))
    pl.set_box_pose(pose)
    x, y = to_base(pose, 120.0, 60.0)
    scene = Scene(1.0, (Track("t1", "cup", (x, y, 40.0), yaw=math.radians(5.0), conf=1.0),))   # 장면 트랙 yaw 는 rad (adapters._scene)
    (s, p), = pl._lock([plan.steps[0]], scene)
    assert (p.pos_mm[0] + p.size_mm[0] / 2, p.pos_mm[1] + p.size_mm[1] / 2) == pytest.approx((120.0, 60.0), abs=1.0)
    assert s.in_box[:2] == pytest.approx((120.0, 60.0), abs=1.0)
    assert s.in_box[2] == pytest.approx(0.0, abs=1e-6)


def test_box_region_is_aabb_of_rotated_box():
    from packing_looping.adapters import assemble
    from packing_looping.fakes import KinSim
    sim = KinSim({})
    s, perc, planner, _ = assemble(sim, {"cup": Product((60.0, 50.0, 40.0), 100.0)},
                                   [Box("B003", (340.0, 245.0, 100.0))], {"B003": ORIGIN}, (-150.0, 250.0, -150.0, 300.0))
    planner.cur = planner_with_plan()[0].cur
    planner.set_box_pose(BoxPose(330.0, 70.0, math.radians(10)))
    x0, x1, y0, y1 = perc.box_region(20.0)
    for xb, yb in ((0, 0), (340, 0), (0, 245), (340, 245)):
        x, y = to_base(BoxPose(330.0, 70.0, math.radians(10)), xb, yb)
        assert x0 + 20 <= x + 1e-6 <= x1 - 20 + 2e-6 and y0 + 20 <= y + 1e-6 <= y1 - 20 + 2e-6
