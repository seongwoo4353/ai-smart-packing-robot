"""tcp_motion: /pack 작업 → TCP 경유점 (ROS 없이)."""
import math

import pytest

from packing_planner.grasp import SceneObj
from packing_planner.motion_tasks import tasks_from_plan
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, create_plan
from packing_planner.sim_scene import inventory_to_scene
from pack_control_sim.tcp_motion import ControlConfig, plan_all, tcp_yaw

P = load_product_seed(*seed_paths())
B = load_box_seed(seed_paths()[0])
CFG = PlannerConfig()
BP = (CFG.box_pose.x, CFG.box_pose.y, CFG.box_pose.z, CFG.box_pose.yaw)


def _motions(inv, box="B002", ccfg=ControlConfig()):
    objs, _ = inventory_to_scene(inv, P)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs]
    order = {}
    for o in objs:
        order[o.product_id] = order.get(o.product_id, 0) + 1
    res = create_plan(order, shelf, P, B, CFG, "simple", box)
    assert res.success, res.message
    tasks = tasks_from_plan(res, CFG.box_pose)
    return res, tasks, plan_all(tasks, BP, res.box.inner_mm, ccfg)


def test_normal_item_sequence_and_heights():
    res, tasks, ms = _motions({"마이쮸": 1}, "B001")
    names = [s.name for s in ms[0].steps]
    assert names == ["open", "pre_grasp", "grasp", "close", "lift", "pre_place", "place", "open", "retreat"]
    mv = {s.name: s for s in ms[0].steps if s.kind == "move"}
    # 마이쮸 실측 높이 12: 파지 깊이 7.2 → 집기 z = 작업면 34 + (12 − 7.2) = 38.8mm, 놓기 z = 4.8 + 2 = 6.8mm
    assert mv["grasp"].posx[2] == pytest.approx(38.8)
    assert mv["place"].posx[2] == pytest.approx(6.8)
    assert mv["pre_grasp"].posx[2] == mv["lift"].posx[2] > mv["grasp"].posx[2]
    assert all(s.posx[4] == pytest.approx(180.0) for s in mv.values())          # 툴이 아래를 향함
    grip = [s for s in ms[0].steps if s.kind == "gripper"]
    assert [g.width_mm for g in grip] == [51.0, 31.0, 51.0]                     # 벌림 · 쥠 · 벌림 (실측 폭 31)


def test_db_packable_set_all_reachable():
    """DB 실측: 빼빼로 · 오레오 · 마이쮸 → 2호(B002), 모든 경유점 도달 범위 안."""
    res, tasks, ms = _motions({"빼빼로": 1, "오레오": 1, "마이쮸": 1}, "B002")
    assert all(not m.unreachable_step for m in ms) and len(ms) == 3
    assert all(s.posx[2] > 0 for m in ms for s in m.steps if s.kind == "move")


def test_pushed_item_sequence():
    """밀어서 세우는 물건 경유점 (가정값 시드의 빼빼로 160×90×20 + 몽쉘 230×110×60 → 2호에서 빼빼로를 세움)."""
    import os
    from packing_planner.ontology import load_box_seed as lb, load_product_seed as lp
    d = os.path.join(os.path.dirname(__file__), "..", "..", "packing_planner", "test", "data")
    pp, bb = lp(os.path.join(d, "assumed_mongo_seed.json"), os.path.join(d, "assumed_ontology_seed.json")), \
        lb(os.path.join(d, "assumed_mongo_seed.json"))
    objs, _ = inventory_to_scene({"빼빼로": 1, "몽쉘": 1}, pp)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs]
    r = create_plan({o.product_id: 1 for o in objs}, shelf, pp, bb, CFG, "simple", "B002")
    assert r.success, r.message
    tasks = tasks_from_plan(r, CFG.box_pose)
    ms = plan_all(tasks, BP, r.box.inner_mm)
    pep = next(m for t, m in zip(tasks, ms) if t.product_id == "P001")
    names = [s.name for s in pep.steps]
    for n in ("station_place", "push_start", "push_end", "perceive", "re_grasp", "place"):
        assert n in names
    mv = {s.name: s for s in pep.steps if s.kind == "move"}
    assert mv["push_start"].posx[2] == mv["push_end"].posx[2]                    # 수평으로 밀기
    assert mv["push_end"].posx[0] > mv["push_start"].posx[0]                     # 미는 방향 +x (station yaw 0)
    # 세운 빼빼로(높이 90)를 상자 바닥에: 놓기 z = 0 + (90 − 20) + 2 = 72
    assert mv["place"].posx[2] == pytest.approx(72.0)


def test_out_of_reach_detected():
    far = ControlConfig(reach_max_mm=300.0)
    _, _, ms = _motions({"마이쮸": 1}, "B001", far)
    assert ms[0].unreachable_step != ""


def test_finger_axis_offset():
    assert tcp_yaw(math.pi / 2, ControlConfig(finger_axis="y")) == pytest.approx(0.0)
    assert tcp_yaw(math.pi / 2, ControlConfig(finger_axis="x")) == pytest.approx(math.pi / 2)


def test_shelf_to_base_offset_moves_all_points():
    _, _, a = _motions({"마이쮸": 1}, "B001")
    _, _, b = _motions({"마이쮸": 1}, "B001", ControlConfig(shelf_to_base=(0.1, 0.0, 0.0, 0.0), reach_max_mm=900))
    pa = [s.posx for s in a[0].steps if s.kind == "move"]
    pb = [s.posx for s in b[0].steps if s.kind == "move"]
    assert all(q[0] == pytest.approx(p[0] + 100.0) and q[1] == pytest.approx(p[1]) for p, q in zip(pa, pb))
