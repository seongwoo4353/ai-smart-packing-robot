"""시험용 가짜 인지 · 가짜 제어(sim_scene) + 시드 대체 경로 테스트 (ROS 없이)."""
import math
import os

from packing_planner.grasp import SceneObj
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, create_plan, replan_remaining
from packing_planner.sim_scene import inventory_to_scene, resolve_name, simulate_pack

MONGO, ONTO = seed_paths()
PRODUCTS = load_product_seed(MONGO, ONTO)
BOXES = load_box_seed(MONGO)


def _scene(inv):
    objs, warns = inventory_to_scene(inv, PRODUCTS)
    return [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs], warns


def test_seed_paths_found_without_ros():
    assert all(os.path.exists(p) for p in seed_paths())


def test_resolve_name_aliases_and_ids():
    assert resolve_name("빼빼로", PRODUCTS) == "pepero_box"
    assert resolve_name("빼빼로 아몬드", PRODUCTS) == "pepero_box"
    assert resolve_name("oreo_box", PRODUCTS) == "oreo_box"
    assert resolve_name("계란", PRODUCTS) == ""


def test_inventory_to_scene_layout():
    objs, warns = inventory_to_scene({"빼빼로": 2, "오레오": 1, "계란": 3}, PRODUCTS)
    assert len(objs) == 3 and len(warns) == 1 and "계란" in warns[0]
    assert [o.instance_id for o in objs] == ["SIM-1", "SIM-2", "SIM-3"]
    assert all(o.y_m < 0 for o in objs)                                     # 결정사항: 선반 Y− 영역
    assert all(math.dist((o.x_m, o.y_m, 0.25), (0, 0, 0)) < 0.70 for o in objs)   # 이동 높이에서도 도달 724mm 안
    again, _ = inventory_to_scene({"빼빼로": 2, "오레오": 1, "계란": 3}, PRODUCTS)
    assert [(o.x_m, o.y_m) for o in again] == [(o.x_m, o.y_m) for o in objs]   # 재인식해도 같은 위치


def test_default_inventory_all_reachable():
    objs, _ = inventory_to_scene({"빼빼로": 2, "오레오": 1, "마이쮸": 2}, PRODUCTS)
    assert len(objs) == 5 and all(0.2 < math.dist((o.x_m, o.y_m, 0.25), (0, 0, 0)) < 0.70 for o in objs)


def test_inventory_objects_do_not_overlap():
    objs, _ = inventory_to_scene({"오레오": 2, "빼빼로": 2, "마이쮸": 1}, PRODUCTS)
    boxes = []
    for o in objs:
        L, W, _ = PRODUCTS[o.product_id].local_dims()
        boxes.append((o.x_m * 1000 - L / 2, o.x_m * 1000 + L / 2, -o.y_m * 1000 - W / 2, -o.y_m * 1000 + W / 2))
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            a, b = boxes[i], boxes[j]
            assert a[1] <= b[0] or b[1] <= a[0] or a[3] <= b[2] or b[3] <= a[2]


def test_simulate_pack_success_and_failures():
    ids, corners = ["A", "B", "C"], [(6, 16, 0), (100, 16, 0), (6, 16, 20)]
    ok = simulate_pack(ids, corners)
    assert ok.success and ok.completed_ids == ids
    g = simulate_pack(ids, corners, 1, "GRASP_FAILED")
    assert not g.success and g.completed_ids == ["A"] and g.failed_item_id == "B" and g.failed_stage == "grasp"
    p = simulate_pack(ids, corners, 2, "PLACE_OFFSET")
    assert p.placed_actual == {"C": (14.0, 16, 20)}


def test_sim_flow_plan_fail_replan():
    """가짜 인지 → 계획 → 가짜 /pack 에서 2번째 실패 → 재인식(같은 물체) → 남은 물건 재계획 → 성공."""
    shelf, _ = _scene({"빼빼로": 2, "마이쮸": 2})
    cfg = PlannerConfig()
    res = create_plan({"pepero_box": 2, "mychew": 2}, shelf, PRODUCTS, BOXES, cfg)
    assert res.success, res.message
    ids = [it.instance_id for it in res.items]
    sim = simulate_pack(ids, [it.placement.pos_mm for it in res.items], 1, "GRASP_FAILED")
    re = replan_remaining(res, len(sim.completed_ids), sim.failed_item_id, sim.reason_code, shelf, PRODUCTS, cfg)
    assert re.success, re.message
    assert [i.instance_id for i in re.fixed_items] == ids[:1] and len(re.items) == 3
    assert simulate_pack([i.instance_id for i in re.items], [i.placement.pos_mm for i in re.items]).success
