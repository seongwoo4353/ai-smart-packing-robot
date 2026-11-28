"""시험용 가짜 인지 · 가짜 제어(sim_scene) + 시드 대체 경로 테스트 (ROS 없이)."""
import math
import os

from packing_planner.grasp import SceneObj
from packing_planner.ontology import load_box_seed, load_product_seed, seed_paths
from packing_planner.planner import PlannerConfig, create_plan, plan_in_boxes, replan_remaining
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
    assert resolve_name("빼빼로", PRODUCTS) == "P001"
    assert resolve_name("빼빼로 아몬드", PRODUCTS) == "P001"
    assert resolve_name("P002", PRODUCTS) == "P002" and resolve_name("P002", PRODUCTS) == "P002"
    assert resolve_name("계란", PRODUCTS) == ""


def test_inventory_to_scene_layout():
    objs, warns = inventory_to_scene({"빼빼로": 2, "오레오": 1, "계란": 3}, PRODUCTS)
    assert len(objs) == 3 and len(warns) == 1 and "계란" in warns[0]
    assert [o.instance_id for o in objs] == ["SIM-1", "SIM-2", "SIM-3"]
    assert all(o.y_m < 0 for o in objs)                                     # 결정사항: 선반 Y− 영역
    assert all(math.dist((o.x_m, o.y_m, 0.25), (0, 0, 0)) < 0.70 for o in objs)   # 이동 높이에서도 도달 724mm 안
    again, _ = inventory_to_scene({"빼빼로": 2, "오레오": 1, "계란": 3}, PRODUCTS)
    assert [(o.x_m, o.y_m) for o in again] == [(o.x_m, o.y_m) for o in objs]   # 재인식해도 같은 위치


REAL_SET = {"빼빼로": 1, "오레오": 1, "몽쉘": 1, "마이쮸": 1}     # 실제 선반 위 물건 (2026-11-27)
PACKABLE = {"빼빼로": 1, "오레오": 1, "마이쮸": 1}               # DB 실측 크기로 RG2 가 다룰 수 있는 것


def test_real_set_scene_reachable_and_pie_standing():
    objs, warns = inventory_to_scene(REAL_SET, PRODUCTS)
    assert len(objs) == 4 and all(0.2 < math.dist((o.x_m, o.y_m, 0.25), (0, 0, 0)) < 0.70 for o in objs)
    pie = next(o for o in objs if o.product_id == "P004")
    assert pie.quat != (0.0, 0.0, 0.0, 1.0) and any("pie" in w for w in warns)   # 눕히면 폭 202 → 세워 둠


def _real_plan(inv, box):
    shelf, _ = _scene(inv)
    order = {}
    for o in shelf:
        order[o.product_id] = order.get(o.product_id, 0) + 1
    return create_plan(order, shelf, PRODUCTS, BOXES, PlannerConfig(), "simple", box)


def test_db_seed_is_real_measurement():
    """config 시드 = MongoDB 내보내기 (P00x · B00x · 실측 mm)."""
    assert sorted(PRODUCTS) == ["P001", "P002", "P003", "P004"]
    assert PRODUCTS["P001"].product_name == "peppero_almond" and PRODUCTS["P001"].local_dims() == (164, 88, 25)
    assert [b.box_id for b in BOXES] == ["B001", "B002", "B003"]


def test_real_packable_set_fits_box2():
    res = _real_plan(PACKABLE, "B002")
    assert res.success, res.message
    assert sorted(it.product_id for it in res.items) == ["P001", "P002", "P003"]


def test_pie_push_down_only_fits_large_box():
    """DB 실측 pie 235×202×58: 두께 58 을 쥐고 세워 넣은 뒤 밀어 눕힘 → 눕힌 235×202 는 2-1호(B003)에만 들어감."""
    for box in ("B001", "B002"):
        assert _real_plan({"몽쉘": 1}, box).error_code == "BOX_TOO_SMALL"
    res = _real_plan({"몽쉘": 1}, "B003")
    assert res.success, res.message
    it = res.items[0]
    assert it.placement.item.push_down and it.grip_width_mm == 58 and it.placement.size_mm[2] == 58


def test_real_set_all_four_with_pie_push_down():
    """실제 4종: 상자 자동 선택(plan_in_boxes) → 2-1호. 상자 위치 가정값(0.45, −0.30)은 먼 구석이 도달 밖이라
    가까운 위치로 둔다 (box_pose 실측 필요)."""
    from dataclasses import replace as _r
    from packing_planner.transforms import BoxPose
    shelf, _ = _scene(REAL_SET)
    cfg = _r(PlannerConfig(), box_pose=BoxPose(0.30, -0.25, 0.0, 0.0))
    res = plan_in_boxes({o.product_id: 1 for o in shelf}, shelf, PRODUCTS, BOXES, cfg)
    assert res.success and res.box.box_id == "B003" and len(res.items) == 4
    assert [it.product_id for it in res.items if it.placement.item.push_down] == ["P004"]


def test_real_packable_set_too_small_box_fails():
    res = _real_plan(PACKABLE, "B001")                         # 오레오 222 + 간격 > 1호 211
    assert res.error_code == "BOX_TOO_SMALL" and "소(1호)" in res.message and "더 큰 상자로 바꾸세요" in res.message


def test_inventory_objects_do_not_overlap():
    import math
    from packing_planner.box_selector import measure_from_pose
    objs, warns = inventory_to_scene({"오레오": 2, "빼빼로": 2, "마이쮸": 1}, PRODUCTS)
    assert len(objs) == 5, warns                                # 작업대 홈 위에 다 놓임 (필요하면 90° 돌려서)
    boxes = []
    for o in objs:
        L, W, H = (v / 1000 for v in PRODUCTS[o.product_id].local_dims())
        lo, sh, _, yaw = measure_from_pose((L, W, H), o.quat)   # 위에서 본 긴 변 · 짧은 변 · 긴 변 방향
        hx, hy = (lo / 2, sh / 2) if abs(math.cos(yaw)) > 0.7 else (sh / 2, lo / 2)
        boxes.append((o.x_m * 1000 - hx, o.x_m * 1000 + hx, -o.y_m * 1000 - hy, -o.y_m * 1000 + hy))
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
    res = plan_in_boxes({"P001": 2, "P003": 2}, shelf, PRODUCTS, BOXES, cfg)
    assert res.success, res.message
    ids = [it.instance_id for it in res.items]
    sim = simulate_pack(ids, [it.placement.pos_mm for it in res.items], 1, "GRASP_FAILED")
    re = replan_remaining(res, len(sim.completed_ids), sim.failed_item_id, sim.reason_code, shelf, PRODUCTS, cfg)
    assert re.success, re.message
    assert [i.instance_id for i in re.fixed_items] == ids[:1] and len(re.items) == 3
    assert simulate_pack([i.instance_id for i in re.items], [i.placement.pos_mm for i in re.items]).success
