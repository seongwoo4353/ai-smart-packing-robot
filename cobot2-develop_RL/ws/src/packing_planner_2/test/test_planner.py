"""ROS 없이 실행되는 계획 파트 테스트: python3 -m pytest test/ -q

데이터: config/mongo_seed.json (MongoDB ERD 필드) + config/ontology_seed.json (온톨로지 속성). 치수는 가정값.
물건은 4종(18:25 팀 결정): 빼빼로(pepero_almond) · 오레오(OREO_original) · 몽쉘(pie) · 마이쮸(jelly_red).
Phase 2·3 속성(귀중품·취급주의·온도)이 필요한 테스트는 이 4종에 속성만 바꿔서 쓴다 (snack()).
"""
import json
from dataclasses import replace
import math
import os

import numpy as np
import pytest

from packing_planner.bin_packing import (Box, GripperSpec, Item, PackingConfig, Placement, check_placement,
                                         icepack_contact_ratio)
from packing_planner.box_selector import RuleConfig, footprint_fits, measure_from_pose, select_box
from packing_planner.db_schema import BoxSpec, Order, PerceptionResult, Product, check_references
from packing_planner.grasp import SceneObj
from packing_planner.ontology import PlanningError, ProductInfo, load_box_seed, load_product_seed
from packing_planner.order_json import parse_voice_order
from packing_planner.planner import IcePackConfig, PlannerConfig, _phase_mask, create_plan, plan_in_boxes, to_packing_result
from packing_planner.transforms import BoxPose, matrix_to_zyz_deg, quat_from_yaw, quat_to_matrix, tool_down_quat

# 알고리즘 시험은 고정된 가정값 시드를 쓴다 (실측 DB 값이 바뀌어도 기대값이 흔들리지 않게).
# 실제 DB 값(config/mongo_seed.json = MongoDB 내보내기)은 test_mongo_source.py 에서 본다.
CDIR = os.path.join(os.path.dirname(__file__), "data")
MONGO, ONTO_F = os.path.join(CDIR, "assumed_mongo_seed.json"), os.path.join(CDIR, "assumed_ontology_seed.json")
PRODUCTS = load_product_seed(MONGO, ONTO_F)
BOXES = load_box_seed(MONGO)
GRIP, CFG = GripperSpec(), PackingConfig()
# 2026-11-27 이전 설정 (간격 6mm · 높이 여유 6mm · 손가락 여유 10mm). 그 장치 자체를 시험할 때만 쓴다
CFG6 = PackingConfig(tolerance_mm=6.0, height_margin_mm=6.0)
GRIP10 = GripperSpec(finger_clearance_mm=10.0)
# 알고리즘 자체 검증용: 17:28 이전 그리퍼 여유(벌림 +10, 손가락 공간 0). 실제 설정 결과는 test_gripper_* 참고
GRIP_ALG = GripperSpec(open_margin_mm=10.0, finger_clearance_mm=0.0)
SPOTS = [(0.20, -0.45), (0.32, -0.45), (0.44, -0.45), (0.20, -0.35), (0.32, -0.35)]
SNACKS = ["P001", "P002", "P004", "P003"]
GRIPPABLE = ["P001", "P002", "P003"]        # 몽쉘은 눕힌 자세 짧은 변 110 + 20 > 110 → 위에서 못 집음


def snack(pid, new_id=None, **props):
    """4종 과자 중 하나를 크기는 그대로, 온톨로지 속성만 바꿔서 만든다 (Phase 2·3 · 온도 테스트용)."""
    from dataclasses import replace as _r
    p = _r(PRODUCTS[pid], **props)
    return _r(p, product_id=new_id) if new_id else p


def scene_for(ids, conf=0.9, products=PRODUCTS, measured=True):
    out = []
    for k, pid in enumerate(ids):
        p = products[pid]
        dims = (p.length_mm / 1000, p.width_mm / 1000, p.height_mm / 1000) if measured else (0.0, 0.0, 0.0)
        out.append(SceneObj(f"INST-{k + 1}", pid, conf, SPOTS[k][0], SPOTS[k][1], 0.0, 0.0, dims,
                            quat_from_yaw(0.1 * k) if measured else None, f"PER-{k + 1}"))
    return out


P3 = PlannerConfig(phase=3)


def plan(ids, cfg=PlannerConfig(), products=PRODUCTS, conf=0.9, mode="simple"):
    order = {}
    for i in ids:
        order[i] = order.get(i, 0) + 1
    return plan_in_boxes(order, scene_for(ids, conf, products), products, BOXES, cfg, mode)


def no_stack_violations(items):
    ps = [it.placement for it in items]
    return [(u.item.product_id, l.item.product_id) for u in ps for l in ps
            if l is not u and abs(u.pos_mm[2] - l.top) <= 1
            and u.pos_mm[0] < l.hi(0) and l.pos_mm[0] < u.hi(0) and u.pos_mm[1] < l.hi(1) and l.pos_mm[1] < u.hi(1)
            and l.item.no_stack_reason(CFG)]


# ---------------------------------------------------------------- MongoDB ERD · 온톨로지
def test_seed_uses_erd_fields():
    import json
    mongo = json.load(open(MONGO, encoding="utf-8"))
    assert set(mongo["products"][0]) == {"product_id", "product_name", "width", "length", "height"}
    assert {"box_id", "box_name", "width", "length", "height"} <= set(mongo["boxes"][0])   # + size · post_no (DB)
    assert [(b.box_id, b.length, b.width, b.height) for b in BOXES] == [
        ("B001", 211, 180, 90), ("B002", 260, 170, 150), ("B003", 340, 245, 100)]


def test_seed_is_four_snacks():
    assert set(PRODUCTS) == set(SNACKS)
    assert {p.product_name for p in PRODUCTS.values()} == {"pepero_almond", "OREO_original", "pie", "jelly_red"}


def test_ontology_valuable_flag():
    assert not any(p.is_valuable for p in PRODUCTS.values())          # Phase 1 과자 4종은 일반 물건
    valuable = snack("P003", is_valuable=True)                      # Phase 3 가정: 마이쮸를 귀중품으로
    item = Item("x", "P003", valuable.local_dims(), is_valuable=True)
    assert item.no_stack_reason(CFG) == "귀중품"


# MongoDB 실제 스키마 (Atlas, 2026-11-26 19:02) 필드 이름 그대로
ORDER_FIELDS = {"order_id", "order_status", "mode", "items", "conditions", "raw_text"}
PACKING_FIELDS = {"packing_result_id", "order_id", "box_id", "packing_status", "placements"}
INSTANCE_FIELDS = {"instance_id", "product_id", "perception_result_id", "instance_pose"}


def test_order_doc_matches_atlas_schema():
    o = Order.from_doc({"order_id": "ORD001", "order_status": "ok", "mode": "simple", "conditions": [],
                        "raw_text": "빼빼로 두 개 포장해 줘",
                        "items": [{"name": "빼빼로", "count": 2, "product_id": "P001"}]})
    assert o.items[0].product_id == "P001" and o.items[0].count == 2
    assert set(o.to_doc()) == ORDER_FIELDS and set(o.to_doc()["items"][0]) == {"name", "count", "product_id"}


def test_order_items_product_id_filled_by_planner():
    """음성 노드는 name·count 만 보냄 → 계획이 이름을 매칭해 Order.items[].product_id(FK)를 채운다."""
    from packing_planner.order_json import order_document
    parsed = parse_order(NEW_ORDER)
    links: dict = {}
    resolve_order(parsed, scene_for(["P001", "P001"]), {k: v.product_name for k, v in PRODUCTS.items()},
                  links=links)
    doc = order_document(parsed, links).to_doc()
    # 실제 스키마 + 상자 정보(box · box_id · box_source, 2026-11-27 통합: DB Order 에 추가 필요). 값이 있을 때만 들어감
    assert ORDER_FIELDS <= set(doc) <= ORDER_FIELDS | {"box", "box_id", "box_source"}
    assert doc["items"] == [{"name": "pepero_almond", "count": 2, "product_id": "P001"}]


def test_packing_result_matches_atlas_schema():
    res = plan(["P003", "P002"])
    doc = to_packing_result(res, "ORD001", "PK001", "completed").to_doc()
    assert set(doc) == PACKING_FIELDS and doc["box_id"] == res.box.box_id and doc["packing_status"] == "completed"
    assert [p["instance_id"] for p in doc["placements"]] == [it.instance_id for it in res.items]   # 적재 순서
    pl = doc["placements"][0]
    assert set(pl) == {"instance_id", "position", "rotation"}
    assert set(pl["position"]) == set(pl["rotation"]) == {"x", "y", "z"}
    assert pl["rotation"]["x"] == pl["rotation"]["y"] == 0.0                     # 세운 그대로 (z축 회전만)
    from packing_planner.planner import PlanResult
    failed = PlanResult(False, "NO_FEASIBLE_BOX", "시험용 실패")
    assert to_packing_result(failed, "ORD001", "PK001").to_doc()["packing_status"] == "failed"


def test_perception_result_doc_reads_detections():
    d = {"perception_result_id": "PR001", "order_id": "ORD001", "original_image_path": "a.jpg",
         "cropped_image_path": "b.jpg",
         "detections": [{"product_id": "P001", "class_name": "peppero_almond", "confidence": 0.92,
                         "pose": {"position": {"x": 0.2, "y": -0.45, "z": 0.0},
                                  "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}, "frame_id": "shelf"}}]}
    r = PerceptionResult.from_doc(d)
    assert r.detections[0].class_name == "peppero_almond" and r.detections[0].frame_id == "shelf"


def test_foreign_key_check():
    """FK 는 MongoDB 가 강제하지 않으므로 계획이 저장 전에 검사한다."""
    from packing_planner.planner import product_instances
    res = plan(["P003", "P002"])
    pr = to_packing_result(res, "ORD001", "PK001", "completed")
    inst = product_instances(scene_for(["P003", "P002"]))
    ok = check_references(product_ids=PRODUCTS, box_ids=[b.box_id for b in BOXES], instances=inst, packing=pr)
    assert ok == []
    bad = check_references(product_ids=PRODUCTS, box_ids=["B001"], instances=inst[:1], packing=pr)
    assert any("box_id" in e for e in bad) and any("placements" in e for e in bad)


# ---------------------------------------------------------------- 음성 JSON
VOICE = {"run_id": "2026-11-26_001", "raw_text": "포장해줘", "status": "ok", "mode": "simple",
         "items": [], "conditions": [], "question": ""}


def test_voice_empty_items_means_all_detected():
    objs = scene_for(["P002", "P003", "P001"])
    run_id, order, warns = parse_voice_order(VOICE, objs)
    assert run_id == "2026-11-26_001"
    assert order == {"P002": 1, "P003": 1, "P001": 1}
    assert any("전부 적재" in w for w in warns)


def test_voice_items_and_status():
    _, order, _ = parse_voice_order({**VOICE, "items": [{"product_id": "P003", "quantity": 2}, "P002"]}, [])
    assert order == {"P003": 2, "P002": 1}
    with pytest.raises(PlanningError) as e:
        parse_voice_order({**VOICE, "status": "need_clarification", "question": "어떤 과자요?"}, [])
    assert e.value.code == "ORDER_NOT_READY" and "과자" in e.value.message


# ---------------------------------------------------------------- 규칙 1: 크기 검출
def test_measure_upright_and_lying():
    L, W, H, yaw = measure_from_pose((0.20, 0.05, 0.05), quat_from_yaw(math.radians(30)))
    assert (L, W, H) == pytest.approx((200, 50, 50)) and yaw == pytest.approx(math.radians(30))
    # 물건 x축 기준 90° 눕힘: 물건 y축(140mm)이 위를 향함 → 높이 140
    q = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))
    L, W, H, _ = measure_from_pose((0.20, 0.14, 0.03), q)
    assert H == pytest.approx(140) and (L, W) == pytest.approx((200, 30))


# ---------------------------------------------------------------- 규칙 2·3: 상자 선택 (면적 → 높이)
def _items(*dims):
    return [Item(f"I{k}", f"p{k}", d, weight_g=100) for k, d in enumerate(dims)]


def _boxes():
    return [Box("B001", (211, 180, 90)), Box("B002", (260, 170, 150)), Box("B003", (340, 245, 100))]


def test_rule_footprint_then_height():
    # 긴 변 300 → 1·2호 바닥 탈락 → 2-1호
    box, _, tr = select_box(_items((300, 80, 40)), _boxes(), GRIP, CFG)
    assert box.box_id == "B003" and not tr[0].footprint_ok and not tr[1].footprint_ok
    # 높이 120 → 1호 높이 탈락(90) → 2호(150)
    box, _, tr = select_box(_items((150, 80, 120)), _boxes(), GRIP, CFG)
    assert box.box_id == "B002" and tr[0].footprint_ok and not tr[0].height_ok


def test_rule_box2_narrower_than_box1():
    # 짧은 변 165 (+간격 6×2, 이전 설정): 1호(180)는 바닥 통과, 2호(170)는 바닥 탈락. 높이 95면 1호 탈락 → 2-1호로 건너뜀
    box, _, tr = select_box(_items((195, 165, 95)), _boxes(), GRIP, CFG6)
    assert tr[0].footprint_ok and not tr[0].height_ok and not tr[1].footprint_ok
    assert box is None or box.box_id == "B003"


# ---------------------------------------------------------------- 규칙 4: 긴 면 + 짧은 면 > 상자 긴 면 → 2층
def test_rule4_second_layer():
    # 1호 긴 면 211: 첫 물건 긴 면 190 + 다음 물건 짧은 면 60 > 211 → 2층
    box, pls, tr = select_box(_items((190, 90, 30), (100, 60, 30)), _boxes()[:1], GRIP, CFG)
    assert tr[0].layers == [["I0"], ["I1"]]
    assert box is not None and pls[1].pos_mm[2] == pytest.approx(30)


def test_rule4_same_layer_when_fits():
    # 120 + 60 ≤ 211 → 같은 층
    _, _, tr = select_box(_items((120, 100, 30), (100, 60, 30)), _boxes()[:1], GRIP_ALG, CFG)
    assert tr[0].layers == [["I0", "I1"]]


def test_rule4_photo_stack():
    """사진 방식: 바닥 면적 큰 상자 1층, 작은 상자 2개 2층."""
    big, mid, small = (200, 100, 40), (150, 60, 30), (140, 50, 25)
    box, pls, tr = select_box(_items(small, big, mid), _boxes(), GRIP_ALG, CFG)
    assert box is not None
    first_layer = tr[[t.selected for t in tr].index(True)].layers[0]
    assert first_layer[0] == "I1"                       # 가장 큰 물건이 1층 첫 번째


def test_rule_mode_end_to_end_records_traces():
    res = plan(["P002", "P001", "P003"], cfg=PlannerConfig(mode="rule"))
    assert res.success and res.box_traces
    assert res.method in ("rule", "search")


# ---------------------------------------------------------------- Phase 01 · 02 · 예외
def test_monshell_push_down_grips_thinnest_side():
    """몽쉘 230×110×60: 눕히면 110 + 20 > RG2 → 밀어 놓기 (두께 60 을 쥐고 세워 넣은 뒤 밀어 눕힘, 2026-11-27)."""
    res = plan(["P004", "P002"])
    assert res.success, res.message
    mon = next(it for it in res.items if it.product_id == "P004")
    assert mon.placement.item.push_down and mon.grip_width_mm == 60 and mon.placement.size_mm[2] == 60
    assert any("밀어 놓기" in w for w in res.warnings)


def test_too_wide_even_thinnest_side_is_rejected():
    """가장 얇은 변도 RG2 로 못 잡으면 (예: 200×150×100) 계획 전에 거른다."""
    big = {"BIG": ProductInfo("BIG", "big", 150, 200, 100)}
    objs = [SceneObj("I1", "BIG", 0.9, 0.3, -0.3, 0.05, 0.0)]
    res = plan_in_boxes({"BIG": 1}, objs, big, BOXES, PlannerConfig())
    assert res.error_code == "GRIP_WIDTH_EXCEEDED"


def test_monshell_standing_on_side_is_grippable():
    """옆으로 세워 두면(높이 110, 짧은 변 60) 60 + 20 = 80 ≤ 110 → 집을 수 있음. 높이 110 이라 2호."""
    q = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))       # 상품 y축(110)이 위로
    obj = [SceneObj("INST-1", "P004", 0.9, 0.3, -0.4, 0.0, 0.0, (0.0, 0.0, 0.0), q)]
    res = plan_in_boxes({"P004": 1}, obj, PRODUCTS, BOXES, PlannerConfig())
    assert res.success and res.box.box_id == "B002" and res.items[0].grip_width_mm == pytest.approx(60)


def _p3_products():
    """Phase 3 가정: 마이쮸 = 귀중품, 빼빼로 = 취급주의(부서지기 쉬움 0.8). 크기는 그대로."""
    return {**PRODUCTS, "P003": snack("P003", is_valuable=True),
            "P001": snack("P001", fragility=0.8)}


def test_phase03_combinations_are_valid_when_planned():
    import itertools
    prods = _p3_products()
    for n in range(2, 6):
        for combo in itertools.combinations_with_replacement(GRIPPABLE, n):
            res = plan(list(combo), cfg=P3, products=prods)
            # 오레오 5개처럼 어느 상자에도 안 들어가면 3D 탐색 대안까지 가서 NO_FEASIBLE_BOX / UNREACHABLE
            assert res.error_code in ("OK", "NO_FEASIBLE_BOX", "UNREACHABLE"), (combo, res.message)
            if res.success:
                assert no_stack_violations(res.items) == [], combo


def _temp_products():
    """온도 층 테스트 가정: 같은 과자를 냉장·냉동 보관했다고 보고 온도 속성만 바꾼다."""
    return {"pepero_cold": snack("P001", "pepero_cold", temperature="cold"),
            "mychew_frozen": snack("P003", "mychew_frozen", temperature="frozen"),
            "oreo_room": snack("P002", "oreo_room"),
            "mychew_room": snack("P003", "mychew_room")}


def test_cold_not_on_room_item():
    # 상온 빼빼로(160×90×20) 위에 냉장 마이쮸(120×30×10)를 올리면 안 됨, 상온 마이쮸는 됨
    room = Placement(Item("R", "P001", (160, 90, 20), temperature="room"), (16, 50, 0), (160, 90, 20),
                     (0, 1, 2), 1, 1, 90, 15)
    cold = Item("C", "P003", (120, 30, 10), temperature="cold")
    box = Box("b", (220, 190, 90))
    assert check_placement((30, 80, 20), (120, 30, 10), 1, box, [room], GRIP, CFG, cold) is None
    assert check_placement((30, 80, 20), (120, 30, 10), 1, box, [room], GRIP, CFG,
                           Item("R2", "P003", (120, 30, 10))) is not None


def test_phase1_cold_bottom_room_top():
    prods = _temp_products()
    res = plan(list(prods), products=prods)
    assert res.success, res.message
    ps = [it.placement for it in res.items]
    for p in ps:
        if p.item.is_cold:
            for q in ps:
                if q is not p and abs(p.pos_mm[2] - q.top) < 1 and q.pos_mm[0] < p.hi(0) and p.pos_mm[0] < q.hi(0) \
                        and q.pos_mm[1] < p.hi(1) and p.pos_mm[1] < q.hi(1):
                    assert q.item.is_cold, f"{p.item.product_id} 이 상온 {q.item.product_id} 위에 있음"
    first = [it.placement.item.temperature for it in res.items][:2]
    assert set(first) <= {"cold", "frozen"}               # 차가운 것부터 적재


def test_same_kind_mode_groups_items():
    ids = ["P001", "P003", "P001", "P003"]
    res = plan(ids, mode="same_kind")
    assert res.success
    seq = [it.product_id for it in res.items]
    assert seq in (["P001", "P001", "P003", "P003"], ["P003", "P003", "P001", "P001"])


def test_phase_mask():
    valuable = snack("P003", is_valuable=True)
    assert _phase_mask(valuable, 1).is_valuable is False and _phase_mask(valuable, 3).is_valuable is True
    round_ = snack("P002", shape="cylinder")                     # Phase 2 형태 규칙 확인용 가정
    assert _phase_mask(round_, 1).shape == "box" and _phase_mask(round_, 2).shape == "cylinder"


def test_icepack_contact_ratio():
    ice = Item("I", "icepack", (150, 100, 20), 300, temperature="frozen", is_icepack=True)
    cold = Item("M", "c", (60, 60, 100), 220, temperature="cold")
    pi = Placement(ice, (3, 3, 0), (150, 100, 20), (0, 1, 2), 1, 1, 100, 15)
    top = Placement(cold, (10, 10, 20), (60, 60, 100), (0, 1, 2), 1, 1, 60, 15)
    assert icepack_contact_ratio([pi, top], 3.0) == pytest.approx(3600 / 30000)


def test_error_codes():
    six = {"P001": 3, "P002": 2, "P003": 1}
    assert plan_in_boxes(six, [], PRODUCTS, BOXES, PlannerConfig()).error_code == "TOO_MANY_ITEMS"
    assert plan_in_boxes({"P003": 2}, scene_for(["P003"]), PRODUCTS, BOXES, PlannerConfig()).error_code == "ORDER_MISMATCH"
    assert plan(["P003"], conf=0.3).error_code == "ORDER_MISMATCH"
    assert plan_in_boxes({"tofu": 1}, [], PRODUCTS, BOXES, PlannerConfig()).error_code == "UNKNOWN_PRODUCT"


def test_negative_y_and_reach():
    res = plan(["P002", "P003"])
    assert all(p.position[1] <= 0 for it in res.items for p in it.poses.values())
    # Y+ 자리: 분기 한정이 실행 검사(도달)로 거르면 UNREACHABLE, 마지막 검사에서 걸리면 INVALID_PLAN
    assert plan(["P002", "P003"], cfg=PlannerConfig(box_pose=BoxPose(0.45, 0.05, 0, 0))).error_code in (
        "INVALID_PLAN", "UNREACHABLE")
    assert plan(["P002", "P003"], cfg=PlannerConfig(box_pose=BoxPose(1.5, -0.3, 0, 0))).error_code in (
        "UNREACHABLE", "INVALID_PLAN")


# ---------------------------------------------------------------- 변환 (DART posx)
@pytest.mark.parametrize("yaw_deg", [-80, 0, 45, 90])
def test_tool_down_zyz(yaw_deg):
    R = quat_to_matrix(tool_down_quat(math.radians(yaw_deg)))
    assert R[2, 2] == pytest.approx(-1.0) and matrix_to_zyz_deg(R)[1] == pytest.approx(180.0)


def test_zyz_roundtrip():
    rng = np.random.default_rng(0)
    rz = lambda t: np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
    ry = lambda t: np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    for _ in range(30):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        R = quat_to_matrix(tuple(q))
        a, b, c = (math.radians(v) for v in matrix_to_zyz_deg(R))
        assert np.allclose(rz(a) @ ry(b) @ rz(c), R, atol=1e-9)


# ---------------------------------------------------------------- 16:44 결정: 큰 것부터 + EMS
from packing_planner.ems_packing import Space, ems_pack_best, prune, select_box_ems, size_order, split_space
from packing_planner.order_json import parse_order, resolve_order
from packing_planner.planner import measured_instances

G0, C0 = GripperSpec(finger_clearance_mm=0, open_margin_mm=0), PackingConfig(tolerance_mm=0, height_margin_mm=0)


def test_ems_split_and_prune():
    s = Space(0, 0, 0, 200, 160, 100)
    parts = split_space(s, Space(0, 0, 0, 100, 80, 50))
    assert len(parts) == 3                                     # 오른쪽, 뒤, 위 (왼·앞·아래는 두께 0)
    assert prune(parts + [Space(150, 0, 0, 200, 50, 50)], 10) == prune(parts, 10)   # 포함된 공간 제거


@pytest.mark.parametrize("n,box", [(4, (200, 160, 50)), (8, (200, 160, 100))])
def test_ems_perfect_fill_without_clearance(n, box):
    r = ems_pack_best([Item(f"I{k}", "p", (100, 80, 50)) for k in range(n)], Box("t", box), G0, C0)
    assert r.complete and r.utilization == pytest.approx(1.0) and r.spaces == []


def test_ems_fills_gap_beside_big_item():
    mixed = [Item("A", "a", (120, 80, 50)), Item("B", "b", (80, 80, 50)), Item("C", "c", (200, 80, 50))]
    r = ems_pack_best(mixed, Box("t", (200, 160, 50)), G0, C0)
    assert r.complete and r.utilization == pytest.approx(1.0)


def snack_items(ids):
    return [Item(f"{pid}-{k}", pid, PRODUCTS[pid].local_dims(), PRODUCTS[pid].weight_g) for k, pid in enumerate(ids)]


def test_ems_largest_first_order():
    items = snack_items(["P003", "P002", "P001"])          # 부피 14 / 550 / 288 cm³
    assert [i.product_id for i in size_order(items, CFG)] == ["P002", "P001", "P003"]


def test_ems_no_overlap_with_rg2_clearance():
    items = snack_items(["P002", "P001", "P001", "P003", "P003"])
    r, traces = select_box_ems(items, _boxes(), GRIP, CFG)
    assert r is not None and r.complete
    for k, p in enumerate(r.placements):
        assert check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, r.box, r.placements[:k], GRIP, CFG, p.item) \
            is not None


def test_ems_preferred_box_first():
    items = snack_items(["P001"])
    r, traces = select_box_ems(items, _boxes(), GRIP, CFG, "B003")
    assert r.box.box_id == "B003"
    r, _ = select_box_ems(items, _boxes(), GRIP, CFG)
    assert r.box.box_id == "B001"


def test_ems_execution_order_largest_first():
    res = plan(["P002", "P001", "P003"])
    assert res.method in ("ems", "exact")
    floor = [it for it in res.items if it.placement.pos_mm[2] < 1]
    vols = [it.placement.item.volume for it in floor]
    assert vols == sorted(vols, reverse=True)


# ---------------------------------------------------------------- 16:44 주문 JSON 형식
NEW_ORDER = {"order_id": None, "order_status": "ok", "items": [{"name": "빼빼로", "count": 2}],
             "mode": "simple", "raw_text": "빼빼로 두 개 포장해 줘", "box": "large"}


def test_parse_new_order_format():
    p = parse_order(NEW_ORDER)
    assert p.names == {"pepero_almond": 2} and p.box_hint == "large" and p.mode == "simple"   # 한국어 → DB product_name
    assert p.order_id.startswith("ORD-") and any("order_id" in w for w in p.warnings)
    with pytest.raises(PlanningError) as e:
        parse_order({**NEW_ORDER, "order_status": "need_clarification"})
    assert e.value.code == "ORDER_NOT_READY"


def test_resolve_names():
    objs = scene_for(["P001", "P001", "P002"])
    names = {k: v.product_name for k, v in PRODUCTS.items()}
    order, warns = resolve_order(parse_order(NEW_ORDER), objs, names)
    assert order == {"P001": 2}
    with pytest.raises(PlanningError) as e:
        resolve_order(parse_order({**NEW_ORDER, "items": [{"name": "두부", "count": 1}]}), objs, names)
    assert e.value.code == "UNKNOWN_PRODUCT"
    # 같은 이름이 들어간 상품이 둘이면 되묻기 (예: 마이쮸 포도 / 마이쮸 딸기 가 둘 다 DB 에 있을 때)
    amb = {"P031": "jelly_red grape", "P032": "jelly_red strawberry"}
    with pytest.raises(PlanningError) as e:
        resolve_order(parse_order({**NEW_ORDER, "items": [{"name": "마이쮸", "count": 1}]}), objs, amb)
    assert e.value.code == "ORDER_AMBIGUOUS"


def test_pepero_order_end_to_end_large_box():
    """'빼빼로 두 개 포장해 줘' + box large → 2-1호. 빼빼로 짧은 변 90 + 여유 20 = 110 = RG2 최대 (딱 맞음)."""
    objs = scene_for(["P001", "P001", "P002"])
    order, _ = resolve_order(parse_order(NEW_ORDER), objs, {k: v.product_name for k, v in PRODUCTS.items()})
    res = plan_in_boxes(order, objs, PRODUCTS, BOXES, PlannerConfig(), "simple", "B003")
    assert res.success and res.box.box_id == "B003" and len(res.items) == 2
    assert all(it.open_width_mm == pytest.approx(110) for it in res.items)
    assert res.free_spaces                                     # 남은 빈 공간 보고


def test_measured_instance_doc():
    """ProductInstance 문서: 실제 스키마 필드만 (측정 크기는 DB 에 필드가 없어 저장하지 않음)."""
    d = [m.to_doc() for m in measured_instances(scene_for(["P001"]))][0]
    assert set(d) == INSTANCE_FIELDS and d["perception_result_id"] == "PER-1"
    assert set(d["instance_pose"]) == {"position", "orientation", "frame_id"}
    assert set(d["instance_pose"]["orientation"]) == {"x", "y", "z", "w"}


# ---------------------------------------------------------------- Phase 1 크기 기준: [3] 빠른 탈락 · [5] 분기 한정 · [6] 상자
from packing_planner.bin_packing import floor_uncovered_ratio, plan_cost
from packing_planner.exact_packing import bounding, exact_pack, quick_reject, select_box_exact


def test_settings_no_gap_no_finger_clearance():
    """2026-11-27 계획: DB 상자 안쪽 실측값 그대로 (간격 · 높이 여유 0), 손가락 여유 제약 0 → 좁으면 도구로 밀기."""
    assert CFG.tolerance_mm == 0.0 and CFG.height_margin_mm == 0.0
    assert GRIP.finger_clearance_mm == 0.0 and GRIP.finger_need_mm == 10.0 and GRIP.open_margin_mm == 20.0


def test_quick_reject():
    assert quick_reject([Item("A", "a", (300, 80, 40))], Box("B001", (220, 190, 90)), CFG) == "A 크기 초과"
    assert quick_reject([Item("A", "a", (100, 80, 95))], Box("B001", (220, 190, 90)), CFG) == "A 크기 초과"
    assert quick_reject([Item("A", "a", (100, 80, 90))], Box("B001", (220, 190, 90)), CFG) == ""        # 높이 여유 0
    assert quick_reject([Item("A", "a", (100, 80, 85))], Box("B001", (220, 190, 90)), CFG6) == "A 크기 초과"  # 이전 90-6
    assert quick_reject([Item(f"I{k}", "a", (200, 170, 80)) for k in range(2)], Box("B001", (220, 190, 90)),
                        CFG) == "부피 합 초과"


def test_bnb_finds_smaller_box_than_ems():
    """빼빼로 1 + 오레오 3: EMS 는 2-1호가 필요했지만 분기 한정은 2호 배치를 찾는다 (현재 그리퍼 여유 20/10)."""
    items = snack_items(["P001", "P002", "P002", "P002"])
    ems, _ = select_box_ems(items, _boxes(), GRIP, CFG)
    ex, traces = select_box_exact(items, _boxes(), GRIP, CFG)
    # 간격 0 이 된 뒤로는 EMS 도 2호를 찾을 수 있다. 분기 한정은 EMS 보다 큰 상자를 고르지 않는다
    assert ex.box.box_id == "B002" and ex.box.volume <= ems.box.volume and ex.optimal
    for k, p in enumerate(ex.placements):
        assert check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, ex.box, ex.placements[:k], GRIP, CFG, p.item) \
            is not None


def test_bnb_never_worse_than_ems():
    items = snack_items(["P002", "P001", "P001", "P003", "P003"])
    box = Box("B002", (270, 180, 150))
    ems = ems_pack_best(items, box, GRIP, CFG)
    ex = exact_pack(items, box, GRIP, CFG, ems)
    # [5단계] 비용(바닥 보이는 비율 + 동작 시간)이 EMS 첫 답보다 나쁘지 않다
    assert ex.cost <= plan_cost(box, ems.placements, CFG) + 1e-9


def test_bnb_proves_infeasible():
    # 몽쉘 5개: 부피로는 2-1호(8.33L)에 7.6L 라 빠른 탈락이 안 되지만, 실제 배치는 어느 상자에도 불가
    shells = snack_items(["P004"] * 5)
    r, traces = select_box_exact(shells, _boxes(), GRIP_ALG, CFG)
    assert r is None and len(traces) == 3


def test_planner_default_is_exact():
    res = plan(["P002", "P001", "P003"])
    # 오레오 긴 변 220 + 벽 간격 6×2 > 1호 211 → 2호
    assert res.success and res.method == "exact" and res.box.box_id == "B002"


# ---------------------------------------------------------------- [1단계] CV 쿼터니언만 들어오는 경우
def test_quaternion_only_uses_db_size():
    """CV 가 치수 없이 쿼터니언만 줄 때: DB 크기(오레오 220×50×50)를 쿼터니언으로 돌려 높이를 찾는다."""
    import math as m
    up = (0.0, m.sin(-m.pi / 4), 0.0, m.cos(m.pi / 4))           # 상품 x축(길이 220)이 위를 향하도록 세움
    standing = [SceneObj("INST-1", "P002", 0.9, 0.25, -0.20, 0.0, 0.0, (0.0, 0.0, 0.0), up)]
    no_tip = replace(PlannerConfig(), tipping=replace(PlannerConfig().tipping, enabled=False))
    res = plan_in_boxes({"P002": 1}, standing, PRODUCTS, BOXES, no_tip)
    assert res.error_code == "NO_FEASIBLE_BOX"                   # 세운 높이 220 > 모든 상자 (2호도 150-6=144)
    assert all("크기 초과" in t for t in res.box_traces)
    # 밀어서 눕히기(기본 on): 높이 220 → 눕혀서 높이 50 → 2호 (2026-11-27)
    res = create_plan({"P002": 1}, standing, PRODUCTS, BOXES, PlannerConfig(), "simple", "B002")
    assert res.success and res.items[0].placement.tipped and res.items[0].placement.size_mm[2] == pytest.approx(50)
    lying = [SceneObj("INST-1", "P002", 0.9, 0.3, -0.4, 0.0, 0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))]
    res = plan_in_boxes({"P002": 1}, lying, PRODUCTS, BOXES, PlannerConfig())
    assert res.success and res.box.box_id == "B002"             # 눕히면 높이 50, 긴 변 220+12 > 1호 → 2호


# ---------------------------------------------------------------- 밀어서 눕히기 (기본 off)
from packing_planner.grasp import TIP_STEP_NAMES, TippingConfig, push_distance_mm
from packing_planner.planner import tip_eligible

# 높이 88: 세우면 1호 높이(90-6=84) 초과, 눕히면 파지 폭 88+20=108 ≤ 110 이라 집을 수 있음
TALL = {"tall": ProductInfo("tall", "세운 상자", 70, 150, 88, 200)}
TALL_OBJ = [SceneObj("INST-1", "tall", 0.9, 0.25, -0.45, 0, 0, (0.15, 0.07, 0.088), (0, 0, 0, 1))]
# 스테이션 기본값 (0.35, -0.62)은 가정값이라 실측 도달 724mm 밖 → 테스트에서는 도달 범위 안으로 둔다
TIP_ON = PlannerConfig(tipping=TippingConfig(enabled=True, station=(0.35, -0.45, 0.0)))


def test_tipping_only_when_needed_if_all_faces_off():
    """all_faces=False(이전 방식): 고른 상자에 보통 자세로 들어가면 밀지 않는다."""
    assert PlannerConfig().tipping.enabled is True
    cfg = PlannerConfig(tipping=TippingConfig(enabled=True, all_faces=False))
    res = create_plan({"tall": 1}, TALL_OBJ, TALL, BOXES, cfg, "simple", "B002")
    assert res.success and not any(it.placement.tipped for it in res.items)


def test_all_faces_option_uses_face_that_covers_more_floor():
    """all_faces=True(선택): 가로 · 세로 · 높이 면을 같은 기준으로. 70×150×88 은 150×88 면을 바닥에 두면 바닥을 더 덮는다."""
    assert PlannerConfig().tipping.all_faces is False                # 기본: 더 작은 상자에 들어갈 때만 세움
    cfg = PlannerConfig(tipping=TippingConfig(enabled=True, all_faces=True, station=(0.35, -0.45, 0.0)))
    res = create_plan({"tall": 1}, TALL_OBJ, TALL, BOXES, cfg, "simple", "B002")
    assert res.success
    p = res.items[0].placement
    assert p.tipped and p.size_mm[0] * p.size_mm[1] == pytest.approx(150 * 88)


# 세우면 더 작은 상자에 들어가는 예 (2026-11-28 규칙): 250 × 80 × 40 물건,
#   좁은 상자 S 260 × 60 × 100 (눕히면 폭 80 이 안 들어가고, 옆으로 세우면 높이 80 · 폭 40 + 손가락 틈으로 들어감) / 큰 상자 L 300 × 120 × 50
SLIM = {"slim": ProductInfo("slim", "납작한 상자", 80, 250, 40, 200)}
SLIM_OBJ = [SceneObj("INST-1", "slim", 0.9, 0.25, -0.45, 0.054, 0, (0.25, 0.08, 0.04), (0, 0, 0, 1))]
SLIM_BOXES = [BoxSpec("S", "좁은 상자", 60, 260, 100), BoxSpec("L", "큰 상자", 120, 300, 50)]


def test_tipping_on_gives_smaller_box_with_push_steps():
    flat = plan_in_boxes({"slim": 1}, SLIM_OBJ, SLIM, SLIM_BOXES,
                         PlannerConfig(tipping=TippingConfig(enabled=False)))
    assert flat.success and flat.box.box_id == "L"                    # 눕히면 큰 상자
    res = plan_in_boxes({"slim": 1}, SLIM_OBJ, SLIM, SLIM_BOXES, TIP_ON)
    assert res.success and res.box.box_id == "S"                      # 세우면 더 작은 상자 → 세움 채택
    it = res.items[0]
    assert it.placement.tipped and it.placement.size_mm[2] == 80
    assert all(n in it.poses for n in TIP_STEP_NAMES)
    assert all(p.position[1] <= 0 for p in it.poses.values())          # 선반 좌표계 Y−
    ps, pe = it.poses["push_start"].position, it.poses["push_end"].position
    assert pe[0] > ps[0] and abs(pe[2] - ps[2]) < 1e-9                  # 수평으로 미는 방향 (+x)
    assert any("눕히기" in w for w in res.warnings)


def test_tipping_not_used_when_box_is_same():
    res = plan_in_boxes({"P002": 1}, scene_for(["P002"]), PRODUCTS, BOXES, TIP_ON)
    assert res.success and not any(it.placement.tipped for it in res.items)


def test_tipping_excludes_fragile_valuable_round():
    assert not tip_eligible(Item("a", "cup", (85, 85, 100), fragility=0.8), CFG)
    assert not tip_eligible(Item("b", "P003", (120, 30, 10), is_valuable=True), CFG)
    assert not tip_eligible(Item("c", "P002", (220, 50, 50), shape="sphere"), CFG)
    assert tip_eligible(Item("d", "box", (150, 70, 100)), CFG)


def test_push_distance_formula():
    # 폭 70, 높이 100, 미는 높이 80 → 80·70/√(70²+100²) + 15
    assert push_distance_mm(70, 100, 80, 15) == pytest.approx(80 * 70 / math.hypot(70, 100) + 15)


# ---------------------------------------------------------------- UI 상자 선택 (/ui/box_select)
from packing_planner.order_json import parse_ui_box_select


@pytest.mark.parametrize("payload,box", [
    ("small", "B001"), ("medium", "B002"), ("large", "B003"),   # ws/src/ui web_ui.py 가 보내는 값 → DB box_id
    ("소", "B001"), ("중", "B002"), ("대", "B003"),
    ("1호", "B001"), ("2호", "B002"), ("2-1호", "B003"),
    ("2", "B002"), ("2-1", "B003"), ('{"box": "중"}', "B002"), ('{"box_id": "2-1"}', "B003"), ("B002", "B002"),
    ("", ""), ("auto", ""),
])
def test_ui_box_select(payload, box):
    got, warn = parse_ui_box_select(payload)
    assert got == box and warn == ""


def test_ui_box_select_unknown_falls_back_to_auto():
    got, warn = parse_ui_box_select("특대")
    assert got == "" and "자동" in warn


# ---------------------------------------------------------------- 그리퍼 여유 (17:28 팀 결정)
def test_gripper_margins_default():
    assert GRIP.open_margin_mm == 20.0 and GRIP.finger_clearance_mm == 0.0 and GRIP.finger_need_mm == 10.0
    assert GRIP.max_open_mm - GRIP.open_margin_mm == 90.0          # 집을 수 있는 최대 폭


def test_gripper_finger_gap_10mm_each_side_option():
    """손가락 여유 제약을 다시 켜면(finger_clearance_mm=10) 파지 방향 양옆 10mm 를 남긴다 (이전 설정 장치 시험)."""
    items = snack_items(["P002", "P001", "P001", "P003", "P003"])
    GRIP, CFG = GRIP10, CFG6
    ex, _ = select_box_exact(items, _boxes(), GRIP, CFG)
    assert ex.box.box_id == "B002"
    for k, p in enumerate(ex.placements):
        free = check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, ex.box, ex.placements[:k], GRIP, CFG, p.item)
        assert free is not None and free >= 10.0 - 1e-6           # 파지 방향 양옆 10mm 이상 비어 있음


# ---------------------------------------------------------------- 음성 파트 형식 (cobot2 PR #7 voice_order_node)
# test/data/voice_phase1_orders.jsonl = 음성 파트 test_data/phase1_orders.jsonl 사본 (37문장)
from packing_planner.order_json import parse_voice_command

VOICE_ROWS = [json.loads(l) for l in open(os.path.join(os.path.dirname(__file__), "data", "voice_phase1_orders.jsonl"),
                                          encoding="utf-8") if l.strip()]
# 음성 파트 테스트 문장은 아직 기본 물건 목록(계란·우유) 기준이라, 계획 쪽 테스트에서는 과자 이름으로 바꿔 넣는다
# [요청] 음성 파트 DEFAULT_ITEM_NAMES 를 ["빼빼로", "오레오", "몽쉘", "마이쮸"] 로 바꾸기
VOICE_NAME = {"계란": "빼빼로", "우유": "오레오"}
VOICE_PID = {"pepero_almond": "P001", "OREO_original": "P002"}   # 계획 안 이름 = DB product_name


def db_name(n):
    from packing_planner.order_json import NAME_ALIAS_DEFAULT
    return NAME_ALIAS_DEFAULT.get(n, n)


def voice_publish(expected, box="large"):
    """voice_order_node.converse() 가 /order 로 보내는 JSON 을 그대로 흉내 낸다."""
    order = {"order_id": "2026-11-26_175100_a1b2c3", "raw_text": "-", "question": "", **expected}
    order["items"] = [{**i, "name": VOICE_NAME.get(i["name"], i["name"])} for i in expected.get("items", [])]
    order["box"] = box
    return json.dumps(order, ensure_ascii=False)


@pytest.mark.parametrize("row", VOICE_ROWS, ids=[r["id"] for r in VOICE_ROWS])
def test_voice_phase1_sentences(row):
    exp = row["expected"]
    payload = voice_publish(exp)
    if exp["order_status"] != "ok":
        # 음성 노드는 ok 만 /order 로 보내지만, 잘못 와도 계획하지 않는다
        with pytest.raises(PlanningError) as e:
            parse_order(payload)
        assert e.value.code == "ORDER_NOT_READY"
        return
    parsed = parse_order(payload)
    assert parsed.order_id == "2026-11-26_175100_a1b2c3" and parsed.box_hint == "large"
    assert parsed.mode == exp["mode"]
    assert parsed.names == {db_name(VOICE_NAME[i["name"]]): i["count"] for i in exp["items"]}
    shelf = [VOICE_PID[n] for n, c in parsed.names.items() for _ in range(c)] if parsed.names \
        else ["P001", "P002", "P003"]
    objs = scene_for(shelf)
    order, _ = resolve_order(parsed, objs, {k: v.product_name for k, v in PRODUCTS.items()})
    want = {VOICE_PID[n]: c for n, c in parsed.names.items()}
    assert order == (want or {"P001": 1, "P002": 1, "P003": 1})


@pytest.mark.parametrize("said,name", [("몽셀", "pie"), ("몽쉘통통", "pie"), ("빼빼로 아몬드", "pepero_almond"),
                                       ("마이쮸 포도", "jelly_red"), ("마이츄", "jelly_red"), ("오레오", "OREO_original"),
                                       ("빼빼로", "pepero_almond"), ("몽쉘", "pie"), ("파이", "pie")])
def test_voice_snack_alias(said, name):
    p = parse_order({"order_status": "ok", "items": [{"name": said, "count": 2}], "mode": "simple"})
    assert p.names == {name: 2}


def test_voice_box_null_means_no_hint():
    p = parse_order({"order_id": "x", "order_status": "ok", "items": [], "mode": "simple", "box": None})
    assert p.box_hint == ""


@pytest.mark.parametrize("payload,cmd", [("stop", "stop"), ("cancel", "cancel"), (" STOP ", "stop"),
                                         ('{"cmd": "cancel"}', "cancel"), ("pause", ""), ("", "")])
def test_voice_command(payload, cmd):
    assert parse_voice_command(payload) == cmd


def test_voice_snack_plan_end_to_end():
    """'오레오 하나랑 빼빼로 세 개 넣어 줘' → 계획 성공. 오레오 긴 변 220 이라 2호 이상."""
    parsed = parse_order(voice_publish(VOICE_ROWS[12]["expected"], box=None))
    assert parsed.names == {"OREO_original": 1, "pepero_almond": 3}
    objs = scene_for(["P002", "P001", "P001", "P001"])
    order, _ = resolve_order(parsed, objs, {k: v.product_name for k, v in PRODUCTS.items()})
    res = plan_in_boxes(order, objs, PRODUCTS, BOXES, PlannerConfig(), parsed.mode)
    assert res.success and res.box.box_id != "B001" and len(res.items) == 4


# ---------------------------------------------------------------- 부분 재계획 (제어 실패 → 남은 물건만)
from dataclasses import replace as _rp

from packing_planner.planner import replan_remaining
from packing_planner.validator import validate_plan

RP_IDS = ["P002", "P001", "P003", "P003", "P001"]
RP_ORDER = {"P002": 1, "P001": 2, "P003": 2}
# 자리가 빠듯한 재계획 시나리오: 이전 설정(간격 6 · 손가락 10)으로 2호를 거의 채운다
RP_CFG = PlannerConfig(packing=CFG6, gripper=GRIP10, tipping=TippingConfig(enabled=False))


def _first_plan():
    objs = scene_for(RP_IDS)
    res = plan_in_boxes(RP_ORDER, objs, PRODUCTS, BOXES, RP_CFG)
    assert res.success and len(res.items) == 5
    return objs, res


def test_replan_grasp_failed_keeps_box_and_placed_items():
    objs, res = _first_plan()
    done = [i.instance_id for i in res.items[:2]]
    fail = res.items[2].instance_id
    shelf = [_rp(o, x_m=o.x_m + 0.03) if o.instance_id == fail else o for o in objs if o.instance_id not in done]
    r = replan_remaining(res, 2, fail, "GRASP_FAILED", shelf, PRODUCTS, RP_CFG)
    assert r.success and r.is_replan and r.box.box_id == res.box.box_id
    assert [i.instance_id for i in r.fixed_items] == done                      # 고정 물건은 그대로
    assert len(r.items) == 3 and fail in [i.instance_id for i in r.items]      # 실패한 물건은 남은 물건에
    assert [i.sequence for i in r.items] == [3, 4, 5]                          # 번호는 이어서
    fixed = [i.placement for i in r.fixed_items]
    assert validate_plan(r.items, r.box, RP_CFG.gripper, RP_CFG.packing, RP_CFG.motion, fixed) == []


def test_replan_place_offset_uses_actual_pose_as_obstacle():
    objs, res = _first_plan()
    done = [i.instance_id for i in res.items[:2]]
    fail = res.items[2]
    actual = {fail.instance_id: fail.placement.pos_mm}
    shelf = [o for o in objs if o.instance_id not in done + [fail.instance_id]]
    r = replan_remaining(res, 2, fail.instance_id, "PLACE_OFFSET", shelf, PRODUCTS, RP_CFG, placed_actual=actual)
    assert r.success and [i.instance_id for i in r.fixed_items] == done + [fail.instance_id]
    assert len(r.items) == 2


def test_replan_place_offset_without_pose_is_refused():
    objs, res = _first_plan()
    r = replan_remaining(res, 2, res.items[2].instance_id, "PLACE_OFFSET", objs, PRODUCTS, RP_CFG)
    assert not r.success and r.error_code == "REPLAN_NEEDS_POSE"


def test_replan_no_space_when_placed_item_drifted():
    objs, res = _first_plan()
    first = res.items[0]
    actual = {first.instance_id: (60.0, 60.0, 0.0)}                              # 상자 가운데로 크게 밀림
    shelf = [o for o in objs if o.instance_id != first.instance_id]
    no_tip = replace(RP_CFG, tipping=replace(RP_CFG.tipping, enabled=False))
    r = replan_remaining(res, 1, res.items[1].instance_id, "GRASP_FAILED", shelf, PRODUCTS, no_tip,
                         placed_actual=actual)
    assert not r.success and r.error_code == "REPLAN_NO_SPACE" and r.box.box_id == res.box.box_id
    # 방향 바꾸기(기본 on)면 남은 물건을 세우거나 눕혀서 같은 상자에 넣는다 (2026-11-27)
    tip_on = replace(RP_CFG, tipping=TippingConfig(enabled=True, station=(0.35, -0.45, 0.0)))
    r = replan_remaining(res, 1, res.items[1].instance_id, "GRASP_FAILED", shelf, PRODUCTS, tip_on,
                         placed_actual=actual)
    assert r.success and r.box.box_id == res.box.box_id and any(it.placement.tipped for it in r.items)


def test_replan_bad_completed_count():
    _, res = _first_plan()
    r = replan_remaining(res, 9, "", "GRASP_FAILED", [], PRODUCTS, RP_CFG)
    assert r.error_code == "REPLAN_BAD_INPUT"


def test_replan_loop_until_done_like_node():
    """노드 흐름 흉내: 3번째에서 실패 → 재계획 → 그 계획의 2번째에서 또 실패 → 재계획 → 끝까지."""
    objs, res = _first_plan()
    in_box: list[str] = []
    plan = res
    for cc in (2, 1):                                                           # 매 goal 에서 앞 cc 개 성공
        in_box += [i.instance_id for i in plan.items[:cc]]
        fail = plan.items[cc].instance_id
        shelf = [o for o in objs if o.instance_id not in in_box]
        plan = replan_remaining(plan, cc, fail, "GRASP_FAILED", shelf, PRODUCTS, RP_CFG)
        assert plan.success, plan.message
        assert [i.instance_id for i in plan.fixed_items] == in_box               # 재계획의 재계획도 누적
    every = [i.placement for i in plan.fixed_items] + [i.placement for i in plan.items]
    assert len(every) == 5 and len({p.item.instance_id for p in every}) == 5
    fixed = [i.placement for i in plan.fixed_items]
    assert validate_plan(plan.items, plan.box, RP_CFG.gripper, RP_CFG.packing, RP_CFG.motion, fixed) == []


def test_exact_pack_with_fixed_never_moves_fixed():
    from packing_planner.exact_packing import exact_pack
    objs, res = _first_plan()
    fixed = [i.placement for i in res.items[:3]]
    rest = [i.placement.item for i in res.items[3:]]
    r = exact_pack(rest, res.box, RP_CFG.gripper, RP_CFG.packing, None, 2.0, fixed)
    assert r is not None and r.placements[:3] == fixed


# ---------------------------------------------------------------- 인지 YOLO 연결 (train_peppero_v1)
from packing_planner.perception_map import filter_false_positives, map_class, map_objects


def test_yolo_class_to_product():
    assert map_class("peppero_almond") == "P001"            # 학습된 클래스 (best.pt names)
    assert map_class("P001") == "P001"                # 이미 product_id 면 그대로
    objs = map_objects([SceneObj("I1", "peppero_almond", 0.9, 0.2, -0.4, 0, 0, (0.16, 0.09, 0.02), (0, 0, 0, 1))])
    assert objs[0].product_id == "P001"


def test_yolo_false_positive_filtered_by_size():
    """학습 결과 혼동 행렬: 배경 → 빼빼로 오검출 24건 (사람 팔 0.9). 크기가 DB 와 크게 다르면 뺀다."""
    real = SceneObj("I1", "peppero_almond", 0.92, 0.20, -0.45, 0, 0, (0.162, 0.088, 0.021), (0, 0, 0, 1))
    arm = SceneObj("I2", "peppero_almond", 0.90, 0.32, -0.45, 0, 0, (0.40, 0.09, 0.08), (0, 0, 0, 1))
    kept, warn = filter_false_positives(map_objects([real, arm]), PRODUCTS, 40.0)
    assert [o.instance_id for o in kept] == ["I1"] and "오검출" in warn[0]
    # 계획 전체: 빼빼로 1개 주문 → 팔은 빠지고 진짜 빼빼로만 계획
    res = plan_in_boxes({"P001": 1}, [real, arm], PRODUCTS, BOXES, PlannerConfig())
    assert res.success and [it.instance_id for it in res.items] == ["I1"]
    assert any("오검출" in w for w in res.warnings)
    # 빼빼로 2개 주문인데 진짜는 1개 → 팔을 세지 않으므로 ORDER_MISMATCH
    assert plan_in_boxes({"P001": 2}, [real, arm], PRODUCTS, BOXES, PlannerConfig()).error_code == "ORDER_MISMATCH"


# ---------------------------------------------------------------- 제어가 그 자리에 못 놓음 (IK_FAILED · OUT_OF_REACH)
def _overlap_xy(a, b) -> bool:
    return all(a.pos_mm[k] < b.pos_mm[k] + b.size_mm[k] and b.pos_mm[k] < a.pos_mm[k] + a.size_mm[k] for k in (0, 1))


# 자리 막기 논리만 본다: 상자 위치(0.45, -0.30)가 가정값이라 도달 검사(724mm)는 끈다
from packing_planner.grasp import MotionConfig as _MC
BLOCK_CFG = PlannerConfig(motion=_MC(reach_max_mm=10_000.0))


def _roomy_plan():
    """빈 자리가 남는 주문: 마이쮸 3개를 2호에."""
    ids = ["P003"] * 3
    objs = scene_for(ids)
    res = plan_in_boxes({"P003": 3}, objs, PRODUCTS, BOXES, BLOCK_CFG, "simple", "B002")
    assert res.success and res.box.box_id == "B002"
    return objs, res


@pytest.mark.parametrize("reason", ["IK_FAILED", "OUT_OF_REACH"])
def test_replan_blocks_spot_control_cannot_reach(reason):
    objs, res = _roomy_plan()
    done = [res.items[0].instance_id]
    fail = res.items[1]
    shelf = [o for o in objs if o.instance_id not in done]
    r = replan_remaining(res, 1, fail.instance_id, reason, shelf, PRODUCTS, BLOCK_CFG)
    assert r.success, r.message
    assert len(r.blocked) == 1 and len(r.items) == 2 and [i.instance_id for i in r.fixed_items] == done
    spot = r.blocked[0]
    assert spot.size_mm[2] == pytest.approx(r.box.inner_mm[2] - spot.pos_mm[2])   # 바닥 ~ 상자 윗면 기둥
    assert not any(_overlap_xy(it.placement, spot) for it in r.items)


def test_replan_block_spot_when_nothing_placed_yet():
    """첫 물건에서 IK_FAILED → 상자가 비어 있어도 같은 자리로 다시 보내지 않는다."""
    objs, res = _roomy_plan()
    first = res.items[0]
    r = replan_remaining(res, 0, first.instance_id, "IK_FAILED", objs, PRODUCTS, BLOCK_CFG)
    assert r.success and r.fixed_items == [] and len(r.items) == 3
    assert not any(_overlap_xy(it.placement, first.placement) for it in r.items)


def test_replan_blocked_spots_accumulate():
    objs, res = _roomy_plan()
    r1 = replan_remaining(res, 0, res.items[0].instance_id, "IK_FAILED", objs, PRODUCTS, BLOCK_CFG)
    r2 = replan_remaining(r1, 0, r1.items[0].instance_id, "OUT_OF_REACH", objs, PRODUCTS, BLOCK_CFG)
    assert r2.success and len(r2.blocked) == 2
    assert not any(_overlap_xy(it.placement, b) for it in r2.items for b in r2.blocked)


def test_replan_no_space_message_mentions_blocked_spot():
    objs, res = _first_plan()                                                    # 2호에 5개, 빈 자리 거의 없음
    r = replan_remaining(res, 0, res.items[0].instance_id, "IK_FAILED", objs, PRODUCTS, RP_CFG)
    assert r.error_code == "REPLAN_NO_SPACE" and "못 놓는 자리 1곳" in r.message



# ---------------------------------------------------------------- 고른 상자에만 계획 (결정사항 2026-11-27 공통)
from packing_planner.order_json import order_document


def _scene_plan(ids, box):
    order = {}
    for i in ids:
        order[i] = order.get(i, 0) + 1
    return create_plan(order, scene_for(ids), PRODUCTS, BOXES, PlannerConfig(), "simple", box)


def test_create_plan_uses_only_chosen_box():
    res = _scene_plan(["P003", "P003"], "B002")
    assert res.success and res.box.box_id == "B002"            # 1호에 들어가도 고른 2호에 계획


def test_create_plan_box_too_small_does_not_switch():
    res = _scene_plan(["P002"], "B001")                       # 오레오 220 + 간격 12 > 1호 211
    assert not res.success and res.error_code == "BOX_TOO_SMALL" and res.box is None
    assert res.message == "물건이 소(1호) 상자에 다 들어가지 않습니다. 더 큰 상자로 바꾸세요."


def test_create_plan_box_not_selected_and_unknown():
    assert _scene_plan(["P003"], "").error_code == "BOX_NOT_SELECTED"
    assert _scene_plan(["P003"], "box_3").error_code == "UNKNOWN_BOX"


def test_order_box_id_priority_and_document():
    """음성 노드가 box_id(말로 지정 > UI) 를 넣으면 그것을 쓴다. Order 문서에도 상자 정보가 남는다."""
    o = parse_order({"order_id": "T", "order_status": "ok", "items": [{"name": "빼빼로", "count": 1}],
                     "box": "small", "box_id": "1", "box_source": "voice"})
    assert o.box_hint == "1" and o.box_source == "voice"
    doc = order_document(o).to_doc()
    assert (doc["box"], doc["box_id"], doc["box_source"]) == ("small", "1", "voice")
    old = parse_order({"order_id": "T", "order_status": "ok", "items": [], "box": "medium"})
    assert old.box_hint == "medium" and "box_id" not in order_document(old).to_doc()


def test_table_lying_flag_from_quaternion():
    """2026-12-03: 인지 쿼터니언의 위 축이 로컬 z 가 아니면 작업대에 누운 물건."""
    import math
    from types import SimpleNamespace
    from packing_planner.planner import _table_lying
    s = math.sqrt(0.5)
    assert _table_lying(SimpleNamespace(quat=(0.0, s, 0.0, s)))          # y 축으로 90° → 로컬 z 가 수평
    assert not _table_lying(SimpleNamespace(quat=(0.0, 0.0, 0.0, 1.0)))
    assert not _table_lying(SimpleNamespace(quat=None))
