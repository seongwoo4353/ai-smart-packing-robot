"""ROS 없이 확인: 가짜 데이터 · 물성 딕셔너리 · 가짜 DB 저장 · 음성 형식 주문 → 계획(상자 자동 선택).

  cd ws/src/integration_mock && python3 -m pytest test/ -q
"""
import math

from integration_mock.fake_order import build_order
import json

from integration_mock.seed import find_boxes, inventory, load_seed, ontology_dict, table_objects
from integration_mock.store import JsonStore
from voice_processing.order_record import to_db_record

SEED = load_seed()


# ---------------------------------------------------------------- 가짜 데이터
def test_boxes_are_post_office_ids_with_measured_inner():
    assert [(b["box_id"], b["size"], b["length"], b["width"], b["height"]) for b in SEED["boxes"]] == [
        ("B001", "small", 211, 180, 90), ("B002", "medium", 260, 170, 150), ("B003", "large", 340, 245, 100)]
    assert [b["post_no"] for b in SEED["boxes"]] == ["1", "2", "2-1"]           # 1 : B001, 2 : B002, 3 : B003
    assert [b["box_id"] for b in find_boxes(SEED, "large")] == ["B003"] and len(find_boxes(SEED, "")) == 3
    assert [b["box_id"] for b in find_boxes(SEED, "2-1")] == ["B003"]          # 호수로 찾아도 됨


def test_boxes_match_planner_fallback_config():
    """mock DB 와 계획 노드 설정(planner.yaml, DB 실패 시 쓰는 값)이 같은 상자를 쓰는지."""
    import os
    import yaml
    cfg = os.path.join(os.path.dirname(__file__), "..", "..", "packing_planner", "config", "planner.yaml")
    boxes = yaml.safe_load(open(cfg, encoding="utf-8"))["planner"]["ros__parameters"]["boxes"]
    ids, dims = boxes["ids"], boxes["inner_mm"]
    assert ids == [b["box_id"] for b in SEED["boxes"]]
    assert dims == [float(v) for b in SEED["boxes"] for v in (b["length"], b["width"], b["height"])]


def test_products_are_four_snacks():
    assert [p["product_name"] for p in SEED["products"]] == ["빼빼로", "오레오", "몽쉘", "마이쮸"]


# ---------------------------------------------------------------- 물성 딕셔너리 (결정 2026-11-27)
def test_ontology_dict_keys_size_order_and_temperature():
    d, missing = ontology_dict(SEED)
    assert list(d) == ["pepero_almond", "OREO_original", "pie", "jelly_red"] and missing == []
    for v in d.values():
        length, width, height = v["size"]                   # [가로(가장 긴 변), 세로, 깊이(가장 짧은 변)]
        assert length >= width >= height
        assert v["temperature"] in ("cool", "warm", "hot")
    d2, missing2 = ontology_dict(SEED, ["pepero_almond", "unknown"])
    assert list(d2) == ["pepero_almond"] and missing2 == ["unknown"]


def test_planner_reads_dict_into_product_ids():
    from packing_planner.ontology import products_from_dict
    products = products_from_dict(json.dumps(ontology_dict(SEED)[0], ensure_ascii=False))
    assert set(products) == {"P001", "P002", "P003", "P004"}   # 키(인식 이름) → DB product_id (2026-11-29 통합)
    p = products["P001"]
    assert (p.product_name, p.length_mm, p.width_mm, p.height_mm, p.temperature) == ("빼빼로", 160, 90, 20, "room")
    assert products_from_dict(json.dumps({"x": {"size": [1, 1, 1], "temperature": "cool"}}))["x"].temperature == "cold"


def test_table_class_names_are_dict_keys():
    keys = set(ontology_dict(SEED)[0])
    assert {o["class_name"] for o in table_objects(SEED)} <= keys


def test_table_objects_in_negative_y_and_measured_x_range():
    objs = table_objects(SEED)
    assert inventory(SEED) == {"빼빼로": 2, "오레오": 1, "마이쮸": 2}
    for o in objs:
        x, y, _ = o["position"]
        assert 0.274 <= x <= 0.724 and -0.227 <= y <= 0.0      # 제어 실측 작업 범위, 선반 Y−
        assert math.isclose(sum(q * q for q in o["quat"]), 1.0)


# ---------------------------------------------------------------- 가짜 DB 저장
def test_order_upsert_keeps_voice_fields_when_planner_sends_none(tmp_path):
    db = JsonStore(str(tmp_path))
    voice = to_db_record(build_order(["빼빼로:2"], text="빼빼로 두 개"))
    assert "box_id" not in voice                                     # 상자는 계획이 고름 (PackingResult.box_id)
    assert db.upsert("Order", "order_id", voice) == "inserted"
    planner_doc = {"order_id": voice["order_id"], "items": [{"name": "빼빼로", "count": 2, "product_id": "P001"}],
                   "raw_text": None}
    assert db.upsert("Order", "order_id", planner_doc) == "updated"
    [saved] = db.all("Order")
    assert saved["raw_text"] == "빼빼로 두 개" and saved["items"][0]["product_id"] == "P001"


def test_save_run_before_voice_record_still_creates_order(tmp_path):
    db = JsonStore(str(tmp_path))
    assert db.upsert("Order", "order_id", {"order_id": "X", "items": []}) == "inserted"


# ---------------------------------------------------------------- 주문 → 계획 (노드 안 _plan_once 와 같은 순서)
def _plan(order):
    """노드 box.auto_select(기본 true)와 같은 길: 상자 전부를 plan_in_boxes 에 넘김 → 다 들어가는 가장 작은 상자."""
    from packing_planner.grasp import SceneObj
    from packing_planner.ontology import products_from_dict
    from packing_planner.order_json import parse_order, resolve_order
    from packing_planner.db_schema import BoxSpec
    from packing_planner.perception_map import map_class
    from packing_planner.planner import PlannerConfig, plan_in_boxes
    products = products_from_dict(json.dumps(ontology_dict(SEED)[0], ensure_ascii=False))
    boxes = [BoxSpec(b["box_id"], b["box_name"], b["width"], b["length"], b["height"]) for b in SEED["boxes"]]
    objs = [SceneObj(o["instance_id"], map_class(o["class_name"]), o["confidence"], *o["position"],
                     2 * math.atan2(o["quat"][2], o["quat"][3]), o["dims_m"], o["quat"]) for o in table_objects(SEED)]
    parsed = parse_order(order)
    want, _ = resolve_order(parsed, objs, {k: v.product_name for k, v in products.items()})
    return plan_in_boxes(want, objs, products, boxes, PlannerConfig(), parsed.mode, "")


def test_flow_small_items_get_box_1():
    res = _plan(build_order(["마이쮸:2"], text="마이쮸 두 개 넣어 줘"))
    assert res.success and res.box.box_id == "B001"


def test_flow_long_item_gets_smallest_box_that_fits():
    """오레오(220mm)는 1호(211mm)에 안 들어가므로 2호 — 사용자가 1호를 말해도 자동 선택이 이긴다."""
    res = _plan(build_order(["오레오:1"], text="상자 1호에 오레오 하나"))
    assert res.success and res.box.box_id == "B002"
    assert not any("요청 상자" in w for w in res.warnings)


def test_flow_all_items():
    res = _plan(build_order([], text="적재 진행해 줘"))
    assert res.success and len(res.items) == 5
    assert res.box.box_id in ("B002", "B003")


def test_create_plan_without_box_is_blocked_so_node_uses_auto_path():
    """계획 develop 의 create_plan 은 상자를 안 고르면 BOX_NOT_SELECTED (오전 규칙).
    UI · 음성 상자 지정을 지웠으므로 노드는 box.auto_select 일 때 plan_in_boxes 를 써야 한다."""
    from packing_planner.planner import PlannerConfig, create_plan
    assert create_plan({}, [], {}, [], PlannerConfig(), "simple", "").error_code == "BOX_NOT_SELECTED"
