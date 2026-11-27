"""ROS 없이 확인: 가짜 데이터 · 가짜 DB 저장 · 음성 형식 주문 → 계획 → /alert 문구.

  cd ws/src/integration_mock && python3 -m pytest test/ -q
"""
import math

import pytest

from integration_mock.fake_order import build_order
from integration_mock.seed import find_boxes, inventory, load_seed, table_objects
from integration_mock.store import JsonStore
from voice_processing.order_record import to_db_record

SEED = load_seed()


# ---------------------------------------------------------------- 가짜 데이터
def test_boxes_are_post_office_ids_with_measured_inner():
    assert [(b["box_id"], b["size"], b["length"], b["width"], b["height"]) for b in SEED["boxes"]] == [
        ("1", "small", 211, 180, 90), ("2", "medium", 260, 170, 150), ("2-1", "large", 340, 245, 100)]
    assert [b["box_id"] for b in find_boxes(SEED, "large")] == ["2-1"]
    assert [b["box_id"] for b in find_boxes(SEED, "2-1")] == ["2-1"]
    assert len(find_boxes(SEED, "")) == 3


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


def test_table_objects_in_negative_y_and_measured_x_range():
    objs = table_objects(SEED)
    assert inventory(SEED) == {"빼빼로": 2, "오레오": 1, "마이쮸": 2}
    for o in objs:
        x, y, _ = o["position"]
        assert 0.274 <= x <= 0.724 and -0.227 <= y <= 0.0      # 제어 실측 작업 범위, 선반 Y−
        assert math.isclose(sum(q * q for q in o["quat"]), 1.0)


# ---------------------------------------------------------------- 가짜 DB 저장
def test_order_upsert_keeps_voice_box_when_planner_sends_none(tmp_path):
    db = JsonStore(str(tmp_path))
    voice = to_db_record(build_order(["빼빼로:2"], text="상자 1호에 빼빼로 두 개"))
    assert db.upsert("Order", "order_id", voice) == "inserted"
    planner_doc = {"order_id": voice["order_id"], "items": [{"name": "빼빼로", "count": 2, "product_id": "pepero_box"}],
                   "box": None, "box_id": None, "box_source": None}
    assert db.upsert("Order", "order_id", planner_doc) == "updated"
    [saved] = db.all("Order")
    assert saved["box_id"] == "1" and saved["box"] == "small" and saved["box_source"] == "voice"
    assert saved["items"][0]["product_id"] == "pepero_box"


def test_save_run_before_voice_record_still_creates_order(tmp_path):
    db = JsonStore(str(tmp_path))
    assert db.upsert("Order", "order_id", {"order_id": "X", "items": []}) == "inserted"


# ---------------------------------------------------------------- 음성 형식 주문
@pytest.mark.parametrize("text,ui,box_id,source", [
    ("상자 1호에 적재 해줘", "", "1", "voice"),
    ("상자 1호에 적재 해줘", "large", "1", "voice"),         # 말한 상자 > UI 선택
    ("빼빼로 두 개 넣어 줘", "medium", "2", "ui"),
    ("이다시일호에 담아 줘", "", "2-1", "voice"),
    ("빼빼로 두 개 넣어 줘", "", None, None),
])
def test_fake_order_box_priority(text, ui, box_id, source):
    o = build_order([], text=text, box=ui)
    assert (o["box_id"], o["box_source"]) == (box_id, source)
    rec = to_db_record(o)
    assert {"box", "box_id", "box_source"} <= set(rec)


# ---------------------------------------------------------------- 주문 → 계획 (노드 안 _plan_once 와 같은 순서)
def _plan(order):
    from packing_planner.grasp import SceneObj
    from packing_planner.ontology import ProductInfo
    from packing_planner.order_json import BOX_ALIAS_DEFAULT, parse_order, resolve_order
    from packing_planner.db_schema import BoxSpec
    from packing_planner.planner import PlannerConfig, create_plan
    products = {p["product_id"]: ProductInfo(p["product_id"], p["product_name"], p["width"], p["length"], p["height"],
                                             p["weight_g"], p["is_valuable"], p["fragility"], p["temperature"],
                                             p["shape"], p["grip_width_mm"]) for p in SEED["products"]}
    boxes = [BoxSpec(b["box_id"], b["box_name"], b["width"], b["length"], b["height"]) for b in SEED["boxes"]]
    objs = [SceneObj(o["instance_id"], o["product_id"], o["confidence"], *o["position"],
                     2 * math.atan2(o["quat"][2], o["quat"][3]), o["dims_m"], o["quat"]) for o in table_objects(SEED)]
    parsed = parse_order(order)
    want, _ = resolve_order(parsed, objs, {k: v.product_name for k, v in products.items()})
    box = BOX_ALIAS_DEFAULT.get(parsed.box_hint, parsed.box_hint)
    return create_plan(want, objs, products, boxes, PlannerConfig(), parsed.mode, box)


def test_flow_voice_box_1_fits_small_items():
    res = _plan(build_order(["마이쮸:2"], text="상자 1호에 마이쮸 두 개 넣어 줘"))
    assert res.success and res.box.box_id == "1"


def test_flow_box_too_small_gives_alert_text_and_no_auto_change():
    res = _plan(build_order(["오레오:1"], text="상자 1호에 오레오 하나"))
    assert not res.success and res.error_code == "BOX_TOO_SMALL" and res.box is None
    assert res.message.startswith("물건이 소(1호) 상자에 다 들어가지 않습니다. 더 큰 상자로 바꾸세요.")


def test_flow_box_not_selected():
    res = _plan(build_order(["빼빼로:1"], text="빼빼로 하나 넣어 줘"))
    assert res.error_code == "BOX_NOT_SELECTED"


def test_flow_all_items_into_big_box():
    res = _plan(build_order([], text="대 상자에 적재 진행해 줘"))
    assert res.success and res.box.box_id == "2-1" and len(res.items) == 5
