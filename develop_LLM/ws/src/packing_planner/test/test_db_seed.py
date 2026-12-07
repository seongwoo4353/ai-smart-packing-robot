"""실행용 시드(config/) = MongoDB (2026-11-29 DB 기준). 알고리즘 시험의 고정 데이터와 따로 본다."""
import json
import os

import pytest

from packing_planner.box_frame import box_poses_from_specs
from packing_planner.mongo_source import find_mongo_uri, load_catalog
from packing_planner.ontology import load_box_seed
from packing_planner.perception_map import CLASS_TO_PRODUCT_DEFAULT, resolve_class

CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config")
MONGO, ONTO = os.path.join(CFG, "mongo_seed.json"), os.path.join(CFG, "ontology_seed.json")
DB = {"P001": ("pepero_almond", 164, 88, 25), "P002": ("OREO_original", 222, 52, 52), "P003": ("jelly_red", 126, 31, 12),
      "P004": ("다이제", 70, 70, 106), "P005": ("초코송이", 123, 86, 35), "P006": ("초코비", 93, 77, 129),
      "P007": ("초코픽", 65, 65, 121)}


def _rows(cat):
    return {k: (v.product_name, v.length_mm, v.width_mm, v.height_mm) for k, v in cat.products.items()}


def test_seed_products_and_box_pose():
    cat = load_catalog(MONGO, ONTO, uri="")
    assert _rows(cat) == DB
    bp = box_poses_from_specs(load_box_seed(MONGO))["B002"]          # 이전 시드는 꼭짓점 오타(688.89)로 5mm 다름
    assert (bp.x * 1000, bp.y * 1000) == pytest.approx((409.4, 148.7), abs=0.1)


def test_pie_class_is_not_mapped_to_new_p004():
    """P004 는 다이제. YOLO 가 'pie' 를 인식해도 다이제로 계산하지 않는다."""
    cat = load_catalog(MONGO, ONTO, uri="")
    assert "P004" not in CLASS_TO_PRODUCT_DEFAULT.values()
    assert resolve_class("pie", cat.products)[0] == "" and resolve_class("monshell", cat.products)[0] == ""
    assert resolve_class("다이제", cat.products)[0] == "P004" and resolve_class("초코픽", cat.products)[0] == "P007"


def test_ontology_seed_matches_ttl_shapes():
    """형태 · 온도는 DB 파트 packing.ttl (2026-11-30 PR 46). P004 는 몽쉘(차가움)이 아니라 다이제(원통)."""
    rows = {r["product_id"]: r for r in json.load(open(ONTO, encoding="utf-8"))["products"]}
    assert {k: v["shape"] for k, v in rows.items()} == {"P001": "box", "P002": "box", "P003": "box", "P004": "cylinder",
                                                      "P005": "box", "P006": "hex_prism", "P007": "frustum"}
    assert rows["P004"]["temperature"] == "room" and rows["P001"]["temperature"] == "cold"


def test_db_box_message_corners_are_used():
    """db_server /db/box 가 message 뒤에 붙이는 corners_json (실제 DB 값)을 시드보다 먼저 쓴다."""
    from packing_planner.box_frame import CORNERS_TAG, corners_from_message
    from packing_planner.db_schema import BoxSpec
    cs = [{"x": 0, "y": 100, "z": 5}, {"x": 200, "y": 100, "z": 5}, {"x": 0, "y": 0, "z": 5}, {"x": 200, "y": 0, "z": 5}]
    spec = [BoxSpec("B001", "b", 100, 200, 90), BoxSpec("B002", "b", 170, 260, 150)]
    got = corners_from_message(spec, "상자 [...]" + CORNERS_TAG + json.dumps({"B001": cs, "B002": None}))
    assert got[0].corners[1] == (200.0, 100.0, 5.0) and got[1].corners == ()
    for bad in ("", "상자", "상자" + CORNERS_TAG + "{깨짐", "상자" + CORNERS_TAG + "[1]"):
        assert [b.corners for b in corners_from_message(spec, bad)] == [(), ()]


def test_dict_shape_and_missing_temperature():
    from packing_planner.ontology import products_from_dict
    d = products_from_dict(json.dumps({"다이제": {"size": [70, 70, 106], "shape": "cylinder", "name": "다이제"}}))
    assert d["다이제"].shape == "cylinder" and d["다이제"].temperature == "room"


def test_seed_equals_live_db():
    uri = find_mongo_uri(os.path.expanduser("~/cobot2/db/.env"))
    if not uri:
        pytest.skip("MONGO_URI 없음")
    live, seed = load_catalog(MONGO, ONTO, uri=uri, fill_missing_from_seed=False), load_catalog(MONGO, ONTO, uri="")
    if live.source != "mongo":
        pytest.skip("MongoDB 접속 안 됨")
    assert _rows(live) == _rows(seed)
    assert {b.box_id: (b.length, b.width, b.height, b.corners) for b in live.boxes} == \
           {b.box_id: (b.length, b.width, b.height, b.corners) for b in seed.boxes}
