"""MongoDB 연결 (mongo_source): 문서 → 계획 자료, 접속 실패 시 시드, 실제 Atlas 읽기.

실제 DB 시험은 MONGO_URI 환경 변수나 ~/cobot2/db/.env 가 있고 pymongo 가 있을 때만 돈다 (주소는 출력하지 않음)."""
import os

import pytest

from packing_planner.grasp import SceneObj
from packing_planner.mongo_source import (box_alias_from_docs, box_labels_from_docs, find_mongo_uri, load_catalog,
                                          load_ontology, products_from_docs)
from packing_planner.ontology import seed_paths
from packing_planner.order_json import parse_order, resolve_order
from packing_planner.planner import PlannerConfig, create_plan
from packing_planner.sim_scene import inventory_to_scene

MONGO_SEED, ONTO_SEED = seed_paths()
BOX_DOCS = [{"box_id": "B001", "box_name": "box_1", "size": "small", "post_no": "1", "length": 211, "width": 180, "height": 90},
            {"box_id": "B002", "box_name": "box_2", "size": "medium", "post_no": "2", "length": 260, "width": 170, "height": 150},
            {"box_id": "B003", "box_name": "box_2-1", "size": "large", "post_no": "2-1", "length": 340, "width": 245, "height": 100}]
ENV_FILE = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "db", ".env")


# ------------------------------------------------------------------------------------------- DB 없이
def test_box_alias_covers_order_ui_and_db_values():
    a = box_alias_from_docs(BOX_DOCS)
    for key, bid in [("2-1", "B003"), ("2-1호", "B003"), ("large", "B003"), ("대", "B003"), ("B003", "B003"),
                     ("1", "B001"), ("small", "B001"), ("소", "B001"), ("2호", "B002"), ("medium", "B002")]:
        assert a[key] == bid, key
    assert box_labels_from_docs(BOX_DOCS) == {"B001": "소(1호)", "B002": "중(2호)", "B003": "대(2-1호)"}


def test_products_merge_ontology_by_id_or_name():
    onto = load_ontology(ONTO_SEED)
    docs = [{"product_id": "P001", "product_name": "pepero_almond", "length": 164, "width": 88, "height": 25},
            {"product_id": "P009", "product_name": "새상품", "length": 100, "width": 50, "height": 20}]
    prods, warns = products_from_docs(docs, onto)
    assert prods["P001"].temperature == "cold" and prods["P001"].local_dims() == (164, 88, 25)   # packing.ttl
    assert prods["P009"].temperature == "room" and any("P009" in w for w in warns)              # 온톨로지 없음 → 기본값


def test_find_uri_env_then_file(tmp_path, monkeypatch):
    monkeypatch.delenv("MONGO_URI", raising=False)
    f = tmp_path / ".env"
    f.write_text("# 주석\nMONGO_URI=mongodb://user:pw@example.invalid/\n", encoding="utf-8")
    assert find_mongo_uri(str(f)) == "mongodb://user:pw@example.invalid/"
    monkeypatch.setenv("MONGO_URI", "mongodb://from-env/")
    assert find_mongo_uri(str(f)) == "mongodb://from-env/"
    monkeypatch.delenv("MONGO_URI")
    assert find_mongo_uri(str(tmp_path / "없음.env")) == ""


def test_load_catalog_falls_back_to_seed_when_db_unreachable():
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri="mongodb://127.0.0.1:1/", timeout_ms=300)
    assert cat.source == "seed" and any("시드 사용" in w for w in cat.warnings)
    assert sorted(cat.products) == ["P001", "P002", "P003", "P004"] and cat.box_alias["2-1"] == "B003"


def test_load_catalog_without_uri_uses_seed():
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri="")
    assert cat.source == "seed" and cat.warnings == []


# ------------------------------------------------------------------------------------------- 실제 Atlas
def _live_uri():
    pytest.importorskip("pymongo")
    uri = find_mongo_uri(ENV_FILE)
    if not uri:
        pytest.skip("MONGO_URI 없음 (환경 변수 · db/.env)")
    return uri


def _plan_from_voice(cat, names: dict, box_value: str):
    """음성 주문(한국어 이름 · 상자 '2-1' 등) → DB 상품 · 상자로 계획."""
    objs, _ = inventory_to_scene(names, cat.products)
    shelf = [SceneObj(o.instance_id, o.product_id, 0.95, o.x_m, o.y_m, o.z_m, 0.0, quat=o.quat) for o in objs]
    parsed = parse_order({"order_id": "T", "order_status": "ok", "mode": "simple",
                          "items": [{"name": n, "count": c} for n, c in names.items()], "box_id": box_value})
    order, _ = resolve_order(parsed, shelf, {k: v.product_name for k, v in cat.products.items()})
    return create_plan(order, shelf, cat.products, cat.boxes, PlannerConfig(), "simple",
                       cat.box_alias.get(parsed.box_hint, parsed.box_hint))


def test_live_db_catalog_matches_seed():
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri=_live_uri())
    assert cat.source == "mongo", cat.warnings
    seed = load_catalog(MONGO_SEED, ONTO_SEED, uri="")
    assert {k: v.local_dims() for k, v in cat.products.items()} == {k: v.local_dims() for k, v in seed.products.items()}
    assert [(b.box_id, b.length, b.width, b.height) for b in cat.boxes] == \
           [(b.box_id, b.length, b.width, b.height) for b in seed.boxes]


def test_live_db_order_to_plan():
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri=_live_uri())
    res = _plan_from_voice(cat, {"빼빼로": 1, "오레오": 1, "마이쮸": 1}, "2")
    assert res.success and res.box.box_id == "B002"
    assert sorted(it.product_id for it in res.items) == ["P001", "P002", "P003"]
    small = _plan_from_voice(cat, {"오레오": 1}, "1")
    assert small.error_code == "BOX_TOO_SMALL" and "소(1호)" in small.message
    pie = _plan_from_voice(cat, {"몽쉘": 1}, "2-1")
    assert pie.success and pie.items[0].placement.item.push_down   # 두께 58 을 쥐고 밀어 놓기 (2-1호)


# ------------------------------------------------------------------------------------------- YOLO 클래스 → DB 상품
from packing_planner.perception_map import resolve_class   # noqa: E402

YOLO_REAL = {"peppero_almond": "P001", "jelly_red": "P003"}   # train_v2/best.pt names (인지 2026-11-26)


@pytest.mark.parametrize("label,pid", [
    ("P001", "P001"), ("pepero_almond", "P001"), ("peppero_almond", "P001"),   # 철자 다름 (p 두 번)
    ("jelly_red", "P003"), ("OREO_original", "P002"), ("oreo_original", "P002"), ("pie", "P004"),
    ("oreo", "P002"), ("monshell", "P004"), ("mychew_grape", "P003"),          # 예전 클래스 이름: 고정 표
])
def test_resolve_yolo_class_to_db_product(label, pid):
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri="")
    got, name, _ = resolve_class(label, cat.products)
    assert got == pid and name == cat.products[pid].product_name


def test_resolve_unknown_class():
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri="")
    assert resolve_class("egg", cat.products)[0] == "" and resolve_class("", cat.products)[0] == ""


def test_live_db_resolves_real_yolo_classes():
    """실제 MongoDB Product 로 실제 YOLO 클래스 이름을 찾는다."""
    cat = load_catalog(MONGO_SEED, ONTO_SEED, uri=_live_uri())
    assert cat.source == "mongo"
    for cls, pid in YOLO_REAL.items():
        got, name, _ = resolve_class(cls, cat.products)
        assert got == pid and name == cat.products[pid].product_name



def test_missing_db_product_filled_from_seed():
    """2026-11-28: DB 에서 몽쉘(P004)이 빠져도 시드로 채워 4종 기준 (DB 에 있는 상품은 DB 값 우선)."""
    import json as _json
    from packing_planner.mongo_source import Catalog, _fill_from_seed, catalog_from_docs, load_ontology
    mongo_path, onto_path = seed_paths()
    seed = _json.load(open(mongo_path, encoding="utf-8"))
    onto = load_ontology(onto_path)
    db_products = [dict(d) for d in seed["products"] if d["product_id"] != "P004"]
    db_products[0]["height"] = 99                                   # DB 값이 시드와 다르면 DB 값 유지
    cat = catalog_from_docs(db_products, seed["boxes"], onto, "mongo")
    assert "P004" not in cat.products
    _fill_from_seed(cat, mongo_path, onto)
    assert set(cat.products) == {"P001", "P002", "P003", "P004"}
    assert cat.products[db_products[0]["product_id"]].height_mm == 99
    assert any("P004" in w and "시드" in w for w in cat.warnings)


# ---------------------------------------------------------------- MongoDB 인식 결과 → 작업대 물건 (2026-11-28, observe_pick.py)
def _inst(iid, pid, cls, x, y, z, yaw):
    return {"instance_id": iid, "product_id": pid, "class_name": cls, "perception_result_id": "PR_T", "yaw_deg": yaw,
            "instance_pose": {"position": {"x": x, "y": y, "z": z}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1},
                              "frame_id": "base"}}


def test_scene_from_instances_flat_and_standing():
    import math
    from packing_planner.box_selector import measure_from_pose
    from packing_planner.mongo_source import scene_from_instances
    from packing_planner.ontology import load_product_seed
    products = load_product_seed(*seed_paths())
    insts = [_inst("I1", "P002", "OREO_original", 400.0, -200.0, 34 + 52, 30.0),   # 오레오 눕힘, 윗면 86mm
             _inst("I2", "P004", "pie", 300.0, -300.0, 34 + 202, 0.0),             # 몽쉘 옆으로 세움, 윗면 236mm
             _inst("I3", None, "peppero_almond", 250.0, -150.0, 34 + 25, -90.0)]   # product_id 없음 → 이름
    objs, warns = scene_from_instances(insts, products, 0.034, [{"class_name": "OREO_original", "confidence": 0.93}])
    o1, o2, o3 = objs
    assert (o1.x_m, o1.y_m) == pytest.approx((0.400, -0.200)) and o1.confidence == pytest.approx(0.93)
    assert o1.z_m == pytest.approx(0.034 + 0.026)                       # 중심 = 작업면 + 높이/2
    L, W, H, yaw = measure_from_pose((0.222, 0.052, 0.052), o1.quat)
    assert (L, H) == pytest.approx((222, 52)) and math.degrees(yaw) == pytest.approx(30.0, abs=1e-6)
    L, W, H, _ = measure_from_pose((0.235, 0.202, 0.058), o2.quat)     # 옆으로 세움 → 높이 = width 202
    assert H == pytest.approx(202) and o2.z_m == pytest.approx(0.034 + 0.101)
    assert any("옆으로 세워" in w for w in warns)
    assert o3.product_id == "peppero_almond"                            # 노드가 resolve_class 로 P001 을 찾음


def test_planner_plans_from_db_instances():
    from packing_planner.mongo_source import scene_from_instances
    from packing_planner.ontology import load_box_seed, load_product_seed
    from packing_planner.planner import plan_in_boxes
    from packing_planner.transforms import BoxPose
    products = load_product_seed(*seed_paths())
    insts = [_inst("I1", "P001", "peppero_almond", 232.0, -224.0, 59.0, 0.0),
             _inst("I2", "P003", "jelly_red", 213.0, -514.0, 46.0, 0.0)]
    objs, _ = scene_from_instances(insts, products, 0.034)
    res = plan_in_boxes({"P001": 1, "P003": 1}, objs, products, load_box_seed(seed_paths()[0]),
                        PlannerConfig(box_pose=BoxPose(0.30, -0.25, 0.0, 0.0)))
    assert res.success and res.box.box_id == "B001"
    assert {it.instance_id for it in res.items} == {"I1", "I2"}
