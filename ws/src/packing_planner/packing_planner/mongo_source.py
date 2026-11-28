"""MongoDB(Atlas) 에서 상품 · 상자 목록을 읽는다 (읽기 전용). 2026-11-27 계획.

DB 기준 (DB 파트 db/seed, 2026-11-27):
  Product {product_id: "P001", product_name: "pepero_almond", length, width, height}   (mm, 실측)
  Box     {box_id: "B003", box_name: "box_2-1", size: "large", post_no: "2-1", length, width, height}  (mm, 안쪽)

  - 계획 안에서 상품은 product_id(P001 …), 상자는 box_id(B001 …)로 다룬다 (PackingResult · Order FK 와 같게)
  - 주문 · UI 의 상자 값("1" · "2" · "2-1", small/medium/large, 소/중/대, 1호 …)은 Box.post_no · size 로 box_id 에 맞춘다
  - 주문의 물건 이름(빼빼로 · 오레오 …)은 order_json.NAME_ALIAS_DEFAULT 로 product_name 에 맞춘다
  - 무게 · 온도 등 온톨로지 속성은 아직 MongoDB 에 없어서 config/ontology_seed.json 에서 product_id 로 붙인다

접속 주소: 환경 변수 MONGO_URI, 없으면 .env 파일(MONGO_URI=...). 주소는 로그에 남기지 않는다.
pymongo 는 읽을 때만 import 한다 (없으면 시드 파일로 대신).
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field

from .db_schema import BoxSpec, OntologyProps, Product
from .ontology import ProductInfo

DEFAULT_DB = "AI_Smart_Packing_Robot"
SIZE_LABEL = {"small": "소", "medium": "중", "large": "대"}


@dataclass
class Catalog:
    products: dict[str, ProductInfo]
    boxes: list[BoxSpec]
    box_alias: dict[str, str]                 # 주문 · UI 상자 값 → box_id
    box_labels: dict[str, str]                # box_id → "소(1호)"
    source: str                               # mongo | seed
    warnings: list[str] = field(default_factory=list)


# --------------------------------------------------------------------------- 접속 주소
def find_mongo_uri(env_file: str = "") -> str:
    """MONGO_URI 환경 변수 → .env 파일 순서. 없으면 ""."""
    uri = os.environ.get("MONGO_URI", "").strip()
    if uri:
        return uri
    path = os.path.expanduser(env_file) if env_file else ""
    if path and os.path.isfile(path):
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line.startswith("MONGO_URI="):
                    return line.split("=", 1)[1].strip().strip('"').strip("'")
    return ""


def fetch_docs(uri: str, db_name: str = DEFAULT_DB, timeout_ms: int = 5000) -> tuple[list[dict], list[dict]]:
    """Product · Box 문서를 읽는다 (_id 제외). 실패하면 예외."""
    from pymongo import MongoClient   # 필요할 때만
    client = MongoClient(uri, serverSelectionTimeoutMS=timeout_ms)
    try:
        db = client[db_name]
        products = list(db.Product.find({}, {"_id": 0}))
        boxes = list(db.Box.find({}, {"_id": 0}))
    finally:
        client.close()
    return products, boxes


# --------------------------------------------------------------------------- 문서 → 계획 자료
def load_ontology(path: str) -> dict[str, dict]:
    """온톨로지 시드 → {product_id: 속성, product_name: 속성} (둘 다로 찾을 수 있게)."""
    with open(path, encoding="utf-8") as f:
        rows = json.load(f)["products"]
    out: dict[str, dict] = {}
    for r in rows:
        for k in (r.get("product_id"), r.get("product_name")):
            if k:
                out[k] = r
    return out


def products_from_docs(docs: list[dict], ontology: dict[str, dict]) -> tuple[dict[str, ProductInfo], list[str]]:
    out, warns = {}, []
    for d in docs:
        p = Product.from_doc(d)
        o = ontology.get(p.product_id) or ontology.get(p.product_name)
        if o is None:
            warns.append(f"온톨로지 속성 없음: {p.product_id}({p.product_name}) → 기본값(상온 · 상자형)")
            o = {}
        props = OntologyProps(float(o.get("weight_g", 0)), bool(o.get("is_valuable", False)),
                              float(o.get("fragility", 0)), o.get("temperature", "room"),
                              o.get("shape", "box"), float(o.get("grip_width_mm", 0)))
        out[p.product_id] = ProductInfo.from_db(p, props)
    return out, warns


def box_alias_from_docs(docs: list[dict]) -> dict[str, str]:
    """주문 · UI 상자 값 → box_id. post_no("2-1"), "2-1호", size(large), 소 · 중 · 대, box_id 자체."""
    alias: dict[str, str] = {}
    for d in docs:
        bid = d["box_id"]
        keys = [bid, d.get("box_name", "")]
        if d.get("post_no"):
            keys += [str(d["post_no"]), f"{d['post_no']}호"]
        if d.get("size"):
            keys += [d["size"], SIZE_LABEL.get(d["size"], "")]
        for k in keys:
            if k:
                alias[str(k)] = bid
    return alias


def box_labels_from_docs(docs: list[dict]) -> dict[str, str]:
    out = {}
    for d in docs:
        lab = SIZE_LABEL.get(d.get("size", ""), "")
        no = d.get("post_no", "")
        out[d["box_id"]] = f"{lab}({no}호)" if lab and no else (d.get("box_name") or d["box_id"])
    return out


def catalog_from_docs(product_docs, box_docs, ontology: dict[str, dict], source: str) -> Catalog:
    products, warns = products_from_docs(product_docs, ontology)
    return Catalog(products, [BoxSpec.from_doc(d) for d in box_docs], box_alias_from_docs(box_docs),
                   box_labels_from_docs(box_docs), source, warns)


def load_catalog(mongo_path: str, ontology_path: str, uri: str = "", db_name: str = DEFAULT_DB,
                 timeout_ms: int = 5000, fill_missing_from_seed: bool = True) -> Catalog:
    """uri 가 있으면 MongoDB, 실패하거나 없으면 시드 파일(mongo_seed.json = DB 내보내기).

    fill_missing_from_seed (2026-11-28): MongoDB 에 없는 상품은 시드 값으로 채운다 (DB 에 있는 상품은 DB 값 우선).
      예: DB 에서 P004(몽쉘)가 빠져도 계획은 4종 기준으로 동작."""
    ontology = load_ontology(ontology_path)
    warns: list[str] = []
    if uri:
        try:
            p_docs, b_docs = fetch_docs(uri, db_name, timeout_ms)
            if p_docs and b_docs:
                cat = catalog_from_docs(p_docs, b_docs, ontology, "mongo")
                if fill_missing_from_seed:
                    _fill_from_seed(cat, mongo_path, ontology)
                return cat
            warns.append("MongoDB Product · Box 가 비어 있음 → 시드 사용")
        except Exception as e:   # 접속 · 인증 · pymongo 없음
            warns.append(f"MongoDB 읽기 실패 → 시드 사용 ({type(e).__name__})")
    with open(mongo_path, encoding="utf-8") as f:
        seed = json.load(f)
    cat = catalog_from_docs(seed["products"], seed["boxes"], ontology, "seed")
    cat.warnings = warns + cat.warnings
    return cat


def _fill_from_seed(cat: Catalog, mongo_path: str, ontology: dict[str, dict]) -> None:
    """MongoDB 카탈로그에 없는 상품을 시드에서 더한다 (경고를 남김)."""
    try:
        with open(mongo_path, encoding="utf-8") as f:
            seed = json.load(f)
    except (OSError, ValueError) as e:
        cat.warnings.append(f"시드 파일을 못 읽어 빠진 상품을 채우지 못함 ({type(e).__name__})")
        return
    seed_products, _ = products_from_docs(seed.get("products", []), ontology)
    for pid, info in seed_products.items():
        if pid not in cat.products:
            cat.products[pid] = info
            cat.warnings.append(f"MongoDB 에 없는 상품 {pid}({info.product_name}) → 시드 값 사용 "
                                f"({info.width_mm:.0f}×{info.length_mm:.0f}×{info.height_mm:.0f})")
