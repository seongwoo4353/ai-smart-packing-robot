"""주문 ↔ 실제 물건(Product Instance) 매칭과 상품 정보 결합.

상품 정보 = MongoDB Product(크기) + 온톨로지(무게·귀중품·파손·온도). 계획 파트는 읽기만 한다.
"""
from __future__ import annotations

import json
from dataclasses import dataclass

from .db_schema import BoxSpec, OntologyProps, Product
from .grasp import SceneObj


class PlanningError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


@dataclass(frozen=True)
class ProductInfo:
    """계획에 쓰는 상품 정보 (MongoDB Product + 온톨로지 속성)."""
    product_id: str
    product_name: str
    width_mm: float                 # MongoDB Product.width
    length_mm: float                # MongoDB Product.length
    height_mm: float                # MongoDB Product.height
    weight_g: float = 0.0           # 온톨로지
    is_valuable: bool = False       # 온톨로지: 귀중품 여부
    fragility: float = 0.0          # 온톨로지: 파손 위험
    temperature: str = "room"       # 온톨로지: 온도 민감성
    shape: str = "box"              # [제안]
    grip_width_mm: float = 0.0      # [제안]
    allow_tipping: bool = False
    com_mm: tuple[float, float, float] | None = None   # DB 무게중심 (X = length, Y = width, Z = height 축, 최소 모서리 기준 mm)

    @classmethod
    def from_db(cls, p: Product, o: OntologyProps) -> "ProductInfo":
        return cls(p.product_id, p.product_name, p.width, p.length, p.height, o.weight_g, o.is_valuable,
                   o.fragility, o.temperature, o.shape, o.grip_width_mm, com_mm=p.com_mm)

    def com_offset_local(self) -> tuple[float, float, float]:
        """무게중심 − 기하 중심, local_dims() 축(x = 긴 변, y = 짧은 변, z = 높이) 기준 mm. DB 값 없으면 0."""
        from .grip_point import com_offset_local
        if self.com_mm is None:
            return (0.0, 0.0, 0.0)
        cl, cw, cz = self.com_mm                       # DB 축 X = length, Y = width, Z = height
        # local_dims 는 긴 변이 x: length 가 길면 local (x, y) = (DB X, DB Y) 그대로, width 가 더 길면 바꿈
        lx, ly = (cl, cw) if self.length_mm >= self.width_mm else (cw, cl)
        return com_offset_local(self.local_dims(), (lx, ly, cz))

    def local_dims(self) -> tuple[float, float, float]:
        """로컬 x = 긴 변. 작업대에 놓인 자세 그대로의 크기 (비정형은 바운딩 박스)."""
        return (max(self.width_mm, self.length_mm), min(self.width_mm, self.length_mm), self.height_mm)

    def effective_grip_width(self) -> float:
        return self.grip_width_mm if self.grip_width_mm > 0 else self.local_dims()[1]


def match_order(order: dict[str, int], objects: list[SceneObj], products: dict[str, ProductInfo],
                min_confidence: float, dim_tolerance_mm: float
                ) -> tuple[list[tuple[SceneObj, ProductInfo]], list[str]]:
    """주문 수량만큼 인식된 개별 상품(instance)을 고른다. 모자라면 ORDER_MISMATCH."""
    warnings: list[str] = []
    pairs: list[tuple[SceneObj, ProductInfo]] = []
    for pid, qty in order.items():
        if qty <= 0:
            continue
        if pid not in products:
            raise PlanningError("UNKNOWN_PRODUCT", f"Product 컬렉션에 없는 상품: {pid}")
        cands = sorted((o for o in objects if o.product_id == pid), key=lambda o: o.confidence, reverse=True)
        ok = [o for o in cands if o.confidence >= min_confidence]
        if len(ok) < qty:
            raise PlanningError(
                "ORDER_MISMATCH",
                f"{pid}: 주문 {qty}개, 인식 {len(ok)}개 (신뢰도 {min_confidence} 미만 {len(cands) - len(ok)}개 제외)")
        if len(ok) > qty:
            warnings.append(f"{pid}: {len(ok)}개 인식, 신뢰도 상위 {qty}개 사용")
        for obj in ok[:qty]:
            pairs.append((obj, products[pid]))
            warnings.extend(_dimension_warnings(obj, products[pid], dim_tolerance_mm))
    if not pairs:
        raise PlanningError("ORDER_MISMATCH", "주문에 적재할 물건이 없음")
    return pairs, warnings


def _dimension_warnings(obj: SceneObj, info: ProductInfo, tol_mm: float) -> list[str]:
    """인지 측정 치수와 Product 크기가 다르면 경고."""
    m = [v * 1000.0 for v in obj.dims_m]
    if min(m) <= 0:
        return []
    ref = sorted(info.local_dims())
    meas = sorted(m)
    out = []
    for r, v in zip(ref, meas):
        if abs(r - v) > tol_mm:
            out.append(f"{obj.instance_id}({info.product_id}) 측정 {meas} vs Product {ref} (mm)")
            break
    return out


def load_product_seed(mongo_path: str, ontology_path: str) -> dict[str, ProductInfo]:
    """시드 파일 2개(MongoDB products + 온톨로지 속성)를 합친다. 데모·테스트용."""
    with open(mongo_path, encoding="utf-8") as f:
        mongo = json.load(f)
    with open(ontology_path, encoding="utf-8") as f:
        onto = {d["product_id"]: d for d in json.load(f)["products"]}
    out = {}
    for d in mongo["products"]:
        p = Product.from_doc(d)
        o = onto.get(p.product_id, {})
        props = OntologyProps(float(o.get("weight_g", 0)), bool(o.get("is_valuable", False)),
                              float(o.get("fragility", 0)), o.get("temperature", "room"),
                              o.get("shape", "box"), float(o.get("grip_width_mm", 0)))
        out[p.product_id] = ProductInfo.from_db(p, props)
    return out


def load_box_seed(mongo_path: str) -> list[BoxSpec]:
    with open(mongo_path, encoding="utf-8") as f:
        return [BoxSpec.from_doc(d) for d in json.load(f)["boxes"]]


def seed_paths() -> tuple[str, str]:
    """시드 파일 경로. 순서: 환경 변수 PACKING_PLANNER_CONFIG 폴더 → 설치된 share/packing_planner/config → 소스 폴더.
    (소스에서 시험할 때 예전에 빌드한 설치본 시드가 먼저 읽히지 않게 환경 변수로 고를 수 있다)"""
    import os
    env = os.environ.get("PACKING_PLANNER_CONFIG", "")
    if env and os.path.exists(os.path.join(env, "mongo_seed.json")):
        return os.path.join(env, "mongo_seed.json"), os.path.join(env, "ontology_seed.json")
    try:
        from ament_index_python.packages import get_package_share_directory
        base = os.path.join(get_package_share_directory("packing_planner"), "config")
    except Exception:
        base = ""
    if not base or not os.path.exists(os.path.join(base, "mongo_seed.json")):
        base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")
    return os.path.join(base, "mongo_seed.json"), os.path.join(base, "ontology_seed.json")


# ---------------------------------------------------------------- 물성 딕셔너리 (결정 2026-11-27 공통)
# DB 의 /ontology/dict 가 돌려주는 JSON: {키(인식 결과 = 상품 DB명): {"size": [가로, 세로, 깊이], "temperature": cool|warm|hot, "name"}}
# 계획 안에서는 기존 온도 값(room/cold/frozen/hot)을 그대로 쓰므로 경계에서 바꾼다.
DICT_TEMPERATURE = {"cool": "cold", "warm": "room", "hot": "hot"}   # cool = 냉장 · 냉동 (냉동을 따로 두지 않음)


def products_from_dict(dict_json: str, class_map: dict[str, str] | None = None) -> dict[str, ProductInfo]:
    """물성 딕셔너리 JSON → {product_id: ProductInfo}. 키는 class_map 으로 product_id 로 바꾼다 (없으면 키 그대로).

    size = [가로(length, 가장 긴 변), 세로(width), 깊이(height, 가장 짧은 변)] mm.
    온도 · 형태(shape) 칸은 온톨로지에 없으면 빠져서 온다 (warm · box 로 봄). 무게 · 파손은 기본값.
    """
    from .perception_map import map_class
    try:
        d = json.loads(dict_json or "{}")
    except json.JSONDecodeError as e:
        raise PlanningError("ONTOLOGY_UNAVAILABLE", f"물성 딕셔너리 JSON 오류: {e}") from e
    if not isinstance(d, dict):
        raise PlanningError("ONTOLOGY_UNAVAILABLE", "물성 딕셔너리가 JSON 객체가 아님")
    out: dict[str, ProductInfo] = {}
    for key, v in d.items():
        size = v.get("size") if isinstance(v, dict) else None
        if not (isinstance(size, (list, tuple)) and len(size) == 3):
            raise PlanningError("ONTOLOGY_UNAVAILABLE", f"{key}: size 는 [가로, 세로, 깊이] 3개여야 함 ({size!r})")
        temp = str(v.get("temperature", "warm")).lower()
        if temp not in DICT_TEMPERATURE:
            raise PlanningError("ONTOLOGY_UNAVAILABLE", f"{key}: temperature 는 cool/warm/hot ({temp!r})")
        length, width, height = (float(x) for x in size)
        pid = map_class(key, class_map)
        com = v.get("com")                                # 선택: [x, y, z] mm (X = length, Y = width, Z = height 축, 최소 모서리 기준)
        com = tuple(float(c) for c in com) if isinstance(com, (list, tuple)) and len(com) == 3 else None
        # shape (2026-11-30 PR 46): box · cylinder · hex_prism · jar · frustum. Phase 1 계산에는 안 씀 (planner._phase_mask)
        out[pid] = ProductInfo(pid, str(v.get("name") or key), width, length, height,
                               weight_g=float(v.get("weight_g") or 0),
                               temperature=DICT_TEMPERATURE[temp], shape=str(v.get("shape") or "box"), com_mm=com)
    return out
