"""MongoDB 실제 스키마 (DB 파트가 Atlas 에서 확인한 필드, 2026-11-26 19:02) 를 계획 파트에서 읽고 쓰는 형태.

컬렉션 6개와 필드 (PK = _id, UK = 업무 ID + Unique Index, FK = 다른 컬렉션 ID 를 가리키는 논리적 관계)
  1. Order            [UK] order_id, order_status, mode, items[{name, count, [FK] product_id}], conditions, raw_text
  2. Product          [UK] product_id, product_name, width, length, height
  3. Box              [UK] box_id, box_name, width, length, height
  4. PerceptionResult [UK] perception_result_id, [FK] order_id, original_image_path, cropped_image_path,
                      detections[{[FK] product_id, class_name, confidence, pose{position, orientation, frame_id}}]
  5. ProductInstance  [UK] instance_id, [FK] product_id, [FK] perception_result_id,
                      instance_pose{position{x,y,z}, orientation{x,y,z,w}, frame_id}
  6. PackingResult    [UK] packing_result_id, [FK] order_id, [FK] box_id, packing_status,
                      placements[{[FK] instance_id, position{x,y,z}, rotation{x,y,z}}]

- _id(ObjectId)는 MongoDB 가 만든다. 계획 코드는 업무 ID(UK)만 쓴다.
- FK 는 MongoDB 가 강제하지 않으므로, 저장 전에 check_references() 로 참조 대상이 있는지 검사한다.
- 크기 단위는 DB 문서에 저장되어 있지 않다. 계획 파트는 mm 로 쓴다 [확인 필요: DB 파트와 단위 확정].
- 이 문서에 없는 값(측정 크기, 그리퍼 폭 등)은 DB 에 쓰지 않는다. 온톨로지 속성은 MongoDB 밖(OntologyProps).
"""
from __future__ import annotations

from dataclasses import dataclass, field


def _xyz(v) -> dict:
    return {"x": float(v[0]), "y": float(v[1]), "z": float(v[2])}


def _xyzw(q) -> dict:
    return {"x": float(q[0]), "y": float(q[1]), "z": float(q[2]), "w": float(q[3])}


# --------------------------------------------------------------------------- 1. Order
@dataclass(frozen=True)
class OrderItem:
    name: str                 # 주문 제품명 (예: 빼빼로)
    count: int                # 주문 수량
    product_id: str = ""      # [FK] Product.product_id. 음성 노드는 비워 보내고, 계획이 이름을 매칭해 채운다

    def to_doc(self) -> dict:
        return {"name": self.name, "count": self.count, "product_id": self.product_id}


@dataclass(frozen=True)
class Order:
    order_id: str                                  # [UK]
    order_status: str = ""                         # 예: ok
    mode: str = "simple"                           # simple | group
    items: tuple[OrderItem, ...] = ()
    conditions: tuple[str, ...] = ()
    raw_text: str = ""                             # STT 원문
    box: str | None = None                         # small | medium | large (2026-11-27 통합)
    box_id: str | None = None                      # [FK → Box] "1" | "2" | "2-1"
    box_source: str | None = None                  # voice | ui

    @classmethod
    def from_doc(cls, d: dict) -> "Order":
        return cls(str(d["order_id"]), d.get("order_status", ""), d.get("mode", "simple") or "simple",
                   tuple(OrderItem(i.get("name", ""), int(i.get("count", 1)), i.get("product_id", "") or "")
                         for i in d.get("items", [])),
                   tuple(d.get("conditions", []) or []), d.get("raw_text", ""),
                   d.get("box"), d.get("box_id"), d.get("box_source"))

    def to_doc(self) -> dict:
        doc = {"order_id": self.order_id, "order_status": self.order_status, "mode": self.mode,
               "items": [i.to_doc() for i in self.items], "conditions": list(self.conditions),
               "raw_text": self.raw_text}
        # 음성 /db/order 가 먼저 넣은 상자 정보를 계획 저장(upsert)이 None 으로 덮지 않게, 값이 있을 때만 넣는다
        doc.update({k: v for k, v in (("box", self.box), ("box_id", self.box_id), ("box_source", self.box_source))
                    if v is not None})
        return doc


# --------------------------------------------------------------------------- 2. Product · 3. Box
def _num(v) -> float:
    """숫자 또는 MongoDB 확장 JSON({"$numberInt": "10"}, {"$numberDouble": "1.5"} …)을 float 로."""
    if isinstance(v, dict):
        for k in ("$numberInt", "$numberLong", "$numberDouble", "$numberDecimal"):
            if k in v:
                return float(v[k])
        raise ValueError(f"숫자가 아님: {v!r}")
    return float(v)


@dataclass(frozen=True)
class Product:
    product_id: str           # [UK]
    product_name: str
    width: float              # 계획: 짧은 변
    length: float             # 계획: 긴 변
    height: float
    # 무게중심 (2026-11-28 계획 제안): 상품 좌표계 mm, 원점 = 최소 모서리, DB 축 X = length, Y = width, Z = height
    #   DB 필드 com_x · com_y · com_z (또는 com: {x, y, z}). 없으면 None → 기하 중심 (X/2, Y/2, Z/2)
    com_x: float | None = None
    com_y: float | None = None
    com_z: float | None = None

    @classmethod
    def from_doc(cls, d: dict) -> "Product":
        c = d.get("com") if isinstance(d.get("com"), dict) else {}
        get = lambda k: d.get(f"com_{k}", c.get(k))
        com = [get(k) for k in "xyz"]
        com = [_num(v) for v in com] if all(v is not None for v in com) else [None, None, None]
        return cls(d["product_id"], d.get("product_name", ""), _num(d["width"]), _num(d["length"]),
                   _num(d["height"]), *com)

    @property
    def com_mm(self) -> tuple[float, float, float] | None:
        """(com_x, com_y, com_z) = DB 축 (X = length, Y = width, Z = height). 셋 다 있을 때만."""
        if self.com_x is None or self.com_y is None or self.com_z is None:
            return None
        return (self.com_x, self.com_y, self.com_z)


@dataclass(frozen=True)
class BoxSpec:
    box_id: str               # [UK]
    box_name: str
    width: float              # 계획: 상자 내부 짧은 변
    length: float             # 계획: 상자 내부 긴 변
    height: float
    # 상자 놓는 자리 안쪽 바닥 꼭짓점 4개 (2026-11-28 DB Box.corners, 로봇 베이스 mm (x, y, z)) — box_frame.box_pose_from_corners
    corners: tuple = ()

    @classmethod
    def from_doc(cls, d: dict) -> "BoxSpec":
        corners = tuple((_num(c["x"]), _num(c["y"]), _num(c.get("z", 0.0))) for c in d.get("corners") or ()
                        if isinstance(c, dict) and "x" in c and "y" in c)
        return cls(d["box_id"], d.get("box_name", ""), _num(d["width"]), _num(d["length"]), _num(d["height"]), corners)


# --------------------------------------------------------------------------- 4. PerceptionResult (인지 파트가 씀)
@dataclass(frozen=True)
class Detection:
    product_id: str                                      # [FK] Product.product_id
    class_name: str                                      # 모델 클래스 이름 (예: peppero_almond)
    confidence: float
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]       # 쿼터니언 x, y, z, w
    frame_id: str = ""

    @classmethod
    def from_doc(cls, d: dict) -> "Detection":
        pose = d.get("pose", {})
        p, o = pose.get("position", {}), pose.get("orientation", {})
        return cls(d.get("product_id", ""), d.get("class_name", ""), float(d.get("confidence", 0.0)),
                   (float(p.get("x", 0)), float(p.get("y", 0)), float(p.get("z", 0))),
                   (float(o.get("x", 0)), float(o.get("y", 0)), float(o.get("z", 0)), float(o.get("w", 1))),
                   pose.get("frame_id", ""))


@dataclass(frozen=True)
class PerceptionResult:
    perception_result_id: str                            # [UK]
    order_id: str                                        # [FK] Order.order_id
    original_image_path: str = ""
    cropped_image_path: str = ""
    detections: tuple[Detection, ...] = ()

    @classmethod
    def from_doc(cls, d: dict) -> "PerceptionResult":
        return cls(d["perception_result_id"], d.get("order_id", ""), d.get("original_image_path", ""),
                   d.get("cropped_image_path", ""), tuple(Detection.from_doc(x) for x in d.get("detections", [])))


# --------------------------------------------------------------------------- 5. ProductInstance
@dataclass(frozen=True)
class ProductInstance:
    instance_id: str                                     # [UK]
    product_id: str                                      # [FK] Product.product_id
    perception_result_id: str                            # [FK] PerceptionResult.perception_result_id
    position: tuple[float, float, float]                 # instance_pose.position (선반 좌표계, m)
    orientation: tuple[float, float, float, float]       # instance_pose.orientation (쿼터니언)
    frame_id: str = ""

    def to_doc(self) -> dict:
        return {"instance_id": self.instance_id, "product_id": self.product_id,
                "perception_result_id": self.perception_result_id,
                "instance_pose": {"position": _xyz(self.position), "orientation": _xyzw(self.orientation),
                                  "frame_id": self.frame_id}}


# --------------------------------------------------------------------------- 6. PackingResult
PACKING_STATUS = ("planned", "running", "completed", "failed")   # [제안] DB 예시 값은 completed


@dataclass(frozen=True)
class PlacementDoc:
    instance_id: str                                     # [FK] ProductInstance.instance_id
    position: tuple[float, float, float]                 # 상자 안 배치 좌표 (상자 좌표계 최소 모서리, mm) [확인 필요]
    rotation: tuple[float, float, float]                 # 배치 회전 (deg, x·y·z 축). 세운 그대로면 (0, 0, yaw)

    def to_doc(self) -> dict:
        return {"instance_id": self.instance_id, "position": _xyz(self.position), "rotation": _xyz(self.rotation)}


@dataclass
class PackingResult:
    packing_result_id: str                               # [UK]
    order_id: str                                        # [FK] Order.order_id
    box_id: str                                          # [FK] Box.box_id
    packing_status: str = "planned"
    placements: list[PlacementDoc] = field(default_factory=list)

    def to_doc(self) -> dict:
        return {"packing_result_id": self.packing_result_id, "order_id": self.order_id, "box_id": self.box_id,
                "packing_status": self.packing_status, "placements": [p.to_doc() for p in self.placements]}


# --------------------------------------------------------------------------- FK 검사 (MongoDB 가 강제하지 않음)
def check_references(*, product_ids=(), box_ids=(), order_ids=(), instance_ids=(), perception_result_ids=(),
                     order: Order | None = None, instances: list[ProductInstance] = (),
                     packing: PackingResult | None = None) -> list[str]:
    """저장 전에 FK 가 가리키는 대상이 있는지 본다. 빈 목록이면 통과.
    *_ids 는 DB 에 이미 있는(또는 같이 저장할) 업무 ID 집합."""
    P, B, O, I, R = (set(x) for x in (product_ids, box_ids, order_ids, instance_ids, perception_result_ids))
    errs: list[str] = []
    if order is not None:
        for it in order.items:
            if it.product_id and it.product_id not in P:
                errs.append(f"Order.items[{it.name}].product_id={it.product_id} 가 Product 에 없음")
        if B and order.box_id and order.box_id not in B:
            errs.append(f"Order.box_id={order.box_id} 가 Box 에 없음")
    for ins in instances:
        if ins.product_id not in P:
            errs.append(f"ProductInstance {ins.instance_id}.product_id={ins.product_id} 가 Product 에 없음")
        if R and ins.perception_result_id not in R:
            errs.append(f"ProductInstance {ins.instance_id}.perception_result_id={ins.perception_result_id} 없음")
    if packing is not None:
        if O and packing.order_id not in O:
            errs.append(f"PackingResult.order_id={packing.order_id} 가 Order 에 없음")
        if packing.box_id not in B:
            errs.append(f"PackingResult.box_id={packing.box_id} 가 Box 에 없음")
        known = I | {i.instance_id for i in instances}
        for pl in packing.placements:
            if pl.instance_id not in known:
                errs.append(f"PackingResult.placements[].instance_id={pl.instance_id} 가 ProductInstance 에 없음")
        if packing.packing_status not in PACKING_STATUS:
            errs.append(f"packing_status={packing.packing_status} (허용: {', '.join(PACKING_STATUS)})")
    return errs


# --------------------------------------------------------------------------- 온톨로지 (MongoDB 밖)
@dataclass(frozen=True)
class OntologyProps:
    """온톨로지 관리 속성 (MongoDB 스키마에 없음). 형상·파지 폭은 계획 파트 [제안]."""
    weight_g: float = 0.0
    is_valuable: bool = False       # 귀중품 여부
    fragility: float = 0.0          # 파손 위험 0~1 [제안: 척도 미정]
    temperature: str = "room"       # 온도 민감성: room | cold | frozen | hot [제안]
    shape: str = "box"              # [제안] box | cylinder | hex_prism | sphere | irregular
    grip_width_mm: float = 0.0      # [제안] 비정형 물건의 실제 파지 폭
