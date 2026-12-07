"""노드 → 화면 메시지 (JSON 으로 바꿀 수 있는 dict). 노드(ros/node.py)가 부르고, 시험은 ROS 없이 부른다.

/looping/info     (래치) 시작 때 한 번: 실행 환경 · 상품 · 상자. 화면은 이걸로 주문 목록과 상자 크기를 안다
/looping/preview  계획이 나올 때마다: 상자 안 자리(상자 기준 mm)까지 담아 화면이 위에서 본 배치를 그릴 수 있게
"""
from __future__ import annotations

from typing import Iterable


def info_payload(world: str, armed: bool, order_topic: str, box_origin, boxes: Iterable,
                 products: dict) -> dict:
    """boxes: planning Box 목록. products: 시드 {product_id: 상품} (product_name · length_mm · width_mm · height_mm)."""
    return {
        "world": world, "armed": bool(armed), "order_topic": order_topic,
        "box_origin": [round(float(v), 1) for v in box_origin],
        "boxes": [{"box_id": b.box_id, "inner_mm": [float(v) for v in b.inner_mm]} for b in boxes],
        "products": [{"product_id": str(pid), "name": p.product_name,
                      "dims_mm": [float(p.length_mm), float(p.width_mm), float(p.height_mm)],
                      "valuable": bool(getattr(p, "is_valuable", False))}
                     for pid, p in products.items()],
    }


def preview_payload(plan, pack_plan=None) -> dict:
    """plan: contracts.Plan. pack_plan: planning.plan.Plan (planner.cur) — 있으면 상자 안 자리 · 크기를 붙인다.

    items 순서 = 놓을 순서. 이미 놓아 잠근 물건(fixed)은 앞에 두고 fixed=True.
    """
    placements = getattr(pack_plan, "placements", {}) or {}

    def item(s, fixed: bool) -> dict:
        d = {"item_id": s.item_id, "product": s.item_id.split("#")[0], "track_id": s.track_id,
             "target": [round(float(v), 1) for v in s.target], "fixed": fixed}
        pl = placements.get(s.item_id)
        if pl is not None:
            d["product"] = pl.item.product_id
            d["pos_mm"] = [round(float(v), 1) for v in pl.pos_mm]
            d["size_mm"] = [round(float(v), 1) for v in pl.size_mm]
        return d

    out = {"order_id": plan.order_id, "version": int(plan.version), "box_id": plan.box_id,
           "items": [item(s, True) for s in plan.fixed] + [item(s, False) for s in plan.steps]}
    if pack_plan is not None and getattr(pack_plan, "box_id", None) == plan.box_id:
        out["box_inner"] = [float(v) for v in pack_plan.box_inner]
        out["box_origin"] = [round(float(v), 1) for v in pack_plan.box_origin]
    return out
