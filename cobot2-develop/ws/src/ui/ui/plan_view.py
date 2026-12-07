"""적재 계획 미리 보기 · 확인 (2026-11-29 통합). ROS 없이 시험할 수 있게 계산만 둔다.

계획 노드가 /plan/preview (PackingPlan) 를 내보내면 화면에 순서 · 놓는 방향 표를 보여 주고,
3D 화면(scene3d.js)이 상자 · 물건 · 개략 경로를 그리고, 사용자가 "네 / 아니오" 를 누르면 /plan/confirm (PlanConfirm) 으로 답한다.
packing_planner/plan_confirm_popup.py (tkinter 창) 와 같은 규칙이다: 처음 계획만 묻고 재계획 · 상자 운반은 묻지 않는다.
"""
from __future__ import annotations

from ui.scene_view import plan_3d

NAMES = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "몽쉘", "icepack": "아이스팩"}
BOX_LABELS = {"B001": "1호", "B002": "2호", "B003": "2-1호"}     # 1 : B001, 2 : B002, 3 : B003
METHOD = {"": "", "push_down": "밀어 놓기", "tool_push": "도구로 밀기"}


def orientation_text(sx: float, sy: float, tipped: bool, place_method: str = "") -> str:
    turn = "가로" if sx >= sy else "세로"
    if place_method == "push_down":
        return f"눕힘 · {turn} (밀어 눕힘)"
    if tipped:
        return f"세움 · {turn}"
    return f"눕힘 · {turn}"


def plan_summary(msg) -> dict:
    """PackingPlan → 화면 JSON. 좌표는 상자 안 mm (원점 = 상자 내부 바닥 최소 꼭짓점)."""
    items = []
    for it in msg.items:
        c, s = it.placement_min_corner_mm, it.placed_size_mm
        items.append({"seq": int(it.sequence), "instance_id": it.instance_id, "product_id": it.product_id,
                      "name": NAMES.get(it.product_id, it.product_id),
                      "corner": [round(c.x, 1), round(c.y, 1), round(c.z, 1)],
                      "size": [round(s.x, 1), round(s.y, 1), round(s.z, 1)],
                      "orient": orientation_text(s.x, s.y, bool(it.tipped), it.place_method),
                      "method": METHOD.get(it.place_method, it.place_method)})
    items.sort(key=lambda d: d["seq"])
    # 3D 화면 값 (BASE mm, 개략 경로). box_pose 가 없는 메시지(시험용 가짜)면 None
    view3d = plan_3d(msg) if hasattr(msg, "box_pose") else None
    return {"view3d": view3d, "order_id": msg.order_id, "box_id": msg.box_id, "box_label": BOX_LABELS.get(msg.box_id, msg.box_id),
            "inner": [msg.box_inner_mm.x, msg.box_inner_mm.y, msg.box_inner_mm.z],
            "items": items, "util": round(float(msg.space_utilization), 3),
            "is_replan": bool(msg.is_replan), "warnings": list(msg.warnings)}


def should_ask(msg, asked: set) -> bool:
    """처음 계획(재계획 아님) · 물건 있음 · 상자 운반 아님 · 아직 안 물어본 주문."""
    return bool(msg.order_id) and msg.order_id not in asked and not msg.is_replan and len(msg.items) > 0 \
        and msg.pack_mode != "box_transfer"
