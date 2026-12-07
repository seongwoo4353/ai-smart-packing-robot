"""물건 하나를 넣을 때마다 작업대 다시 확인 (2026-11-29, 인지 폐루프 첫 단계). ROS 없이 동작.

흐름 (packing_planner_node._send_items, pack.per_item 일 때)
  물건 k 를 /pack 으로 넣음 → 성공 → 남은 물건이 있으면 /perception/objects 다시 → 이 파일로 비교
    같음      → 계획 그대로 다음 물건
    다름      → 다시 인식한 장면으로 남은 물건만 재계획 (planner.replan_remaining, 상자 안 물건은 고정)
  마지막 물건 뒤 (물건 1개 주문 포함, 2026-11-29 저녁 추가): 다시 인식 → hidden_extra 로 '숨어 있던 주문 물건' 찾기
    - 주문 물건 지정 없음("적재 진행" = 작업대 물건 전부): 상자 밖에 보이는 물건 전부
    - 주문 물건 지정: 주문 수량 − 이미 넣은 수량이 남았고 그 물건이 보이면 그만큼
    있으면 같은 상자에 이어서 계획 (planner.replan_remaining extra_order), 없으면 주문 끝
    예) 17:31 실물: 오레오 아래 마이쮸가 깔려 있어 처음엔 오레오만 인식 (오레오 높이 65 mm, DB 50)

"다름" 의 뜻 (남은 물건마다, 같은 상품끼리 가까운 것부터 1:1 짝짓기)
  - 계획 때 집으려던 자리에서 tol_mm 넘게 움직임 (앞 물건을 집다가 건드림)
  - 같은 상품이 작업대에서 안 보임 (사라짐 · 가려짐)
  주문에 없는 물건이 새로 보이는 것은 무시 (사용자 결정 2026-11-29: 주문에 있는 물건만)
상자 안에 이미 넣은 물건도 카메라에 보이므로, 상자 놓는 자리 안에 중심이 있는 인식 결과는 먼저 뺀다.
"""
from __future__ import annotations

import math
from typing import Sequence

from .box_frame import box_region, overlap, rect

MISSING = "missing"
MOVED = "moved"


def outside_box(objects: Sequence, pose, inner_mm: Sequence[float], margin_mm: float = 10.0) -> list:
    """상자 놓는 자리(+ 여유) 안에 중심이 있는 인식 결과를 뺀다 (상자 안 물건 = 이미 넣은 것)."""
    region = box_region(pose, inner_mm, margin_mm)
    out = []
    for o in objects:
        dot = rect(o.x_m * 1000.0, o.y_m * 1000.0, 0.5, 0.5, 0.0)
        if not overlap(dot, region):
            out.append(o)
    return out


def check_remaining(remaining: Sequence, objects: Sequence, tol_mm: float) -> list[tuple[str, str, str]]:
    """남은 계획 물건(PlannedItem.pick_obj) ↔ 다시 인식한 물건. 반환: [(instance_id, MISSING | MOVED, 설명)].

    빈 목록 = 계획 그대로 가도 됨. pick_obj 가 없는 물건(예전 계획)은 건너뛴다.
    """
    pool: dict[str, list] = {}
    for o in objects:
        pool.setdefault(o.product_id, []).append(o)
    problems = []
    for it in remaining:
        want = getattr(it, "pick_obj", None)
        if want is None:
            continue
        cands = pool.get(it.product_id, [])
        if not cands:
            problems.append((it.instance_id, MISSING, f"{it.product_id}: 작업대에서 안 보임"))
            continue
        best = min(cands, key=lambda o: _dist_mm(o, want))
        d = _dist_mm(best, want)
        cands.remove(best)
        if d > tol_mm:
            problems.append((it.instance_id, MOVED, f"{it.product_id}: 계획 자리에서 {d:.0f} mm 움직임 "
                                                    f"(허용 {tol_mm:.0f})"))
    return problems


def _dist_mm(a, b) -> float:
    return math.hypot(a.x_m - b.x_m, a.y_m - b.y_m) * 1000.0


def drop_picked(objects: Sequence, placed_items: Sequence, tol_mm: float) -> list:
    """이미 넣은 물건(PlannedItem.pick_obj)의 집었던 자리에 같은 상품이 보이면 뺀다 (같은 물건을 다시 세지 않게)."""
    spots = [it.pick_obj for it in placed_items if getattr(it, "pick_obj", None) is not None]
    out = []
    for o in objects:
        hit = next((w for w in spots if w.product_id == o.product_id and _dist_mm(o, w) <= tol_mm), None)
        if hit is None:
            out.append(o)
        else:
            spots.remove(hit)
    return out


def hidden_extra(order_counts: dict[str, int], take_all: bool, placed_pids: Sequence[str],
                 objects: Sequence) -> dict[str, int]:
    """마지막 물건을 넣은 뒤 다시 본 작업대(상자 밖) → 같은 상자에 더 넣을 물건 {product_id: 개수}.

    take_all: 주문에 물건 지정이 없음 (작업대 물건 전부) → 보이는 것 전부.
    아니면 주문 수량 − 넣은 수량 중 보이는 만큼. 주문에 없는 물건은 넣지 않는다.
    """
    visible: dict[str, int] = {}
    for o in objects:
        visible[o.product_id] = visible.get(o.product_id, 0) + 1
    if take_all:
        return visible
    placed: dict[str, int] = {}
    for pid in placed_pids:
        placed[pid] = placed.get(pid, 0) + 1
    out = {}
    for pid, n in order_counts.items():
        short = int(n) - placed.get(pid, 0)
        if short > 0 and visible.get(pid, 0) > 0:
            out[pid] = min(short, visible[pid])
    return out
