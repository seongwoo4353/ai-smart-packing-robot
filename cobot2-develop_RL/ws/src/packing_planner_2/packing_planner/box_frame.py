"""상자 놓는 좌표계 (DB Box.corners) · 작업대 물건 배치 제약 (2026-11-28).

DB Box 문서의 corners: 상자를 놓는 자리 안쪽 바닥 꼭짓점 4개 (로봇 베이스 mm, z = 그리퍼 끝이 바닥에 닿은 TCP 높이).
  예 B003: (333.25, 324.90) (665.68, 314.28) (333.65, 74.22) (677.61, 74.56)

상자 좌표계 (계획 BoxPose, 원점 = 안쪽 바닥 최소 꼭짓점, x = 긴 변)
  - 방향(yaw): 긴 변 두 개의 방향 평균 (꼭짓점 측정 오차를 줄임)
  - 위치: 꼭짓점 4개의 가운데에 DB 안쪽 크기(length × width) 사각형을 맞춤 → 원점 = 가운데 − R(yaw)·(L/2, W/2)
  - 높이: 꼭짓점 z 평균 (m)

작업대 배치 제약 (시작 시)
  1. 물건이 작업대 판 안에 있다
  2. 물건끼리 겹치지 않는다
  3. 물건이 상자 놓는 자리(모든 상자의 corners 사각형 + 여유) 밖에 있다
"""
from __future__ import annotations

import math
from typing import Sequence

from .transforms import BoxPose

Pt = tuple[float, float]


def _corners_xyz(corners) -> list[tuple[float, float, float]]:
    out = []
    for c in corners or ():
        if isinstance(c, dict):
            out.append((float(c["x"]), float(c["y"]), float(c.get("z", 0.0))))
        else:
            out.append((float(c[0]), float(c[1]), float(c[2]) if len(c) > 2 else 0.0))
    return out


def box_pose_from_corners(corners, length_mm: float, width_mm: float) -> BoxPose:
    """꼭짓점 4개 (mm) + DB 안쪽 크기 → 상자 좌표계 BoxPose (m, rad)."""
    pts = _corners_xyz(corners)
    if len(pts) != 4:
        raise ValueError(f"상자 꼭짓점은 4개여야 함 ({len(pts)}개)")
    L, W = max(length_mm, width_mm), min(length_mm, width_mm)
    # 두 긴 변: 4개 점 중 가장 먼 쌍의 방향이 아니라, 짝을 지어 길이가 L 에 가까운 변 두 개
    best = None
    for a in range(4):
        for b in range(a + 1, 4):
            rest = [k for k in range(4) if k not in (a, b)]
            d1 = math.dist(pts[a][:2], pts[b][:2])
            d2 = math.dist(pts[rest[0]][:2], pts[rest[1]][:2])
            # (a, b) 와 나머지 두 점이 서로 마주 보는 두 긴 변이어야 함 (대각선 제외)
            err = abs(d1 - L) + abs(d2 - L)
            if best is None or err < best[0]:
                best = (err, (a, b), tuple(rest))
    _, e1, e2 = best

    def direction(i, j):
        (x1, y1, _), (x2, y2, _) = pts[i], pts[j]
        if x2 < x1:                                     # 같은 쪽(+x)을 보게
            x1, y1, x2, y2 = x2, y2, x1, y1
        return math.atan2(y2 - y1, x2 - x1)
    a1, a2 = direction(*e1), direction(*e2)
    yaw = math.atan2(math.sin(a1) + math.sin(a2), math.cos(a1) + math.cos(a2))
    cx = sum(p[0] for p in pts) / 4.0
    cy = sum(p[1] for p in pts) / 4.0
    cz = sum(p[2] for p in pts) / 4.0
    c, s = math.cos(yaw), math.sin(yaw)
    ox = cx - (c * L / 2.0 - s * W / 2.0)
    oy = cy - (s * L / 2.0 + c * W / 2.0)
    return BoxPose(ox / 1000.0, oy / 1000.0, cz / 1000.0, yaw)


def box_poses_from_specs(specs) -> dict:
    """BoxSpec 목록 (corners 있는 것만) → {box_id: BoxPose}."""
    out = {}
    for b in specs:
        corners = getattr(b, "corners", ())
        if corners and len(corners) == 4:
            out[b.box_id] = box_pose_from_corners(corners, b.length, b.width)
    return out


def fill_corners(specs, ref_specs) -> tuple[list, list[str]]:
    """corners 가 빈 상자에 ref_specs 의 같은 box_id corners 를 채운다 → (상자 목록, 채운 box_id).

    2026-11-29: db_server /db/box (BoxSpec msg) 는 corners 를 주지 않음 → MongoDB · 시드 Box.corners 로 보충."""
    from dataclasses import replace
    ref = {b.box_id: b.corners for b in ref_specs if len(getattr(b, "corners", ()) or ()) == 4}
    out, filled = [], []
    for b in specs:
        if not getattr(b, "corners", ()) and b.box_id in ref:
            b = replace(b, corners=ref[b.box_id])
            filled.append(b.box_id)
        out.append(b)
    return out, filled


CORNERS_TAG = " | corners_json="      # db_server /db/box message 에서 꼭짓점 JSON 이 시작되는 표시 (records.py, develop PR 46)


def corners_from_message(specs, message: str) -> list:
    """/db/box 응답 message 뒤의 꼭짓점 JSON({box_id: [{x, y, z} × 4]}) 을 corners 가 빈 상자에 넣는다. 없거나 깨졌으면 그대로."""
    import json
    from dataclasses import replace
    if CORNERS_TAG not in (message or ""):
        return list(specs)
    try:
        data = json.loads(message.split(CORNERS_TAG, 1)[1])
    except ValueError:
        return list(specs)
    out = []
    for b in specs:
        cs = data.get(b.box_id) if isinstance(data, dict) else None
        if not getattr(b, "corners", ()) and isinstance(cs, list) and len(cs) == 4:
            try:
                b = replace(b, corners=tuple((float(c["x"]), float(c["y"]), float(c.get("z", 0.0))) for c in cs))
            except (KeyError, TypeError, ValueError, AttributeError):
                pass
        out.append(b)
    return out


def rect(cx: float, cy: float, half_x: float, half_y: float, yaw: float) -> list[Pt]:
    """가운데 · 반 크기 · 방향 → 꼭짓점 4개 (반시계)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * dx - s * dy, cy + s * dx + c * dy)
            for dx, dy in ((-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y))]


def box_region(pose: BoxPose, inner_mm: Sequence[float], margin_mm: float = 0.0) -> list[Pt]:
    """상자 놓는 자리 사각형 (mm, 여유 포함)."""
    L, W = inner_mm[0], inner_mm[1]
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    cx = pose.x * 1000.0 + c * L / 2.0 - s * W / 2.0
    cy = pose.y * 1000.0 + s * L / 2.0 + c * W / 2.0
    return rect(cx, cy, L / 2.0 + margin_mm, W / 2.0 + margin_mm, pose.yaw)


def overlap(p: Sequence[Pt], q: Sequence[Pt]) -> bool:
    """볼록 다각형 두 개가 겹치는지 (분리축 정리). 변이 딱 맞닿는 것은 안 겹침."""
    for poly in (p, q):
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            ax, ay = y1 - y2, x2 - x1                    # 변의 법선
            pa = [ax * x + ay * y for x, y in p]
            qa = [ax * x + ay * y for x, y in q]
            if max(pa) <= min(qa) + 1e-6 or max(qa) <= min(pa) + 1e-6:
                return False
    return True


def object_footprint(obj, info) -> list[Pt]:
    """인식 물체(SceneObj) + 상품 크기 → 작업대 위에서 차지하는 사각형 (mm)."""
    from .box_selector import measure_from_pose
    from .transforms import quat_from_yaw
    dims_m = obj.dims_m if obj.dims_m and min(obj.dims_m) > 0 else \
        (info.length_mm / 1000.0, info.width_mm / 1000.0, info.height_mm / 1000.0)
    L, W, _, yaw = measure_from_pose(dims_m, obj.quat or quat_from_yaw(obj.yaw_rad))
    return rect(obj.x_m * 1000.0, obj.y_m * 1000.0, L / 2.0, W / 2.0, yaw)


def check_table_layout(objects, products, regions: dict[str, list[Pt]], board=None) -> list[str]:
    """시작 시 작업대 배치 제약 검사. 반환: 문제 목록 (빈 목록 = 문제 없음).
    regions: {box_id: 상자 놓는 자리 사각형}. board: ((x_min, x_max), (y_min, y_max)) mm, None 이면 판 검사 안 함."""
    probs: list[str] = []
    feet = []
    for o in objects:
        info = products.get(o.product_id)
        if info is None:
            continue
        f = object_footprint(o, info)
        feet.append((o, f))
        if board is not None:
            (x0, x1), (y0, y1) = board
            if any(not (x0 <= x <= x1 and y0 <= y <= y1) for x, y in f):
                probs.append(f"{o.instance_id}({o.product_id}): 작업대 판 밖으로 나감")
        for bid, reg in regions.items():
            if overlap(f, reg):
                probs.append(f"{o.instance_id}({o.product_id}): 상자 놓는 자리({bid}) 안에 있음")
                break
    for i in range(len(feet)):
        for j in range(i + 1, len(feet)):
            if overlap(feet[i][1], feet[j][1]):
                probs.append(f"{feet[i][0].instance_id} 와 {feet[j][0].instance_id} 가 작업대에서 겹침")
    return probs
