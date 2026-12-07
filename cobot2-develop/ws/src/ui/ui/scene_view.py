"""UI 3D 화면 계산 (2026-11-29 통합). ROS 없이 시험할 수 있게 계산만 둔다.

1) /perception/scene JSON (형식: perception/perception/scene_msg.py) → 메타 · 점 바이트 · 사진 바이트
2) /plan/preview (PackingPlan) → 3D 값 (모두 BASE mm)
   - 상자: box_pose = 상자 안쪽 바닥 최소 꼭짓점 (m) + yaw, 크기 box_inner_mm
   - 물건마다 집는 자리(pick_pose), 놓는 자리(place_center_mm → BASE), 놓인 크기 · 방향
   - **개략 경로**: 집기 → 들기 → 상자 위 → 내려 놓기. 제어 실제 경로(거점 · 접근점)는 아님
     (2단계: 제어 /pack/path 로 실제 TCP 경유점 받기, 제안)
"""
from __future__ import annotations

import base64
import json
import math

CLEARANCE_MM = 80.0          # 개략 경로: 넘어갈 높이 위 여유 (계획 motion.transit_clearance_mm 와 같은 값)


# ---------------------------------------------------------------- 1) 인식 장면
def decode_scene(text: str) -> tuple[dict, bytes, bytes | None]:
    """→ (메타 dict, xyz float32 바이트 + rgb uint8 바이트, jpg 바이트 | None). 형식이 틀리면 ValueError."""
    d = json.loads(text)
    pts = d.get("points") or {}
    n = int(pts.get("n", 0))
    xyz = base64.b64decode(pts.get("xyz_b64", "") or b"")
    rgb = base64.b64decode(pts.get("rgb_b64", "") or b"")
    if len(xyz) != n * 12 or len(rgb) != n * 3:
        raise ValueError(f"점 바이트 수가 맞지 않음: n={n}, xyz={len(xyz)}, rgb={len(rgb)}")
    img = d.get("image") or {}
    jpg = base64.b64decode(img["jpg_b64"]) if img.get("jpg_b64") else None
    meta = {k: d.get(k) for k in ("version", "seq", "stamp", "source", "order_id", "table_z_mm", "objects")}
    meta.update({"n_points": n, "has_image": jpg is not None})
    return meta, xyz + rgb, jpg


# ---------------------------------------------------------------- 2) 적재 계획 3D
def _yaw_from_quat(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def box_frame(msg) -> dict:
    bp = msg.box_pose
    yaw = _yaw_from_quat(bp.orientation)
    return {"origin_mm": [bp.position.x * 1000.0, bp.position.y * 1000.0, bp.position.z * 1000.0],
            "yaw_deg": math.degrees(yaw), "inner_mm": [msg.box_inner_mm.x, msg.box_inner_mm.y, msg.box_inner_mm.z]}


def box_to_base(frame: dict, x: float, y: float, z: float) -> list[float]:
    ox, oy, oz = frame["origin_mm"]
    a = math.radians(frame["yaw_deg"])
    return [ox + math.cos(a) * x - math.sin(a) * y, oy + math.sin(a) * x + math.cos(a) * y, oz + z]


def rough_path(pick: list[float], pick_h: float, place_bottom: list[float], place_h: float,
               wall_top_z: float, clearance: float = CLEARANCE_MM) -> list[list[float]]:
    """집는 점(물건 가운데 높이) → 위로 → 상자 위 → 놓는 점(놓일 물건 가운데). 넘어갈 높이 = 상자 벽 · 물건 위 + 여유."""
    safe = max(wall_top_z, pick[2] + pick_h / 2.0, place_bottom[2] + place_h) + clearance
    place = [place_bottom[0], place_bottom[1], place_bottom[2] + place_h / 2.0]
    return [list(pick), [pick[0], pick[1], safe], [place[0], place[1], safe], place]


def plan_3d(msg) -> dict:
    frame = box_frame(msg)
    wall_top = frame["origin_mm"][2] + frame["inner_mm"][2]
    items = []
    for it in sorted(msg.items, key=lambda i: i.sequence):
        p, q = it.pick_pose.pose.position, it.pick_pose.pose.orientation
        has_pick = bool(it.pick_pose.header.frame_id) or any((p.x, p.y, p.z))
        s, c = it.placed_size_mm, it.place_center_mm
        size = [s.x, s.y, s.z]
        place_bottom = box_to_base(frame, c.x, c.y, c.z)
        pick = [p.x * 1000.0, p.y * 1000.0, p.z * 1000.0]
        # 작업대 위 크기: 놓인 크기를 그대로 쓰되 높이는 세워 넣기 전 모습을 모르므로 가장 작은 변 (개략)
        L, W, H = sorted(size, reverse=True)
        pick_h = H if not it.tipped else W
        items.append({
            "seq": int(it.sequence), "instance_id": it.instance_id, "product_id": it.product_id,
            "pick_mm": pick if has_pick else None, "pick_yaw_deg": math.degrees(_yaw_from_quat(q)) if has_pick else 0.0,
            "pick_size_mm": [L, W if not it.tipped else H, pick_h],
            "place_mm": place_bottom, "place_size_mm": size, "place_yaw_deg": frame["yaw_deg"],
            "path_mm": rough_path(pick, pick_h, place_bottom, s.z, wall_top) if has_pick else [],
        })
    return {"box": frame, "items": items, "path_kind": "rough"}
