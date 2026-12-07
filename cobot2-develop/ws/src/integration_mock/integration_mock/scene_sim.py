"""가짜 /perception/scene (카메라 없이 UI 3D 화면 시험용, 2026-11-29 통합).

형식은 perception/perception/scene_msg.py 와 같다 (JSON, BASE mm, xyz float32 · rgb uint8 base64).
물건마다 윗면 · 옆면, 그리고 작업대 판에서 점을 고르게 뽑는다. numpy 만 쓴다.
"""
from __future__ import annotations

import base64
import json
import math
import time

import numpy as np

CLASS_RGB = {"pepero_almond": (200, 60, 50), "peppero_almond": (200, 60, 50), "OREO_original": (40, 70, 160),
             "jelly_red": (220, 90, 140), "pie": (170, 120, 60)}
TABLE_RGB = (150, 150, 150)


def _box_points(cx, cy, z0, L, W, H, yaw_deg, spacing, rng):
    """상자 하나의 윗면 + 옆면 4개 점 (mm)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    faces = []
    nx, ny = max(2, int(L / spacing)), max(2, int(W / spacing))
    gx, gy = np.meshgrid(np.linspace(-L / 2, L / 2, nx), np.linspace(-W / 2, W / 2, ny))
    faces.append(np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, z0 + H)], 1))          # 윗면
    nz = max(2, int(H / spacing))
    for (a, b, along, n) in ((L / 2, None, W, ny), (-L / 2, None, W, ny), (None, W / 2, L, nx), (None, -W / 2, L, nx)):
        t, z = np.meshgrid(np.linspace(-along / 2, along / 2, n), np.linspace(z0, z0 + H, nz))
        xs = np.full(t.size, a) if a is not None else t.ravel()
        ys = t.ravel() if a is not None else np.full(t.size, b)
        faces.append(np.stack([xs, ys, z.ravel()], 1))
    p = np.concatenate(faces)
    p[:, :2] += rng.normal(0, 0.8, (len(p), 2))                                             # 센서 잡음 흉내
    x = cx + c * p[:, 0] - s * p[:, 1]
    y = cy + s * p[:, 0] + c * p[:, 1]
    return np.stack([x, y, p[:, 2]], 1)


def synthetic_scene(objects: list[dict], table_z_mm: float = 0.0, spacing: float = 6.0, seed: int = 0,
                    table_margin_mm: float = 120.0):
    """objects: [{"class_name", "center_mm": [x, y], "size_mm": [L, W, H], "yaw_deg"}] → (점 N×3, 색 N×3)."""
    rng = np.random.default_rng(seed)
    pts, rgb = [], []
    for o in objects:
        L, W, H = o["size_mm"]
        p = _box_points(o["center_mm"][0], o["center_mm"][1], table_z_mm, L, W, H, o.get("yaw_deg", 0.0), spacing, rng)
        pts.append(p)
        rgb.append(np.tile(CLASS_RGB.get(o.get("class_name", ""), (90, 160, 90)), (len(p), 1)))
    if objects:
        xs = [o["center_mm"][0] for o in objects]
        ys = [o["center_mm"][1] for o in objects]
        gx, gy = np.meshgrid(np.arange(min(xs) - table_margin_mm, max(xs) + table_margin_mm, spacing * 2),
                             np.arange(min(ys) - table_margin_mm, max(ys) + table_margin_mm, spacing * 2))
        table = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, table_z_mm)], 1)
        table[:, 2] += rng.normal(0, 0.6, len(table))
        pts.append(table)
        rgb.append(np.tile(TABLE_RGB, (len(table), 1)))
    if not pts:
        return np.zeros((0, 3)), np.zeros((0, 3), np.uint8)
    return np.concatenate(pts), np.concatenate(rgb).astype(np.uint8)


def encode_scene(points_mm, colors_rgb, objects, *, seq, table_z_mm, source="mock", order_id="", stamp=None) -> str:
    pts = np.asarray(points_mm, dtype="<f4").reshape(-1, 3)
    rgb = np.asarray(colors_rgb, dtype=np.uint8).reshape(-1, 3)
    return json.dumps({
        "version": 1, "seq": int(seq), "stamp": time.time() if stamp is None else float(stamp),
        "source": source, "order_id": order_id, "table_z_mm": float(table_z_mm), "objects": objects,
        "points": {"n": int(len(pts)), "xyz_b64": base64.b64encode(pts.tobytes()).decode(),
                   "rgb_b64": base64.b64encode(rgb.tobytes()).decode()},
        "image": None,
    }, ensure_ascii=False)


def scene_objects_from_seed(table_objects: list[dict], table_z_mm: float = 0.0) -> list[dict]:
    """seed.table_objects() (m, 쿼터니언) → 화면용 물건 목록 (mm, yaw)."""
    out = []
    for k, t in enumerate(table_objects, 1):
        qz, qw = t["quat"][2], t["quat"][3]
        L, W, H = (v * 1000.0 for v in t["dims_m"])
        out.append({"id": t["instance_id"], "label": f"{t['class_name']}({t['confidence']:.2f})",
                    "class_name": t["class_name"], "product_id": t["product_id"], "confidence": t["confidence"],
                    "accepted": True, "reason": "",
                    "center_mm": [t["position"][0] * 1000.0, t["position"][1] * 1000.0, table_z_mm],
                    "size_mm": [max(L, W), min(L, W), H], "yaw_deg": math.degrees(2 * math.atan2(qz, qw))})
    return out
