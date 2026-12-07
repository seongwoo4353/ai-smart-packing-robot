"""깊이 영상 → BASE 포인트클라우드 (화면용). 계산은 hw.vision_refine.depth_to_base_points 와 같은 식
(Hand-Eye · z 보정 포함) → 화면의 점 = 노드가 물건을 잰 점과 같은 좌표.

payload (JSON): {t, n, table_z, tcp:[x,y,z], labels:[{name, conf, ok}], data: base64}
  data = n × (x int16 mm, y int16, z int16, r u8, g u8, b u8, label i8) = 10 byte 씩, little endian. label −1 = 검출 밖.
"""
from __future__ import annotations

import base64

import numpy as np

REC = np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("r", "u1"), ("g", "u1"), ("b", "u1"), ("l", "i1")])


def scene_cloud(depth_mm: np.ndarray, bgr: np.ndarray, intr, posx, vcfg, raw: list | None = None,
                stride: int = 4, max_points: int = 8000, z_band: tuple = (-40.0, 400.0)):
    """줄인 픽셀(stride)만 → BASE 점 · 색 · 검출 번호. 작업대 높이 기준 z_band 밖(바닥 아래 · 너무 높음)은 뺀다."""
    from ..hw.vision_refine import depth_to_base_points
    d = np.asarray(depth_mm, float)
    sub = np.zeros_like(d)
    sub[::stride, ::stride] = d[::stride, ::stride]
    v, u = np.nonzero(sub > 0)
    if len(v) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3), np.uint8), np.zeros(0, np.int8)
    pts = depth_to_base_points(sub, intr, posx, vcfg)           # np.nonzero 순서 = (v, u) 순서
    col = bgr[v, u][:, ::-1] if bgr is not None and bgr.shape[:2] == d.shape[:2] else np.full((len(v), 3), 180)
    lab = np.full(len(v), -1, np.int8)
    for i, det in enumerate(raw or []):
        m = getattr(det, "mask", None)
        if m is not None and m.shape[:2] == d.shape[:2]:
            lab[m[v, u].astype(bool)] = min(i, 127)
    z0 = vcfg.table_z_mm
    keep = (pts[:, 2] > z0 + z_band[0]) & (pts[:, 2] < z0 + z_band[1])
    pts, col, lab = pts[keep], col[keep], lab[keep]
    if len(pts) > max_points:                                     # 검출 점은 남기고 나머지를 고르게 줄임
        obj = np.nonzero(lab >= 0)[0]
        rest = np.nonzero(lab < 0)[0]
        k = max(0, max_points - len(obj))
        rest = rest[np.linspace(0, len(rest) - 1, k).astype(int)] if k and len(rest) else rest[:0]
        idx = np.sort(np.r_[obj[:max_points], rest])
        pts, col, lab = pts[idx], col[idx], lab[idx]
    return pts, np.asarray(col, np.uint8), lab


def pack(t: float, pts, col, lab, labels: list[dict], table_z: float, tcp) -> dict:
    a = np.zeros(len(pts), REC)
    p = np.clip(np.round(pts), -32768, 32767).astype("<i2") if len(pts) else np.zeros((0, 3), "<i2")
    if len(pts):
        a["x"], a["y"], a["z"] = p[:, 0], p[:, 1], p[:, 2]
        a["r"], a["g"], a["b"] = col[:, 0], col[:, 1], col[:, 2]
        a["l"] = lab
    return {"t": round(float(t), 3), "n": int(len(pts)), "table_z": float(table_z),
            "tcp": [round(float(v), 1) for v in (tcp or [0, 0, 0])[:3]], "labels": labels,
            "data": base64.b64encode(a.tobytes()).decode("ascii")}


def unpack(payload: dict) -> np.ndarray:
    return np.frombuffer(base64.b64decode(payload["data"]), REC)
