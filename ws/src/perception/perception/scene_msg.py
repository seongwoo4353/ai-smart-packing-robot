"""/perception/scene 메시지 (2026-11-29 통합, UI 3D 화면용). ROS 없이 동작 (pytest).

형식: std_msgs/String (latched) JSON. 좌표는 BASE(= shelf) mm.
  {"version": 1, "seq": 3, "stamp": 1795.0, "source": "camera" | "mock",
   "order_id": "...", "table_z_mm": 34.8,
   "objects": [{"id", "label", "class_name", "product_id", "confidence", "accepted", "reason",
                "center_mm": [x, y, z_bottom], "size_mm": [긴 변, 짧은 변, 높이], "yaw_deg"}],
   "points":  {"n": N, "xyz_b64": float32 little-endian N×3 (mm), "rgb_b64": uint8 N×3},
   "image":   {"jpg_b64": "..."} | null}          # YOLO 마스크 · 잰 값을 그린 사진 (camera_scan.draw_scan)
UI(web_ui)는 이 JSON 을 받아 /api/scene (메타) · /api/scene/points (xyz 다음 rgb 바이트) · /api/scene/image 로 나눠 준다.
같은 형식을 integration_mock/scene_sim.py 도 만든다 (가짜 인지용).
"""
from __future__ import annotations

import base64
import json
import time

import numpy as np

MAX_POINTS = 40000           # 웹으로 보낼 점 수 상한 (약 600 KB)


def encode_scene(points_mm, colors_rgb, objects: list[dict], *, seq: int, table_z_mm: float,
                 source: str = "camera", order_id: str = "", image_jpg: bytes | None = None,
                 stamp: float | None = None) -> str:
    pts = np.asarray(points_mm, dtype="<f4").reshape(-1, 3)
    rgb = np.asarray(colors_rgb, dtype=np.uint8).reshape(-1, 3)
    if len(pts) != len(rgb):
        raise ValueError(f"점 {len(pts)} 개 / 색 {len(rgb)} 개")
    return json.dumps({
        "version": 1, "seq": int(seq), "stamp": time.time() if stamp is None else float(stamp),
        "source": source, "order_id": order_id, "table_z_mm": float(table_z_mm), "objects": objects,
        "points": {"n": int(len(pts)), "xyz_b64": base64.b64encode(pts.tobytes()).decode(),
                   "rgb_b64": base64.b64encode(rgb.tobytes()).decode()},
        "image": {"jpg_b64": base64.b64encode(image_jpg).decode()} if image_jpg else None,
    }, ensure_ascii=False)


def subsample(points, colors, max_points: int = MAX_POINTS, seed: int = 0):
    if len(points) <= max_points:
        return points, colors
    idx = np.random.default_rng(seed).choice(len(points), max_points, replace=False)
    idx.sort()
    return points[idx], colors[idx]


def colored_points(depth_mm: np.ndarray, color_bgr: np.ndarray, intr, tcp_posx, vcfg, step: int = 3,
                   z_range: tuple[float, float] = (-30.0, 300.0), max_points: int = MAX_POINTS):
    """깊이 + 컬러(같은 크기, aligned_depth_to_color) → BASE 점 (mm) 과 RGB 색.

    step 픽셀마다 하나씩, 작업면 높이 기준 z_range 안 점만 (바닥 · 먼 배경 제외)."""
    from robot_control.vision_refine import depth_to_base_points
    sparse = np.zeros_like(depth_mm)
    sparse[::step, ::step] = depth_mm[::step, ::step]
    v, u = np.nonzero(sparse > 0)                         # depth_to_base_points 와 같은 순서
    pts = depth_to_base_points(sparse, intr, tcp_posx, vcfg)
    rgb = color_bgr[v, u][:, ::-1]
    z0 = vcfg.table_z_mm
    keep = (pts[:, 2] > z0 + z_range[0]) & (pts[:, 2] < z0 + z_range[1])
    return subsample(pts[keep], rgb[keep], max_points)


def objects_from_scan(scan, table_z_mm: float, height_of=None) -> list[dict]:
    """camera_scan.ScanResult.objects → 화면용 목록 (통과 · 제외 모두). 못 잰 물건은 빠진다."""
    import re
    out = []
    for k, o in enumerate(scan.objects, 1):
        m = o.measurement
        if m is None:
            continue
        name = re.sub(r"\([0-9.]+\)\s*$", "", o.label).strip()
        conf = re.search(r"\(([0-9.]+)\)\s*$", o.label)
        height = float(m.top_z_mm) - table_z_mm
        out.append({"id": f"S{k:02d}", "label": o.label, "class_name": name, "product_id": name,
                    "confidence": float(conf.group(1)) if conf else 0.0, "accepted": bool(o.accepted),
                    "reason": o.reason, "center_mm": [float(m.center_mm[0]), float(m.center_mm[1]), table_z_mm],
                    "size_mm": [float(m.size_mm[0]), float(m.size_mm[1]), max(height, 1.0)],
                    "yaw_deg": float(m.yaw_deg)})
    return out


def jpg_bytes(image_bgr, quality: int = 80) -> bytes | None:
    try:
        import cv2
        ok, buf = cv2.imencode(".jpg", image_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        return buf.tobytes() if ok else None
    except Exception:
        return None
