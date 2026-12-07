"""손목 영상 → 지휘(Conductor)가 쓰는 BASE 검출 (설계 4장 observer_node, 그대로 불러 씀: robot_control 검출 · 측정).

to_pack_detections(dets, depth, intr, posx, vcfg, scfg)
  robot_control.camera_scan.Detection (마스크) → pack_core.world.track.Detection (x, y, yaw[rad], 바닥 높이 z, 이름, 점수, 크기)
  - 화면 가장자리에 걸린 물건은 뺀다 (중심 · 크기를 잘못 잼). 추적은 '안 보임'으로 다룬다
  - 점수 conf_min 아래 · 깊이 점 모자람은 뺀다 (notes 에 이유)
  posx 는 찍은 순간 자세 (PoseBuffer.at(영상 시각)).
t_base_cam(posx, tcp_to_camera) = T_base_tcp · T_tcp_cam
scene_objects · inventory: /perception/scene · /perception/inventory 에 넣을 값 (기존 perception 과 같은 모양)
"""
from __future__ import annotations

import math
from typing import Callable, Optional

import numpy as np

from pack_core.world.camera import Intrinsics
from pack_core.world.track import Detection


def t_base_cam(posx, tcp_to_camera: np.ndarray) -> np.ndarray:
    from robot_control.transforms import posx_to_matrix
    return posx_to_matrix(posx) @ np.asarray(tcp_to_camera, float)


def pack_intrinsics(ci, width: int, height: int) -> Intrinsics:
    """robot_control CameraIntrinsics (fx, fy, ppx, ppy) → pack_core Intrinsics."""
    return Intrinsics(float(ci.fx), float(ci.fy), float(ci.ppx), float(ci.ppy), int(width), int(height))


def to_pack_detections(dets, depth_mm: np.ndarray, ci, posx, vcfg, scfg,
                       dims_of: Optional[Callable[[str], Optional[tuple]]] = None) -> tuple[list[Detection], list[str]]:
    from robot_control.camera_scan import fully_visible, measure_detection
    from robot_control.vision_refine import VisionError

    out, notes = [], []
    for d in dets:
        if d.confidence < scfg.conf_min:
            notes.append(f"{d.class_name}({d.confidence:.2f}): 점수 낮음")
            continue
        if not fully_visible(d, depth_mm.shape, scfg.edge_margin_px):
            notes.append(f"{d.class_name}({d.confidence:.2f}): 화면 가장자리에 걸림 → 뺌")
            continue
        try:
            m = measure_detection(d, depth_mm, ci, posx, vcfg, scfg)
        except VisionError as e:
            notes.append(f"{d.class_name}: {e}")
            continue
        dims = dims_of(d.class_name) if dims_of else None
        if dims is None:
            dims = (float(m.size_mm[0]), float(m.size_mm[1]), max(1.0, float(m.top_z_mm) - vcfg.table_z_mm))
        bottom = float(m.top_z_mm) - vcfg.table_z_mm - float(dims[2])
        out.append(Detection(float(m.center_mm[0]), float(m.center_mm[1]), math.radians(m.yaw_deg),
                             max(0.0, bottom) if abs(bottom) < 8.0 else bottom, d.class_name, float(d.confidence),
                             tuple(float(v) for v in dims)))
    return out, notes


def scene_objects(dets: list[Detection], table_z: float) -> list[dict]:
    return [{"id": f"S{k:02d}", "label": f"{d.product}({d.score:.2f})", "class_name": d.product, "product_id": d.product,
             "confidence": float(d.score), "accepted": True, "reason": "",
             "center_mm": [float(d.x), float(d.y), float(table_z + d.z)],
             "size_mm": [float(v) for v in (d.dims or (0.0, 0.0, 0.0))], "yaw_deg": math.degrees(d.yaw)}
            for k, d in enumerate(dets, 1)]


def inventory(dets: list[Detection]) -> dict[str, int]:
    out: dict[str, int] = {}
    for d in dets:
        out[d.product] = out.get(d.product, 0) + 1
    return out
