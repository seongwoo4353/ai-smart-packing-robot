"""상자 찾기용 깊이 프레임 (docs/2026-12-03-상자찾기-설계.md C-1): 깊이 영상 → BASE 점."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DepthFrame:
    t: float
    speed: float                 # 카메라 속도 mm/s (정지 프레임 판정)
    depth_mm: np.ndarray         # (H, W) 광축 거리 mm, 0 · NaN = 깊이 없음
    T_base_cam: np.ndarray       # 4×4
    intr: object                 # world.camera.Intrinsics (fx fy cx cy)
    z_add_mm: float = 0.0        # 잰 점 높이에 더함 = vision.z_correction_mm (물건 인식과 같은 보정, 12-03)


def depth_points(f: DepthFrame, roi_xy: tuple[float, float, float, float], stride: int = 2,
                 min_depth_mm: float = 0.0) -> np.ndarray:
    """깊이 > min_depth_mm 픽셀을 stride 간격으로 BASE 점 (N, 3). BASE xy 가 roi (x0, x1, y0, y1) 밖이면 뺌.
    min_depth_mm: 카메라 바로 앞 (그리퍼 손가락) 을 버림."""
    d = np.asarray(f.depth_mm, float)[::stride, ::stride]
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    u, v = u.ravel() * stride, v.ravel() * stride
    z = d.ravel()
    ok = np.isfinite(z) & (z > max(0.0, float(min_depth_mm)))
    u, v, z = u[ok], v[ok], z[ok]
    k = f.intr
    pc = np.column_stack([(u - k.cx) / k.fx * z, (v - k.cy) / k.fy * z, z])
    T = np.asarray(f.T_base_cam, float)
    pb = pc @ T[:3, :3].T + T[:3, 3]
    if f.z_add_mm:
        pb[:, 2] += float(f.z_add_mm)
    x0, x1, y0, y1 = roi_xy
    m = (pb[:, 0] >= x0) & (pb[:, 0] <= x1) & (pb[:, 1] >= y0) & (pb[:, 1] <= y1)
    return pb[m]
