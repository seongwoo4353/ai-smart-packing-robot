"""상자 보기 (2026-11-30, 시험용): 놓을 자리의 깊이가 물건 높이만큼 올라왔는지. ROS 없이 동작.

계획 /plan/preview 의 놓을 자리(상자 좌표계 최소 모서리 + 크기) → BASE 점 중 그 자리 안쪽 점의 높이를 본다.
YOLO 대신 깊이를 쓰는 이유: 상자 벽 · 다른 물건에 일부 가려져도 판단할 수 있다.
"""
from __future__ import annotations

import math

import numpy as np

MIN_POINTS = 100        # 이보다 적으면 판단 못 함 [확인 필요: 실물]
SHRINK = 0.7            # 놓을 자리 가운데 70% 만 본다 (놓을 때 몇 mm 틀어짐)
MIN_RATIO = 0.5         # 자리 안 점의 절반 이상이 물건 높이 절반 위에 있으면 있음


def box_points(points_mm, origin_mm, yaw_rad: float) -> np.ndarray:
    """BASE 점 → 상자 좌표계 점 (mm)."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    d = np.asarray(points_mm, dtype=float).reshape(-1, 3) - np.asarray(origin_mm, dtype=float)
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], axis=1)


def check_placed(points_mm, origin_mm, yaw_rad: float, min_corner_mm, size_mm) -> tuple[bool | None, str]:
    """(있음 True | 없음 False | 판단 못 함 None, 설명)."""
    p = box_points(points_mm, origin_mm, yaw_rad)
    x0, y0, z0 = (float(v) for v in min_corner_mm)
    sx, sy, sz = (float(v) for v in size_mm)
    mx, my = sx * (1 - SHRINK) / 2, sy * (1 - SHRINK) / 2
    inside = p[(p[:, 0] > x0 + mx) & (p[:, 0] < x0 + sx - mx) & (p[:, 1] > y0 + my) & (p[:, 1] < y0 + sy - my)]
    if len(inside) < MIN_POINTS:
        return None, f"놓을 자리에 깊이 점 {len(inside)}개 (< {MIN_POINTS}) → 상자 관찰 자세 확인"
    ratio = float(np.mean(inside[:, 2] > z0 + sz * 0.5))
    top = float(np.median(inside[:, 2]))
    return ratio >= MIN_RATIO, f"자리 높이 {top:.0f} mm (물건 윗면 예상 {z0 + sz:.0f}), 물건 높이 점 {ratio:.0%}"


CELL_MM = 5.0
FLAT_DEG, FLAT_MM = 8.0, 10.0      # 평평하다고 보는 윗면 기울기 · 높이 차 [제안: 실물 확인]


def box_grid(points_mm, origin_mm, yaw_rad: float, inner_mm, cell_mm: float = CELL_MM) -> np.ndarray:
    """상자 바닥을 cell_mm 칸으로 나눈 높이 지도 (칸마다 점 높이의 중앙값, 점이 없으면 NaN). 축: [x 칸, y 칸]."""
    p = box_points(points_mm, origin_mm, yaw_rad)
    nx, ny = (int(math.ceil(float(v) / cell_mm)) for v in inner_mm[:2])
    out = np.full((nx, ny), np.nan)
    k = np.floor(p[:, :2] / cell_mm).astype(int)
    ok = (k[:, 0] >= 0) & (k[:, 0] < nx) & (k[:, 1] >= 0) & (k[:, 1] < ny) & (p[:, 2] > -20) & (p[:, 2] < float(inner_mm[2]) + 60)
    flat = k[ok, 0] * ny + k[ok, 1]
    z = p[ok, 2]
    order = np.argsort(flat, kind="stable")
    flat, z = flat[order], z[order]
    cells, start = np.unique(flat, return_index=True)
    for c, zs in zip(cells, np.split(z, start[1:])):
        out[c // ny, c % ny] = np.median(zs)
    return out


def flat_check(points_mm, origin_mm, yaw_rad: float, min_corner_mm, size_mm) -> tuple[bool | None, dict]:
    """놓인 물건이 x · y · z 중 한 방향으로 평평한지: 윗면 기울기가 작고 높이가 물건의 세 변 중 하나와 맞음. 못 보면 None."""
    p = box_points(points_mm, origin_mm, yaw_rad)
    x0, y0, z0 = (float(v) for v in min_corner_mm)
    sx, sy, sz = (float(v) for v in size_mm)
    mx, my = sx * (1 - SHRINK) / 2, sy * (1 - SHRINK) / 2
    q = p[(p[:, 0] > x0 + mx) & (p[:, 0] < x0 + sx - mx) & (p[:, 1] > y0 + my) & (p[:, 1] < y0 + sy - my)]
    q = q[q[:, 2] > z0 + min(sx, sy, sz) * 0.3] if len(q) else q
    if len(q) < MIN_POINTS:
        return None, {"points": int(len(q))}
    a = np.column_stack([q[:, 0] - q[:, 0].mean(), q[:, 1] - q[:, 1].mean(), np.ones(len(q))])
    keep = np.ones(len(q), dtype=bool)
    for _ in range(3):                                    # 튀는 점을 빼고 평면 맞춤
        coef = np.linalg.lstsq(a[keep], q[keep, 2], rcond=None)[0]
        err = np.abs(a @ coef - q[:, 2])
        keep = err <= max(3.0, 2.5 * float(np.median(err)))
        if keep.sum() < MIN_POINTS // 2:
            return None, {"points": int(keep.sum())}
    tilt = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
    height = float(coef[2]) - z0
    near = min(abs(height - d) for d in (sx, sy, sz))
    return bool(tilt <= FLAT_DEG and near <= FLAT_MM), {"tilt_deg": round(tilt, 1), "height_mm": round(height, 1),
                                                        "height_error_mm": round(near, 1), "points": int(len(q))}
