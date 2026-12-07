"""작업대 보기: 빈 작업대를 깊이로 확인 · 물건을 놓을 범위 그리기 (2026-12-01). ROS 없이 동작."""
from __future__ import annotations

import math

import numpy as np

OBJECT_MM = (8.0, 200.0)       # 작업면에서 이 높이 사이의 점을 물건으로 본다
TABLE_Y_MAX = 40.0             # 상자 자리(Y+)는 빼고 물건 자리만
BOARD_X, BOARD_Y_MIN = (200.0, 760.0), -320.0
MIN_OBJECT_POINTS = 300        # 물건으로 볼 점 수 [제안: 실물 확인]
MIN_TABLE_POINTS = 5000        # 이보다 적으면 가려졌거나 깊이가 안 나옴
REACH_MARGIN_MM = 10.0


def table_clear(points_mm, table_z_mm: float) -> tuple[bool | None, str]:
    """(비었음 True | 물건 있음 False | 판단 못 함 None, 설명)."""
    p = np.asarray(points_mm, dtype=float).reshape(-1, 3)
    p = p[(p[:, 0] > BOARD_X[0]) & (p[:, 0] < BOARD_X[1]) & (p[:, 1] > BOARD_Y_MIN) & (p[:, 1] < TABLE_Y_MAX)]
    h = p[:, 2] - table_z_mm
    objects = int(((h > OBJECT_MM[0]) & (h < OBJECT_MM[1])).sum())
    table = int((np.abs(h) <= OBJECT_MM[0]).sum())
    if objects >= MIN_OBJECT_POINTS:
        return False, f"깊이: 물체 있음 (점 {objects}개)"
    if table < MIN_TABLE_POINTS:
        return None, f"깊이: 작업면이 안 보임 (점 {table}개)"
    return True, f"깊이: 작업대 비어 있음 (물체 점 {objects}개)"


def reach_lines(intr, base_cam, table_z_mm: float, reach_min: float, reach_max: float, image_wh) -> list[np.ndarray]:
    """작업면 위 도달 범위(안쪽 · 바깥쪽 원)를 화면 점으로. 보이지 않는 부분은 뺀다."""
    out = []
    inv = np.linalg.inv(base_cam)
    for r in (reach_min, reach_max):
        a = np.radians(np.arange(-90.0, 90.1, 0.5))
        pts = np.column_stack([r * np.cos(a), r * np.sin(a), np.full(len(a), table_z_mm)])
        c = pts @ inv[:3, :3].T + inv[:3, 3]
        ok = c[:, 2] > 50
        u = intr.fx * c[ok, 0] / c[ok, 2] + intr.ppx
        v = intr.fy * c[ok, 1] / c[ok, 2] + intr.ppy
        inside = (u > -50) & (v > -50) & (u < image_wh[0] + 50) & (v < image_wh[1] + 50)
        if inside.sum() >= 2:
            out.append(np.column_stack([u[inside], v[inside]]).round().astype(int))
    return out


def reach_problem(x_mm: float, y_mm: float, reach_min: float, reach_max: float) -> str:
    """집을 자리가 범위 밖이면 이유, 아니면 빈 문자열."""
    d = math.hypot(x_mm, y_mm)
    if d > reach_max - REACH_MARGIN_MM:
        return f"너무 멂 ({d:.0f} mm > {reach_max - REACH_MARGIN_MM:.0f}) → 로봇 쪽으로 {d - reach_max + REACH_MARGIN_MM:.0f} mm 이상"
    if d < reach_min + REACH_MARGIN_MM:
        return f"너무 가까움 ({d:.0f} mm < {reach_min + REACH_MARGIN_MM:.0f})"
    return ""
