"""상품별 무게중심 좌표와 그리퍼를 놓을 위치 (2026-11-28 계획).

DB(MongoDB Product)에서 받는 값
  X, Y, Z    = length, width, height (mm, DB 필드). 원점 = 최소 모서리
  com_x/y/z  = 무게중심 좌표 (mm, 같은 X · Y · Z 축). 없으면 X/2, Y/2, Z/2 (속이 고르다고 봄)
  계획 안에서도 x = 긴 변(length) 축(local_dims)을 쓴다. width 가 더 긴 상품만 x · y 를 바꾼다 — ProductInfo.com_offset_local

계산 순서
  ① 상품 좌표계 무게중심  com = (com_x, com_y, com_z) 또는 (X/2, Y/2, Z/2)          center_of_mass_local
  ② 중심에서 벗어난 양    off = com − (X/2, Y/2, Z/2)                                com_offset_local
  ③ 그리퍼 수평 위치 (상품 좌표계, 중심 기준)                                         grip_offset_local
       쥐는 축(손가락이 닫히는 축) : 0   ← 평행 그리퍼는 닫히면서 물건을 가운데로 맞추므로 이 축으로는 옮길 수 없다
       다른 수평 축              : off 그 축 값, 단 손가락 폭 절반만큼 물건 끝 안쪽으로 제한
       → 무게중심을 지나는 수직선 위(또는 가장 가까운 곳)를 쥐어서, 들었을 때 기우는 회전력(모멘트)을 줄인다
  ④ 집을 때 TCP 위치 (선반 좌표계)  = 물체 중심 + R(물체 yaw) · ③                      pick_grip_point
     놓을 때 TCP 위치 (상자 좌표계)  = 놓일 자리 바닥 중심 + (상자 축으로 바꾼 ③)          place_grip_point_box
     TCP 높이는 이전과 같다: 윗면 − 쥐는 깊이 min(20, 0.6 × 높이)
  ④-2 쥐는 폭 = DB 크기에서 손가락이 닫히는 방향의 길이 (무게중심을 지나는 선 위, 상자형이라 어디서나 같음)
       벌림 폭 = 쥐는 폭 + 20 (최대 110) → 그만큼 열고 내려가 쥐는 폭까지 닫아서 잡는다 (grip_and_open_mm)
  ⑤ 남는 회전력 확인: 쥐는 축 방향 무게중심 어긋남 · 손가락 폭 제한으로 못 맞춘 양      residual_moment_arm_mm

한계 [확인 필요]
  - 인지가 물건 앞뒤(180° 회전)를 구별하지 못하면 off 의 부호가 바뀐다 → 인지가 방향(앞면)을 주거나, 대칭인 물건만 씀
  - 밀어서 세우기(tipped) · 밀어 놓기(push_down)는 쥐는 자세가 달라 지금은 중심을 쥔다 (off = 0)
"""
from __future__ import annotations

import math
from typing import Sequence

EPS = 1e-9


def center_of_mass_local(dims_mm: Sequence[float], com_mm: Sequence[float] | None = None) -> tuple[float, float, float]:
    """① 상품 좌표계 무게중심 (원점 = 최소 모서리). DB 값이 없거나 물건 밖이면 기하 중심 / 물건 안으로 자름."""
    X, Y, Z = (float(v) for v in dims_mm)
    if com_mm is None:
        return (X / 2.0, Y / 2.0, Z / 2.0)
    return tuple(min(max(float(c), 0.0), L) for c, L in zip(com_mm, (X, Y, Z)))


def com_offset_local(dims_mm: Sequence[float], com_mm: Sequence[float] | None = None) -> tuple[float, float, float]:
    """② 무게중심 − 기하 중심 (상품 좌표계, mm)."""
    c = center_of_mass_local(dims_mm, com_mm)
    return tuple(ci - L / 2.0 for ci, L in zip(c, dims_mm))


def grip_offset_local(dims_mm: Sequence[float], com_off: Sequence[float], grip_axis_local: int,
                      finger_width_mm: float) -> tuple[float, float]:
    """③ 그리퍼 TCP 수평 위치 − 기하 중심 (상품 좌표계 x, y, mm).
    grip_axis_local: 0 = 긴 변(x)을 쥠, 1 = 짧은 변(y)을 쥠. 그 밖(2 = 높이)은 (0, 0)."""
    if grip_axis_local not in (0, 1):
        return (0.0, 0.0)
    other = 1 - grip_axis_local
    lim = max(0.0, dims_mm[other] / 2.0 - finger_width_mm / 2.0)     # 손가락이 물건 끝을 넘지 않게
    off = [0.0, 0.0]
    off[other] = max(-lim, min(lim, float(com_off[other])))
    return (off[0], off[1])


def grip_and_open_mm(db_dims_mm: Sequence[float], grip_axis_local: int, open_margin_mm: float = 20.0,
                     max_open_mm: float = 110.0, grip_width_override_mm: float = 0.0) -> tuple[float, float]:
    """④-2 DB 크기 → (쥐는 폭, 벌림 폭) mm. grip_axis_local: 손가락이 닫히는 물건 로컬 축 (0 길이 · 1 너비 · 2 높이).
    grip_width_override_mm: 온톨로지 grip_width_mm (비정형 물건의 실제 쥐는 부분, 너비 축에만)."""
    w = float(db_dims_mm[grip_axis_local])
    if grip_axis_local == 1 and grip_width_override_mm > 0:
        w = float(grip_width_override_mm)
    return w, min(w + open_margin_mm, max_open_mm)


def residual_moment_arm_mm(com_off: Sequence[float], grip_off: Sequence[float]) -> float:
    """⑤ 들었을 때 무게중심과 쥔 점 사이 수평 거리 (mm). 클수록 물건이 기운다."""
    return math.hypot(com_off[0] - grip_off[0], com_off[1] - grip_off[1])


def rotate_xy(v: Sequence[float], yaw: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


def pick_grip_point(obj_xyz_m: Sequence[float], obj_yaw_rad: float, grip_off_local_mm: Sequence[float]
                    ) -> tuple[float, float, float]:
    """④ 집을 때 TCP 수평 위치 (선반 좌표계 m). z 는 물체 중심 높이 그대로 (TCP 높이는 따로 계산)."""
    dx, dy = rotate_xy(grip_off_local_mm, obj_yaw_rad)
    return (obj_xyz_m[0] + dx / 1000.0, obj_xyz_m[1] + dy / 1000.0, obj_xyz_m[2])


def local_to_box(v_local: Sequence[float], axes: Sequence[int]) -> tuple[float, float, float]:
    """상품 좌표계 벡터 → 상자 좌표계. axes[i] = 상자 축 i 방향에 놓인 상품 로컬 축 (bin_packing.Placement.axes)."""
    v3 = list(v_local) + [0.0] * (3 - len(v_local))
    return tuple(v3[axes[i]] for i in range(3))


def place_grip_point_box(pos_mm: Sequence[float], size_mm: Sequence[float], axes: Sequence[int],
                         grip_off_local_mm: Sequence[float]) -> tuple[float, float, float]:
    """④ 놓을 때 TCP 수평 위치 (상자 좌표계 mm): 놓일 자리 바닥 중심 + 상자 축으로 바꾼 그리퍼 오프셋."""
    o = local_to_box(grip_off_local_mm, axes)
    return (pos_mm[0] + size_mm[0] / 2.0 + o[0], pos_mm[1] + size_mm[1] / 2.0 + o[1], pos_mm[2])


def com_in_box(pos_mm: Sequence[float], size_mm: Sequence[float], axes: Sequence[int],
               com_off_local_mm: Sequence[float]) -> tuple[float, float, float]:
    """상자 안 무게중심 좌표 (상자 좌표계 mm): 놓일 자리 중심 + 상자 축으로 바꾼 무게중심 오프셋."""
    o = local_to_box(com_off_local_mm, axes)
    return tuple(pos_mm[i] + size_mm[i] / 2.0 + o[i] for i in range(3))
