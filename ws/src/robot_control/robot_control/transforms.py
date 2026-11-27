"""좌표 · 자세 변환 (두산 posx 기준). ROS · DSR_ROBOT2 를 import 하지 않는다.

두산 posx = [x, y, z, A, B, C]
  - x, y, z : mm, BASE 좌표계
  - A, B, C : deg, ZYZ 오일러 각.  회전행렬 R = Rz(A) · Ry(B) · Rz(C)
  (두산 매뉴얼 posx 정의, 계획 파트 transforms.matrix_to_zyz_deg, 팀 test/common/geometry.py 와 같은 규약)

그리퍼가 아래를 볼 때 (B = 180°)
  Rz(A) · Ry(180°) · Rz(C) = Rz(A − C) · Ry(180°)  이므로 A 와 C 는 따로 의미가 없고 'A − C' 만 손목 회전이다.
  예) 작업대 실측값은 A, C 가 6° ~ 179° 로 제각각이지만 A − C 는 모두 약 −0.6° 로 같았다.
  그래서 이 패키지는 손목 각도 wrist = A − C 로 다루고, 명령은 [x, y, z, wrist, 180, 0] 으로 정규화한다.

ROS 메시지(계획 파트 PoseStamped)는 m · 쿼터니언(x, y, z, w) 이므로 pose_to_posx() 로 바꾼다.
"""
from __future__ import annotations

import math

import numpy as np

TOOL_DOWN_B_DEG = 180.0


# ---------------------------------------------------------------- 각도 정리
def wrap_deg(angle_deg: float) -> float:
    """각도를 (−180, 180] 범위로 접는다."""
    wrapped = math.fmod(angle_deg + 180.0, 360.0)
    if wrapped <= 0.0:
        wrapped += 360.0
    return wrapped - 180.0


def fold_parallel_wrist(angle_deg: float) -> float:
    """평행 그리퍼는 180° 돌려도 같은 선을 쥐므로 (−90, 90] 로 접어 손목 회전을 줄인다."""
    folded = wrap_deg(angle_deg)
    if folded > 90.0:
        folded -= 180.0
    elif folded <= -90.0:
        folded += 180.0
    return folded


# ---------------------------------------------------------------- 회전행렬 ↔ ZYZ
def _rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rot_y(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def zyz_to_matrix(a_deg: float, b_deg: float, c_deg: float) -> np.ndarray:
    """두산 ZYZ 오일러 → 3×3 회전행렬."""
    return _rot_z(a_deg) @ _rot_y(b_deg) @ _rot_z(c_deg)


def matrix_to_zyz(rot: np.ndarray) -> tuple[float, float, float]:
    """3×3 회전행렬 → 두산 ZYZ (A, B, C) deg.

    B 가 0° 나 180° 근처면 A 와 C 를 나눌 수 없으므로 A = 0 으로 두고 회전을 C 에 몰아준다.
    """
    sin_b = math.hypot(rot[2, 0], rot[2, 1])
    if sin_b > 1e-9:
        a = math.atan2(rot[1, 2], rot[0, 2])
        b = math.atan2(sin_b, rot[2, 2])
        c = math.atan2(rot[2, 1], -rot[2, 0])
    elif rot[2, 2] > 0:                       # B = 0°
        a, b, c = 0.0, 0.0, math.atan2(rot[1, 0], rot[0, 0])
    else:                                     # B = 180°
        a, b, c = 0.0, math.pi, math.atan2(rot[1, 0], rot[1, 1])
    return math.degrees(a), math.degrees(b), math.degrees(c)


# ---------------------------------------------------------------- posx ↔ 4×4 행렬
def posx_to_matrix(posx) -> np.ndarray:
    """posx [x, y, z, A, B, C] → 4×4 동차 행렬 (mm)."""
    x, y, z, a, b, c = (float(v) for v in posx[:6])
    mat = np.eye(4)
    mat[:3, :3] = zyz_to_matrix(a, b, c)
    mat[:3, 3] = [x, y, z]
    return mat


def matrix_to_posx(mat: np.ndarray) -> list[float]:
    """4×4 동차 행렬 (mm) → posx [x, y, z, A, B, C]."""
    a, b, c = matrix_to_zyz(mat[:3, :3])
    x, y, z = (float(v) for v in mat[:3, 3])
    return [x, y, z, a, b, c]


# ---------------------------------------------------------------- 그리퍼가 아래를 보는 자세
def tool_down_posx(x_mm: float, y_mm: float, z_mm: float, wrist_deg: float) -> list[float]:
    """그리퍼가 아래를 보는 posx. 손목 각도는 A 에 넣고 C 는 0 으로 둔다 (A − C = wrist)."""
    return [x_mm, y_mm, z_mm, fold_parallel_wrist(wrist_deg), TOOL_DOWN_B_DEG, 0.0]


def wrist_deg_of(posx) -> float:
    """그리퍼가 아래를 볼 때(B ≈ 180°)의 손목 각도 = A − C."""
    return wrap_deg(float(posx[3]) - float(posx[5]))


def is_tool_down(posx, tol_deg: float) -> bool:
    """posx 의 B 가 180° ± tol 안이면 그리퍼가 아래를 본다."""
    return abs(abs(wrap_deg(float(posx[4]))) - TOOL_DOWN_B_DEG) <= tol_deg


# ---------------------------------------------------------------- ROS 자세(m, 쿼터니언) → posx
def quat_to_matrix(quat_xyzw) -> np.ndarray:
    """쿼터니언 (x, y, z, w) → 3×3 회전행렬. ROS geometry_msgs 순서."""
    x, y, z, w = (float(v) for v in quat_xyzw)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose_to_posx(position_m, quat_xyzw) -> list[float]:
    """ROS 자세 (위치 m, 쿼터니언) → 두산 posx (mm, ZYZ deg).

    계획 파트 PackingItem 의 *_pose 를 바꿀 때 쓴다. 선반 좌표계 = BASE 라고 가정한다.
    """
    a, b, c = matrix_to_zyz(quat_to_matrix(quat_xyzw))
    x, y, z = (float(v) * 1000.0 for v in position_m)
    return [x, y, z, a, b, c]
