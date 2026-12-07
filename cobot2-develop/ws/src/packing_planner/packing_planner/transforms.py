"""좌표 변환 유틸. ROS 의존성 없음.

쿼터니언 순서는 ROS와 같은 (x, y, z, w). 회전 합성은 Euler 각을 더하지 않고 쿼터니언/행렬로 한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

Quat = tuple[float, float, float, float]


@dataclass(frozen=True)
class Pose:
    position: tuple[float, float, float]   # m
    orientation: Quat                      # (x, y, z, w)


@dataclass(frozen=True)
class BoxPose:
    """선반 좌표계 기준 box_frame 원점(상자 내부 바닥 모서리)과 z축 회전.

    인지 파트의 상자 크기·위치 측정 또는 고정 지그 + 보정으로 확정한다.
    """
    x: float
    y: float
    z: float
    yaw: float  # rad


def quat_multiply(q1: Quat, q2: Quat) -> Quat:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)


def quat_from_yaw(yaw: float) -> Quat:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def yaw_from_quat(q: Quat) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def tool_down_quat(yaw: float) -> Quat:
    """툴 z축이 아래(-Z)를 향하고 툴 x축이 yaw 방향인 자세 = Rz(yaw)·Rx(pi)."""
    return quat_multiply(quat_from_yaw(yaw), (1.0, 0.0, 0.0, 0.0))


def normalize_grip_yaw(yaw: float) -> float:
    """평행 그리퍼는 180° 대칭이므로 (-90°, 90°] 로 접어 손목 회전을 줄인다."""
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    if yaw > math.pi / 2 + 1e-9:
        yaw -= math.pi
    elif yaw <= -math.pi / 2 + 1e-9:
        yaw += math.pi
    return yaw


def quat_to_matrix(q: Quat) -> np.ndarray:
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_zyz_deg(R: np.ndarray) -> tuple[float, float, float]:
    """R = Rz(A)·Ry(B)·Rz(C). Doosan posx의 (rx, ry, rz)가 이 ZYZ 오일러 각(deg)."""
    sb = math.hypot(R[2, 0], R[2, 1])
    if sb > 1e-9:
        A = math.atan2(R[1, 2], R[0, 2])
        B = math.atan2(sb, R[2, 2])
        C = math.atan2(R[2, 1], -R[2, 0])
    elif R[2, 2] > 0:      # B = 0
        A, B, C = 0.0, 0.0, math.atan2(R[1, 0], R[0, 0])
    else:                  # B = 180°
        A, B, C = 0.0, math.pi, math.atan2(R[1, 0], R[1, 1])
    return math.degrees(A), math.degrees(B), math.degrees(C)


def pose_to_posx(pose: Pose) -> list[float]:
    """[x,y,z(mm), A,B,C(deg)] ZYZ 형식. Doosan posx 와 같은 각도 표현.

    입력 Pose 가 선반 좌표계이면 제어 파트가 base_link 로 TF 변환한 뒤에 써야 한다.
    """
    x, y, z = pose.position
    a, b, c = matrix_to_zyz_deg(quat_to_matrix(pose.orientation))
    return [x * 1000.0, y * 1000.0, z * 1000.0, a, b, c]


def box_to_shelf(box_pose: BoxPose, p_box_mm: tuple[float, float, float]) -> tuple[float, float, float]:
    """box_frame 좌표(mm) -> 선반 좌표계(m). ^shelf T_box · p"""
    c, s = math.cos(box_pose.yaw), math.sin(box_pose.yaw)
    x, y, z = (v / 1000.0 for v in p_box_mm)
    return (box_pose.x + c * x - s * y, box_pose.y + s * x + c * y, box_pose.z + z)
