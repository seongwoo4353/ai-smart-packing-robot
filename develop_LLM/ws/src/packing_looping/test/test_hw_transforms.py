"""transforms.py 시험: 두산 posx(ZYZ) ↔ 행렬, 손목 각도(A − C), ROS 쿼터니언 변환."""
import math

import numpy as np
import pytest

from packing_looping.hw.transforms import (fold_parallel_wrist, matrix_to_posx, pose_to_posx,
                                      posx_to_matrix, tool_down_posx, wrist_deg_of, wrap_deg)

# 작업대 평면도에서 펜던트로 실측한 BASE posx [확인됨]
MEASURED_HOME = [367.41, 3.06, 219.28, 140.70, 179.97, 141.21]
MEASURED_HOLE_1 = [275.26, 224.15, 34.16, 171.55, 179.87, 172.22]
MEASURED_HOLE_9 = [274.10, -73.52, 34.26, 48.58, 179.88, 49.72]


def test_wrap_and_fold():
    assert wrap_deg(190.0) == pytest.approx(-170.0)
    assert wrap_deg(-180.0) == pytest.approx(180.0)
    assert fold_parallel_wrist(135.0) == pytest.approx(-45.0)
    assert fold_parallel_wrist(-90.0) == pytest.approx(90.0)


@pytest.mark.parametrize('posx', [
    [400.0, -100.0, 200.0, 30.0, 120.0, -45.0],
    [100.0, 50.0, 300.0, -170.0, 45.0, 10.0],
])
def test_posx_matrix_round_trip(posx):
    back = matrix_to_posx(posx_to_matrix(posx))
    assert back == pytest.approx(posx, abs=1e-6)


def test_measured_wrist_angle_is_same_everywhere():
    """A, C 는 제각각이지만 A − C(손목 각도)는 모두 약 −0.6° (그리퍼 자세를 따로 안 바꿨음)."""
    for posx in (MEASURED_HOME, MEASURED_HOLE_1, MEASURED_HOLE_9):
        assert wrist_deg_of(posx) == pytest.approx(-0.6, abs=0.6)


def test_tool_down_posx_points_down_and_keeps_wrist():
    posx = tool_down_posx(500.0, -100.0, 120.0, 30.0)
    tool_z_axis = posx_to_matrix(posx)[:3, 2]
    assert tool_z_axis == pytest.approx([0.0, 0.0, -1.0], abs=1e-9)
    assert wrist_deg_of(posx) == pytest.approx(30.0)


def test_same_rotation_as_measured_posx():
    """정규화한 [x, y, z, A−C, 180, 0] 이 실측 posx 와 같은 회전인지."""
    normalized = tool_down_posx(*MEASURED_HOME[:3], wrist_deg_of(MEASURED_HOME))
    rot_a = posx_to_matrix(MEASURED_HOME)[:3, :3]
    rot_b = posx_to_matrix(normalized)[:3, :3]
    angle = math.degrees(math.acos(min(1.0, (np.trace(rot_a.T @ rot_b) - 1.0) / 2.0)))
    assert angle < 0.1


def test_pose_to_posx_from_planner_quaternion():
    """계획 파트 자세 → posx.

    계획 파트 tool_down_quat(yaw) = Rz(yaw) · Rx(180°) 의 쿼터니언은 (cos(yaw/2), sin(yaw/2), 0, 0).
    Rz(yaw) · Rx(180°) = Rz(yaw + 180°) · Ry(180°) 이므로 손목 각도(A − C)는 yaw + 180°.
    """
    yaw_deg = 30.0
    half = math.radians(yaw_deg) / 2.0
    quat_xyzw = (math.cos(half), math.sin(half), 0.0, 0.0)

    posx = pose_to_posx((0.5, -0.1, 0.2), quat_xyzw)

    assert posx[:3] == pytest.approx([500.0, -100.0, 200.0])
    assert abs(posx[4]) == pytest.approx(180.0)
    assert posx_to_matrix(posx)[:3, 2] == pytest.approx([0.0, 0.0, -1.0], abs=1e-9)
    assert wrist_deg_of(posx) == pytest.approx(wrap_deg(yaw_deg + 180.0))
