"""움직이기 전 안전 검사 + DSR_ROBOT2(ROS 2) 반환값 함정 처리.

이 파일은 DSR_ROBOT2 를 import 하지 않는다. 두산 함수(ikin, fkin)는 호출하는 쪽(7단계 robot.py)이
인자로 넘겨준다. 그래서 로봇 없이 가짜 함수로 pytest 를 할 수 있다.

검사 순서 (하나라도 걸리면 로봇을 움직이지 않는다)
  1) 작업 범위: x · y 범위, 베이스 축에서 수평 거리(reach)          → OUT_OF_REACH
     + 팔 높이 한도: 그 거리에서 손끝을 올릴 수 있는 높이 (reach.py)  → OUT_OF_REACH
  2) 손끝 높이: 작업면 + 여유 이상                                   → UNSAFE_POSE
  3) 그리퍼 방향: 아래를 보는지 (posx B ≈ 180°)                      → UNSAFE_POSE
  4) 그리퍼 벌림 폭 ≤ 최대                                           → GRIP_WIDTH_EXCEEDED
  5) 역기구학: ikin 으로 관절각을 구하고 fkin 으로 되돌려 같은지      → IK_FAILED  (로봇 연결 시)

DSR_ROBOT2(ROS 2) 반환값 함정 [확인됨: DSR_ROBOT2.py · 두산API 요약 문서]
  - 대부분의 설정·동작 함수: 성공 0, 실패 음수
  - check_force_condition: 조건 만족 0, 불만족·실패 −1  (DRL 의 True/False 와 반대)
  - get_current_posx: 성공 (posx, sol) 튜플, 실패 0
  - get_tool_force: 성공 float[6], 실패 −1
  - ikin: 관절각만 돌려주고 성공 여부가 없음 → fkin 으로 되돌려 비교해야 함
  - Modbus 함수: 서비스 예외 시 ret 미정의로 UnboundLocalError 가 날 수 있음 → 호출 쪽에서 try
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .reach import ArmModel, horizontal_distance_mm, max_tcp_z_mm
from .task import PickPlaceTask
from .transforms import is_tool_down, posx_to_matrix


class SafetyError(Exception):
    """안전 검사 실패. code 는 계획 파트 /pack result.reason_code 로 그대로 보낸다."""

    def __init__(self, code: str, stage: str, message: str):
        super().__init__(f'{code} [{stage}] {message}')
        self.code = code
        self.stage = stage


@dataclass(frozen=True)
class SafetyLimits:
    """robot.yaml 의 safety · table · gripper 값."""
    x_range_mm: tuple[float, float]
    y_range_mm: tuple[float, float]
    reach_min_mm: float
    reach_max_mm: float
    min_tcp_z_mm: float
    tool_down_tol_deg: float
    max_open_mm: float
    arm: ArmModel

    @classmethod
    def from_config(cls, cfg: dict) -> 'SafetyLimits':
        safety = cfg['safety']
        return cls(
            x_range_mm=tuple(float(v) for v in safety['x_mm']),
            y_range_mm=tuple(float(v) for v in safety['y_mm']),
            reach_min_mm=float(safety['reach_min_mm']),
            reach_max_mm=float(safety['reach_max_mm']),
            min_tcp_z_mm=float(cfg['table']['z_mm']) + float(safety['z_above_table_min_mm']),
            tool_down_tol_deg=float(safety['tool_down_tol_deg']),
            max_open_mm=float(cfg['gripper']['max_open_mm']),
            arm=ArmModel.from_config(cfg),
        )


# ---------------------------------------------------------------- 자세 1개 검사 (계산만)
def pose_problems(posx, limits: SafetyLimits, tip_offset_mm: float = 0.0, *,
                  tool_tilt_deg: float = 0.0) -> list[tuple[str, str]]:
    """posx 1개의 문제 목록 [(reason_code, 설명)]. 비어 있으면 통과.

    tip_offset_mm: TCP 명령 z − 실제 손끝 z. 작업대 충돌은 실제 손끝 높이로 본다
                   (쥐는 폭에 따라 RG2 손끝 길이가 TCP 와 달라서, grasp_geometry.tip_offset_mm)
    """
    x, y, z = (float(v) for v in posx[:3])
    problems = []
    if not limits.x_range_mm[0] <= x <= limits.x_range_mm[1]:
        problems.append(('OUT_OF_REACH', f'x {x:.1f} 가 범위 {limits.x_range_mm} 밖'))
    if not limits.y_range_mm[0] <= y <= limits.y_range_mm[1]:
        problems.append(('OUT_OF_REACH', f'y {y:.1f} 가 범위 {limits.y_range_mm} 밖'))
    reach = math.hypot(x, y)
    if not limits.reach_min_mm <= reach <= limits.reach_max_mm:
        reach_range = f'{limits.reach_min_mm:.0f} ~ {limits.reach_max_mm:.0f}'
        problems.append(('OUT_OF_REACH', f'수평 거리 {reach:.1f} 가 {reach_range} 밖'))
    arm = limits.arm
    z_top = max_tcp_z_mm(reach, arm)
    if tool_tilt_deg:
        tool_axis = posx_to_matrix(posx)[:3, 2]
        wrist_offset = arm.wrist_to_flange_mm + arm.tcp_length_mm
        wrist_x, wrist_y, wrist_z = np.array([x, y, z]) - wrist_offset * tool_axis
        z_top = z + max_tcp_z_mm(math.hypot(wrist_x, wrist_y), arm) + wrist_offset - wrist_z
    if z > z_top:
        problems.append(('OUT_OF_REACH',
                         f'z {z:.1f} > 이 거리({reach:.0f})의 팔 높이 한도 {z_top:.1f}'))
    tip_z = z - tip_offset_mm
    if tip_z < limits.min_tcp_z_mm:
        problems.append(('UNSAFE_POSE', f'손끝 z {tip_z:.1f} < 작업면 + 여유 {limits.min_tcp_z_mm:.1f}'))
    if tool_tilt_deg:
        angle = math.degrees(math.acos(max(-1.0, min(1.0, -posx_to_matrix(posx)[2, 2]))))
        if not 0.0 < tool_tilt_deg <= 30.0 or abs(angle - tool_tilt_deg) > 0.01:
            problems.append(('UNSAFE_POSE', f'그리퍼 기울기 {angle:.1f}°, 계획 {tool_tilt_deg:.1f}°'))
    elif not is_tool_down(posx, limits.tool_down_tol_deg):
        problems.append(('UNSAFE_POSE', f'그리퍼가 아래를 보지 않음 (B = {float(posx[4]):.1f})'))
    return problems


# ---------------------------------------------------------------- 물건 1개 분량 검사
def check_task(task: PickPlaceTask, limits: SafetyLimits) -> None:
    """6단계 자세와 벌림 폭을 모두 검사한다. 첫 문제에서 SafetyError."""
    widest = max(task.open_width_mm, task.place_open_mm)
    if widest > limits.max_open_mm:
        widths = f'벌림 {widest:.0f} > {limits.max_open_mm:.0f} mm'
        raise SafetyError('GRIP_WIDTH_EXCEEDED', 'pre_grasp', f'{task.item_id}: {widths}')
    for stage, posx in task.ordered_poses():
        problems = pose_problems(posx, limits, task.tip_offset_for(stage),
                                 tool_tilt_deg=task.tool_tilt_deg)
        if problems:
            code, detail = problems[0]
            raise SafetyError(code, stage, f'{task.item_id}: {detail}')


# ---------------------------------------------------------------- 역기구학 검사 (로봇 연결 시)
def ik_round_trip_ok(posx, ikin_fn: Callable, fkin_fn: Callable,
                     tol_mm: float = 1.0, tol_deg: float = 1.0) -> bool:
    """두산 ikin → fkin 으로 되돌려 원래 posx 와 같으면 실제로 갈 수 있는 자세.

    ikin_fn(posx) : 관절각 6개 (실패 시 −1 등 리스트가 아닌 값)
    fkin_fn(posj) : posx
    ROS 2 ikin 은 성공 여부를 따로 알려주지 않으므로 이렇게 확인한다.
    """
    posj = ikin_fn(posx)
    if not _is_six_numbers(posj):
        return False
    back = fkin_fn(posj)
    if not _is_six_numbers(back):
        return False
    return _same_pose(posx, back, tol_mm, tol_deg)


def check_task_ik(task: PickPlaceTask, ikin_fn: Callable, fkin_fn: Callable) -> None:
    """6단계 자세 모두 역기구학으로 갈 수 있는지. 첫 실패에서 SafetyError(IK_FAILED)."""
    for stage, posx in task.ordered_poses():
        if not ik_round_trip_ok(posx, ikin_fn, fkin_fn):
            raise SafetyError('IK_FAILED', stage, f'{task.item_id}: 역기구학으로 갈 수 없는 자세 {posx}')


def _is_six_numbers(value) -> bool:
    try:
        return len(value) >= 6 and all(isinstance(float(v), float) for v in list(value)[:6])
    except (TypeError, ValueError):
        return False


def _same_pose(posx_a, posx_b, tol_mm: float, tol_deg: float) -> bool:
    """위치 차이와 회전 차이(회전행렬 사이 각)가 허용 오차 안인지. 오일러 각을 직접 비교하지 않는다."""
    mat_a, mat_b = posx_to_matrix(posx_a), posx_to_matrix(posx_b)
    position_error = float(np.linalg.norm(mat_a[:3, 3] - mat_b[:3, 3]))
    relative = mat_a[:3, :3].T @ mat_b[:3, :3]
    cos_angle = max(-1.0, min(1.0, (np.trace(relative) - 1.0) / 2.0))
    angle_error = math.degrees(math.acos(cos_angle))
    return position_error <= tol_mm and angle_error <= tol_deg


# ---------------------------------------------------------------- DSR_ROBOT2 반환값 해석
def dsr_ok(ret) -> bool:
    """설정·동작 함수: 0 이면 성공."""
    return ret == 0


def force_condition_met(ret) -> bool:
    """check_force_condition: 0 이면 조건 만족 (DRL True/False 와 반대)."""
    return ret == 0


def posx_from_current(ret) -> list[float]:
    """get_current_posx(ref=DR_BASE) 반환값 → posx. 실패(0)면 RuntimeError."""
    if isinstance(ret, (tuple, list)) and len(ret) == 2 and _is_six_numbers(ret[0]):
        return [float(v) for v in ret[0]]
    raise RuntimeError(f'get_current_posx 실패: {ret!r}')
