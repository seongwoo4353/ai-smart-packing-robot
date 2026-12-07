"""눕힌 다이제·초코비의 감독 파지, 들어 올리기, 작업대 놓기 경로."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .dsr_safe import SafetyError, SafetyLimits, check_task, pose_problems
from .grasp_geometry import GraspConfig, tip_offset_mm
from .motion_steps import (GRASP, GRIPPER_GRIP, GRIPPER_OPEN, LIFT, MOVE_LINE, PLACE,
                           PRE_GRASP, RETREAT, MotionConfig, Step)
from .task import ItemSpec, PickPlaceTask
from .transforms import matrix_to_posx, posx_to_matrix, zyz_to_matrix
from .vision_refine import RefineResult

RELEASE_GAP_MM = 10.0
APPROACH_RISE_MM = 65.0
TIP_LENGTH_ALLOWANCE_MM = 14.0  # 기본값: 설정 206 mm, 현장 자 측정 상한 220 mm. robot.yaml 값이 우선
TABLE_Z_TOL_MM = 5.0


def _tilt(posx, angle_deg):
    matrix = posx_to_matrix(posx)
    matrix[:3, :3] = matrix[:3, :3] @ zyz_to_matrix(0.0, angle_deg, 0.0)
    return matrix_to_posx(matrix)


def _raise_along_tool(posx, dz):
    axis = posx_to_matrix(posx)[:3, 2]
    position = np.asarray(posx[:3]) + axis * (dz / axis[2])
    return [*position.tolist(), *posx[3:]]


def tip_length_allowance_mm(cfg: dict) -> float:
    """실제 손끝이 설정(206)보다 길 수 있는 만큼. 아래 손가락 · 작업대 안전 검사에 더한다."""
    return float(cfg['gripper'].get('tip_length_allowance_mm', TIP_LENGTH_ALLOWANCE_MM))


def plan_lying_table_trial(task: PickPlaceTask, item: ItemSpec, near: RefineResult,
                           cfg: dict, tilt_deg: float, depth: float, width: float,
                           side_xy: tuple[float, float], force_n: float | None) -> PickPlaceTask:
    grasp_cfg = GraspConfig.from_config(cfg)
    motion = MotionConfig.from_config(cfg)
    close_target = width - motion.squeeze_for(task.product_id)
    theta = math.radians(tilt_deg)
    widest = max(task.open_width_mm, task.place_open_mm)
    # 두 손끝 중 낮은 쪽을 벌림부터 닫힘까지 검사한다. 손끝 원호의 최대점도 포함한다.
    extremum = grasp_cfg.finger_pivot_gap_mm + 2 * grasp_cfg.finger_link_radius_mm * math.sin(theta)
    widths = (close_target, widest, min(widest, max(close_target, extremum)))
    envelope = max(tip_offset_mm(gap, grasp_cfg) * math.cos(theta)
                   + (gap / 2 + grasp_cfg.finger_thickness_mm) * math.sin(theta)
                   for gap in widths)
    envelope += tip_length_allowance_mm(cfg) + TABLE_Z_TOL_MM

    upright = _tilt(task.poses['grasp'], -task.tool_tilt_deg)
    grasp = _tilt(upright, tilt_deg)
    tool_axis = posx_to_matrix(grasp)[:3, 2]
    top_z = near.top_z_mm
    center_z = (top_z + grasp_cfg.table_z_mm) / 2
    contact_z = top_z - depth
    contact = np.array([item.center_mm[0] + side_xy[0], item.center_mm[1] + side_xy[1], center_z])
    # 손끝의 높이가 바뀌어도 열린 두 손가락 사이의 중심은 물건 단면을 지나야 한다.
    contact += tool_axis * ((contact_z - center_z) / tool_axis[2])
    grasp[:3] = (contact - tool_axis * tip_offset_mm(width, grasp_cfg)).tolist()

    rise = max(APPROACH_RISE_MM, top_z + envelope + 20.0 - grasp[2])
    high = _raise_along_tool(grasp, rise)
    place = _raise_along_tool(grasp, RELEASE_GAP_MM)
    poses = {'pre_grasp': high, 'grasp': grasp, 'lift': high, 'pre_place': high,
             'place': place, 'retreat': high}
    planned = replace(task, poses=poses, grip_width_mm=width, tip_offset_mm=envelope,
                      pick_tip_offset_mm=envelope, tool_tilt_deg=tilt_deg,
                      grip_force_n=task.grip_force_n if force_n is None else force_n)
    check_task(planned, SafetyLimits.from_config(cfg))
    return planned


def lying_table_steps(task: PickPlaceTask, motion: MotionConfig) -> list[Step]:
    """틸트는 상공에서만 바꾸고, 잡은 경로를 따라 놓기 높이보다 위에서 연다."""
    high, grasp, place = (task.poses[name] for name in ('pre_grasp', 'grasp', 'place'))
    upright = _tilt(high, -task.tool_tilt_deg)
    slow = motion.slow_vel_mm_s
    steps = [Step('물건 위 접근점', MOVE_LINE, tuple(upright), slow, stage=PRE_GRASP)]
    if task.tool_tilt_deg:
        steps.append(Step('상공에서 그리퍼 기울이기', MOVE_LINE, tuple(high), slow, stage=PRE_GRASP))
    steps.extend([
        Step('잡는 높이로 접근', MOVE_LINE, tuple(grasp), slow, stage=GRASP),
        Step('잡기 · 폭 확인', GRIPPER_GRIP, width_mm=task.grip_width_mm - motion.squeeze_for(task.product_id),
             force_n=task.grip_force_n, expect_mm=task.grip_width_mm, stage=GRASP),
        Step('파지 확인 높이까지 들기', MOVE_LINE, tuple(high), slow, stage=LIFT),
        Step('놓기 높이까지 접근', MOVE_LINE, tuple(place), slow, stage=PLACE),
        Step('그리퍼 열기', GRIPPER_OPEN, width_mm=task.place_open_mm, stage=PLACE),
        Step('같은 경로로 빠지기', MOVE_LINE, tuple(high), slow, stage=RETREAT),
    ])
    if task.tool_tilt_deg:
        steps.append(Step('상공에서 수직 복귀', MOVE_LINE, tuple(upright), slow, stage=RETREAT))
    return steps


def check_lying_approach(task: PickPlaceTask, robot, limits: SafetyLimits) -> None:
    """기울이는 구간과 낮은 직선 경로의 중간점도 하강 전에 검사한다."""
    high = task.poses['pre_grasp']
    grasp = task.poses['grasp']
    sol = robot.current_solution_space()
    tilt = task.tool_tilt_deg
    samples = [(_tilt(high, angle - tilt), angle) for angle in range(0, math.ceil(tilt), 5)]
    for fraction in (0.25, 0.5, 0.75):
        xyz = [p + (q - p) * fraction for p, q in zip(high[:3], grasp[:3])]
        samples.append(([*xyz, *grasp[3:]], tilt))
    for posx, angle in samples:
        problems = pose_problems(posx, limits, task.tip_offset_mm, tool_tilt_deg=angle)
        if problems:
            code, detail = problems[0]
            raise SafetyError(code, PRE_GRASP, f'{task.item_id}: {detail}')
        if not robot.ik_ok_for_solution(posx, sol):
            raise SafetyError('IK_FAILED', PRE_GRASP, f'{task.item_id}: 경로 중간점 {posx}')
