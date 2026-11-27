"""단계 목록(motion_steps)을 로봇 · 그리퍼로 실행한다.

robot 과 gripper 는 '같은 이름의 메서드를 가진 객체'면 된다 (DoosanRobot, 그리퍼 3종, 시험용 가짜).
그래서 이 파일도 DSR_ROBOT2 를 import 하지 않고 pytest 로 순서를 확인할 수 있다.
"""
from __future__ import annotations

from typing import Callable

from .gripper import grip_ok
from .motion_steps import (GRIPPER_GRIP, GRIPPER_OPEN, MOVE_HUB, MOVE_JOINT, MOVE_LINE,
                           PLACE_BY_CONTACT, Step, describe)
from .robot import MotionError


def execute_steps(steps: list[Step], robot, gripper, grip_tol_mm: float,
                  log: Callable[[str], None] = print) -> None:
    """위에서부터 차례로 실행. 실패하면 MotionError (어느 단계인지 stage 에 담김)."""
    for step in steps:
        log(describe(step))
        run_step(step, robot, gripper, grip_tol_mm, log)


def run_step(step: Step, robot, gripper, grip_tol_mm: float, log: Callable[[str], None]) -> None:
    if step.kind == MOVE_HUB:
        robot.move_joints_to(step.posx, step.label)
    elif step.kind == MOVE_JOINT:
        robot.move_joint_to(step.posx, step.label)
    elif step.kind == MOVE_LINE:
        robot.move_line_to(step.posx, step.vel_mm_s, step.label)
    elif step.kind == PLACE_BY_CONTACT:
        robot.lower_until_contact(step.posx, step.vel_mm_s, step.label)
    elif step.kind == GRIPPER_OPEN:
        gripper.open(step.width_mm)
    elif step.kind == GRIPPER_GRIP:
        grip_and_check(step, gripper, grip_tol_mm, log)
    else:
        raise ValueError(f'알 수 없는 단계 종류: {step.kind}')


def grip_and_check(step: Step, gripper, grip_tol_mm: float, log: Callable[[str], None]) -> None:
    """닫은 뒤 폭이 물건 짧은 변 ± 허용 오차면 잡힘. 폭을 못 읽는 모드는 확인을 건너뛴다."""
    measured = gripper.grip(step.width_mm, step.force_n)
    ok = grip_ok(measured, step.expect_mm, grip_tol_mm)
    if ok is None:
        log('  폭을 읽을 수 없는 그리퍼 모드 → 잡기 확인 생략')
        return
    log(f'  닫은 폭 {measured:.1f} mm (예상 {step.expect_mm:.0f} ± {grip_tol_mm:.0f})')
    if not ok:
        raise MotionError('GRASP_FAILED', step.label,
                          f'닫은 폭 {measured:.1f} mm, 예상 {step.expect_mm:.0f} mm')
