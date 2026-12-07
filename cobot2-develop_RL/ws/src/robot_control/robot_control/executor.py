"""단계 목록(motion_steps)을 로봇 · 그리퍼로 실행한다.

robot 과 gripper 는 '같은 이름의 메서드를 가진 객체'면 된다 (DoosanRobot, 그리퍼 3종, 시험용 가짜).
그래서 이 파일도 DSR_ROBOT2 를 import 하지 않고 pytest 로 순서를 확인할 수 있다.
"""
from __future__ import annotations

from typing import Callable

from .gripper import grip_ok
from .motion_steps import (GRIPPER_GRIP, GRIPPER_OPEN, MOVE_HUB, MOVE_JOINT, MOVE_LINE,
                           PLACE_BY_CONTACT, PUSH_BY_CONTACT, Step, describe)
from .robot import MotionError


def execute_steps(steps: list[Step], robot, gripper, grip_tol_mm: float,
                  log: Callable[[str], None] = print,
                  on_step: Callable[[Step], None] | None = None) -> None:
    """위에서부터 차례로 실행. 실패하면 MotionError (어느 단계인지 stage 에 담김).

    on_step: 각 단계를 실행하기 직전에 부름 (/pack 서버의 진행 보고 · 취소 확인 · 시간 확인).
             여기서 예외를 내면 그 단계는 실행하지 않고 멈춘다.
    """
    for step in steps:
        if on_step is not None:
            on_step(step)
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
    elif step.kind == PUSH_BY_CONTACT:
        robot.push_until_contact(step.posx, step.push, step.vel_mm_s, step.label)
    elif step.kind == GRIPPER_OPEN:
        gripper.open(step.width_mm)
    elif step.kind == GRIPPER_GRIP:
        grip_and_check(step, gripper, grip_tol_mm, log)
    else:
        raise ValueError(f'알 수 없는 단계 종류: {step.kind}')


def grip_and_check(step: Step, gripper, grip_tol_mm: float, log: Callable[[str], None]) -> None:
    """닫은 뒤 폭이 물건 짧은 변 ± 허용 오차면 잡힘. 폭을 못 읽는 모드는 확인을 건너뛴다."""
    measured = gripper.grip(step.width_mm, step.force_n)
    require_grip_detected(step, gripper, log)
    ok = grip_ok(measured, step.expect_mm, grip_tol_mm)
    if ok is None:
        log('  폭을 읽을 수 없는 그리퍼 모드 → 잡기 확인 생략')
        return
    log(f'  닫은 폭 {measured:.1f} mm (예상 {step.expect_mm:.0f} ± {grip_tol_mm:.0f})')
    if not ok:
        if not getattr(gripper, 'check_strict', True):
            log('  ⚠ 폭이 예상과 다름 → grip_check_mode=warn 이라 계속 진행 '
                '(폭 0 이면 빈손이거나 폭 읽기 실패)')
            return
        raise MotionError('GRASP_FAILED', step.label,
                          f'닫은 폭 {measured:.1f} mm, 예상 {step.expect_mm:.0f} mm')


def require_grip_detected(step: Step, gripper, log: Callable[[str], None]) -> None:
    """RG2 '잡힘' 비트가 꺼져 있으면 GRASP_FAILED (grip_check_mode 와 상관없이).

    빈손으로 놓기 단계까지 가면 닫힌 손가락이 물건 위로 내려와 깔고 뭉갠다 (12-03 실물, 작업대 제자리 놓기).
    잡힘을 읽지 못하는 그리퍼 · 설정이면 (None) 판단하지 않는다.
    """
    read_gripped = getattr(gripper, 'gripped', None)
    detected = read_gripped() if read_gripped is not None else None
    if detected is None:
        return
    log(f'  RG2 잡힘 신호: {"켜짐" if detected else "꺼짐"}')
    if not detected:
        raise MotionError('GRASP_FAILED', step.label, 'RG2 잡힘 신호 꺼짐 (빈손) → 들지 않고 멈춤')
