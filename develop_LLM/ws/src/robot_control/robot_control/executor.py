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
    """닫은 뒤 잡혔는지 확인한다. 두 가지를 본다.

    1. 빈손 확인 (먼저): RG2 상태 '잡힘 감지' 비트. 쥐는 목표 폭이 물건 폭 − 2 mm 라 빈손이어도 손가락이
       목표 폭(물건 폭 − 2)에서 멈추므로, 폭만으로는 빈손을 거의 못 가른다 (2 mm 차이 < 허용 오차 8).
       → 힘이 걸려 멈췄는지(잡힘 비트)가 빈손을 가르는 기준. grip_detect_mode: strict(실패) | warn | off
    2. 폭 확인: 닫힌 폭이 물건 짧은 변 ± 허용 오차인지 (다른 물건 · 비스듬히 잡힘). grip_check_mode: strict | warn
    둘 다 못 읽는 그리퍼 모드(virtual · digital)는 확인을 건너뛴다.
    """
    measured = gripper.grip(step.width_mm, step.force_n)
    detect_mode = getattr(gripper, 'detect_mode', 'strict')
    reader = getattr(gripper, 'grip_detected', None)
    detected = reader() if callable(reader) and detect_mode != 'off' else None
    if detected is not None:
        log(f"  잡힘 감지 {'예' if detected else '아니오 (빈손)'}")
    if detected is False:
        if detect_mode == 'warn':
            log('  ⚠ 잡힘 감지 안 됨 → grip_detect_mode=warn 이라 계속 진행')
        else:
            raise MotionError('GRASP_FAILED', step.label,
                              f'빈손: 잡힘 감지 안 됨 (닫은 폭 {_mm(measured)}, 예상 {step.expect_mm:.0f} mm)'
                              ' — 물건이 치워졌거나 위치가 다름 → 다시 인식')
    ok = grip_ok(measured, step.expect_mm, grip_tol_mm)
    if ok is None:
        log('  폭을 읽을 수 없음 → 폭 확인 생략' + ('' if detected is not None else ' (잡힘 확인도 못 함)'))
        return
    log(f'  닫은 폭 {measured:.1f} mm (예상 {step.expect_mm:.0f} ± {grip_tol_mm:.0f})')
    if not ok:
        if not getattr(gripper, 'check_strict', True):
            log('  ⚠ 폭이 예상과 다름 → grip_check_mode=warn 이라 계속 진행')
            return
        raise MotionError('GRASP_FAILED', step.label,
                          f'닫은 폭 {measured:.1f} mm, 예상 {step.expect_mm:.0f} mm')


def _mm(v) -> str:
    return '못 읽음' if v is None else f'{v:.1f} mm'
