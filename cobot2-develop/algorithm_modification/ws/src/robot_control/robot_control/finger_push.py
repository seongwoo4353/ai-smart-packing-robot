"""손가락으로 밀어 넣기 (2026-11-29 개선 4). ROS · DSR_ROBOT2 를 import 하지 않는다.

문제: 최종 자리가 벽 · 옆 물건에 딱 붙어 있으면, 쥔 채 내려가거나 벌릴 때 손가락이 상자 벽에 닿아 상자가 밀린다.
방법: 계획이 place_method = "tool_push" 로 보낸 물건만 (계획 tool_push.py: 손가락 양옆이 finger_need_mm 보다 좁은 자리)
  ① 손가락이 들어가는 '내려놓을 자리'(release_center_mm)에 보통처럼 놓고 연다   (place_steps, 마지막 거점 빼고)
  ② 접근점 높이에서 손가락을 다 오므린다
  ③ 물건 뒤(미는 방향 반대쪽) 위로 → 수직으로 내려감 (손끝 = 물건 윗면 − push.push_depth_mm)
  ④ push_axis_in_box · push_dir 방향으로 push_distance_mm 만큼 민다 → 최종 자리(place_center_mm)
  ⑤ 수직으로 접근점 높이까지 → 놓는 거점
  계획이 고르는 것: 내려놓을 자리 · 축 · 방향 · 거리. 제어가 고르는 것: 손목 · 미는 높이 · 시작점 (push.build_push_task)

켜기 (robot.yaml 은 그대로, pack_server 파라미터)
  -p finger_push:=off    (기본) 예전처럼 tool_push 는 UNSUPPORTED → 계획이 재계획
  -p finger_push:=line   위치 제어로 정해진 거리만 민다 (finger_push_short_mm 만큼 덜 밀어 벽을 누르지 않음) ← 처음 시험
  -p finger_push:=force  힘 제어 밀기 (robot.push_until_contact: 닿으면 멈춤 + 거리 판정). 판정 값이 [추정] 이라 나중에
제한: 손목 카메라 보정(vision on) 과 같이 쓰지 않는다 (보정 뒤 단계를 다시 만들 때 밀기가 빠지므로 UNSUPPORTED)
      상자가 BASE 축과 max_skew_deg 넘게 돌아가 있으면 UNSUPPORTED (밀기는 BASE x · y 축으로만)
계획 쪽 확인 필요: 물건 뒤 빈 폭(planner gripper.tool_gap_mm, 지금 5) ≥ 오므린 손가락 두께(push.pusher_half_mm × 2)
      + finger_clearance_mm. 제어는 상자 벽까지만 검사한다 (옆 물건 위치는 goal 에 없음 → 계획 값을 믿음).
"""
from __future__ import annotations

from dataclasses import dataclass, replace

from .dsr_safe import SafetyError, SafetyLimits, pose_problems
from .grasp_geometry import GraspConfig, tip_offset_mm
from .motion_steps import (GRIPPER_OPEN, MOVE_LINE, PLACE, PUSH_BY_CONTACT, RETREAT, MotionConfig,
                           Step, _push_step, place_steps)
from .push import (CLOSED_WIDTH_MM, PushConfig, PushDirection, PushMove, PushTask,
                   build_push_task, item_push_force_n, shift_along)
from .task import ItemSpec, PickPlaceTask

MODES = ('off', 'line', 'force')
CLOSE_LABEL = '⑩ 그리퍼 오므리기 (손가락으로 밀기)'


@dataclass(frozen=True)
class FingerPushConfig:
    """cfg['finger_push'] (robot.yaml 에는 없음 → pack_server 파라미터가 메모리에서만 넣음)."""

    mode: str = 'off'
    short_mm: float = 2.0         # line: 계획 거리보다 이만큼 덜 민다 (벽 · 옆 물건을 누르지 않게)
    max_skew_deg: float = 5.0     # 상자 축과 BASE 축 차이 허용

    @classmethod
    def from_config(cls, cfg: dict) -> 'FingerPushConfig':
        raw = cfg.get('finger_push') or {}
        mode = str(raw.get('mode', 'off') or 'off').lower()
        if mode not in MODES:
            raise ValueError(f'finger_push 는 {" | ".join(MODES)}: {mode!r}')
        return cls(mode, float(raw.get('short_mm', 2.0)), float(raw.get('max_skew_deg', 5.0)))

    @property
    def enabled(self) -> bool:
        return self.mode != 'off'


class FingerPushError(Exception):
    """손가락 밀기를 할 수 없음. code 는 pack_result 이유 코드."""

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def base_direction(box_yaw_deg: float, axis_in_box: str, sign: int,
                   max_skew_deg: float) -> PushDirection:
    """상자 축(x · y) + 방향(±1) → 가장 가까운 BASE 축 방향. 상자가 많이 돌아가 있으면 FingerPushError."""
    if axis_in_box not in ('x', 'y') or int(sign) not in (1, -1):
        raise FingerPushError('ABORTED', f'밀기 방향 push_axis_in_box {axis_in_box!r} · '
                                         f'push_dir {sign!r}')
    angle = box_yaw_deg + (0.0 if axis_in_box == 'x' else 90.0) + (0.0 if int(sign) > 0 else 180.0)
    choices = {0.0: ('x', 1), 90.0: ('y', 1), 180.0: ('x', -1), -90.0: ('y', -1)}
    best, skew = None, 1e9
    for a, d in choices.items():
        diff = abs((angle - a + 180.0) % 360.0 - 180.0)
        if diff < skew:
            best, skew = d, diff
    if skew > max_skew_deg:
        raise FingerPushError('UNSUPPORTED', f'상자 축이 BASE 축과 {skew:.1f}° 어긋남 '
                                             f'(허용 {max_skew_deg:.0f}°) → 손가락 밀기는 BASE x · y 로만')
    return PushDirection(*best)


def wall_gap_behind_mm(release_center, size_in_box, inner_mm, axis_in_box: str,
                       sign: int) -> float:
    """내려놓은 물건의 '미는 방향 반대쪽' 면 ~ 상자 벽 거리 (상자 좌표계 mm). 오므린 손가락이 들어갈 자리."""
    a = 0 if axis_in_box == 'x' else 1
    half = float(size_in_box[a]) / 2.0
    c = float(release_center[a])
    return c - half if int(sign) > 0 else float(inner_mm[a]) - (c + half)


def need_behind_mm(pcfg: PushConfig) -> float:
    """물건 뒤에 있어야 할 빈 폭 = 오므린 손가락 두께 + 물건과 띄우는 거리."""
    return 2.0 * pcfg.pusher_half_mm + pcfg.finger_clearance_mm


def push_task_for(item_at_release: ItemSpec, floor_z_mm: float, direction: PushDirection,
                  distance_mm: float, cfg: dict, pcfg: PushConfig, gcfg: GraspConfig) -> PushTask:
    """내려놓은 물건(BASE) → 빈손 밀기 자세 (push.build_push_task, 힘 = 물건별 push_force_n)."""
    force = item_push_force_n(cfg, item_at_release.kind, pcfg)
    move = PushMove(direction, force, float(distance_mm))
    return build_push_task(item_at_release, floor_z_mm, move, pcfg, gcfg)


def finger_push_steps(task: PickPlaceTask, push: PushTask, mcfg: MotionConfig,
                      fcfg: FingerPushConfig, pcfg: PushConfig) -> list[Step]:
    """⑤ ~ ⓒ 대신: 내려놓을 자리에 놓기 → 오므리기 → 물건 뒤로 내려가 밀기 → 위로 → 놓는 거점."""
    release = place_steps(task, mcfg)
    hub = release.pop()                                   # 놓는 거점은 밀고 나서
    retreat_z = float(task.poses['retreat'][2])
    d, start = push.move.direction, tuple(push.start_posx)
    # 손가락은 물건 면에서 finger_clearance 뒤에서 출발 → 그만큼 더 가야 물건이 계획 거리만큼 움직인다
    travel = push.move.expect_mm + pcfg.finger_clearance_mm
    if fcfg.mode == 'line':
        travel -= fcfg.short_mm
    end = tuple(shift_along(start, d, travel))
    high_start, high_end = list(start), list(end)
    high_start[2] = high_end[2] = max(retreat_z, start[2])
    if fcfg.mode == 'force':
        push_step = _push_step('⑪ 손가락으로 밀기 (힘 제어)', start, push.move, mcfg, PLACE)
    else:
        push_step = Step(f'⑪ 손가락으로 밀기 {travel:.0f} mm (위치 제어)', MOVE_LINE, end,
                         mcfg.slow_vel_mm_s, stage=PLACE)
    return release + [
        Step(CLOSE_LABEL, GRIPPER_OPEN, width_mm=CLOSED_WIDTH_MM, stage=PLACE),
        Step('⑩ 물건 뒤 위 (접근점 높이)', MOVE_LINE, tuple(high_start), mcfg.movel_vel_mm_s,
             stage=PLACE),
        Step('⑩ 밀기 시작점 (물건 뒤)', MOVE_LINE, start, mcfg.slow_vel_mm_s, stage=PLACE),
        push_step,
        Step('⑫ 위로 빠지기', MOVE_LINE, tuple(high_end), mcfg.slow_vel_mm_s, stage=RETREAT),
        hub,
    ]


def check_push_steps(steps: list[Step], item_id: str, limits: SafetyLimits,
                     gcfg: GraspConfig) -> None:
    """밀기 자세(오므린 손가락)도 작업 범위 · 작업면 높이 검사. 첫 문제에서 SafetyError."""
    tip = tip_offset_mm(CLOSED_WIDTH_MM, gcfg)
    pushing = False
    for s in steps:
        if s.label == CLOSE_LABEL:
            pushing = True
        if not pushing or not s.posx or s.kind not in (MOVE_LINE, PUSH_BY_CONTACT):
            continue
        problems = pose_problems(s.posx, limits, tip)
        if problems:
            code, detail = problems[0]
            raise SafetyError(code, s.stage or PLACE, f'{item_id} 손가락 밀기 [{s.label}]: {detail}')


def item_at(item: ItemSpec, center_mm, yaw_deg: float) -> ItemSpec:
    """같은 물건을 다른 자리 · 방향에 놓았을 때 (상자 안 BASE)."""
    return replace(item, center_mm=tuple(center_mm), yaw_deg=float(yaw_deg))
