"""PickPlaceTask → 실행할 단계 목록. ROS · DSR_ROBOT2 를 import 하지 않는다.

로봇을 움직이는 코드(robot.py)는 이 목록을 위에서부터 그대로 실행만 한다.
그래서 dry run 으로 목록을 출력해 보고, pytest 로 순서 · 높이 · 속도를 확인할 수 있다.

구조: 거점 + 접근점 + 수직 통로
  거점   : 사용자가 기록한 관절 자세 (robot.yaml waypoints). 거점 ↔ 거점은 movej
  접근점 : 물건 · 놓을 자리 바로 위 (매번 계산). 거점 ↔ 접근점은 movejx
  수직 통로: 접근점 ↔ 잡기 · 놓기는 movel (그리퍼 아래 고정)

물건 1개 순서
  ⓐ 집는 거점   pick_hub               movej
  ① pre_grasp  물건 위 접근점           movejx (손목도 여기서 돌림)
  ② 감속점      잡는 높이 + 30          movel 보통 속도
  ③ grasp      잡는 높이               movel 천천히           → 그리퍼 닫기 · 폭 확인
  ④ lift       처음 20 mm 천천히 → 접근점
  ⓑ 거점 이동   pick_hub → place_hub   movej (거점이 다를 때만)
  ⑤ pre_place  놓을 곳 위 접근점        movejx
  ⑥ 놓기 시작점  놓는 높이 + 20          movel 보통 속도
  ⑦ place      닿을 때까지 (힘 제어) 또는 놓는 높이까지 천천히 (위치 제어)
  ⑧ 그리퍼 열기
  ⑨ retreat    처음 20 mm 천천히 → 접근점
  ⓒ 놓는 거점   place_hub              movej
"""
from __future__ import annotations

from dataclasses import dataclass

from .task import PickPlaceTask

# 단계 종류
MOVE_HUB = 'movej'             # 거점(관절 좌표 posj)으로 이동
MOVE_JOINT = 'movejx'          # 자세(posx)로 관절 보간 이동
MOVE_LINE = 'movel'            # 직선 이동
GRIPPER_OPEN = 'open'
GRIPPER_GRIP = 'grip'          # 닫고 폭 확인
PLACE_BY_CONTACT = 'contact'   # 순응 + 힘 제어로 닿을 때까지 내려감


@dataclass(frozen=True)
class MotionConfig:
    """robot.yaml 의 motion · place_force · gripper 일부."""
    movel_vel_mm_s: float
    slow_vel_mm_s: float
    slow_zone_mm: float
    lift_slow_mm: float
    place_force_enabled: bool
    place_start_above_mm: float
    grip_squeeze_mm: float
    hubs: dict                     # 거점 이름 → 관절 좌표 (deg)

    @classmethod
    def from_config(cls, cfg: dict) -> 'MotionConfig':
        motion, force = cfg['motion'], cfg['place_force']
        return cls(
            movel_vel_mm_s=float(motion['movel_vel_mm_s']),
            slow_vel_mm_s=float(motion['slow_vel_mm_s']),
            slow_zone_mm=float(motion['slow_zone_mm']),
            lift_slow_mm=float(motion['lift_slow_mm']),
            place_force_enabled=bool(force['enabled']),
            place_start_above_mm=float(force['start_above_mm']),
            grip_squeeze_mm=float(cfg['gripper']['grip_squeeze_mm']),
            hubs={name: tuple(float(v) for v in posj)
                  for name, posj in cfg['waypoints'].items()},
        )


@dataclass(frozen=True)
class Step:
    """실행할 동작 1개.

    posx    : 이동 목표 (이동 · 닿음 단계). movej(거점) 이면 관절 좌표 posj
    vel_mm_s: 직선 이동 속도 (movel · contact). movejx 는 robot.yaml 의 관절 속도를 쓴다
    width_mm: 그리퍼 목표 폭 (open · grip)
    force_n : 그리퍼 힘 (grip)
    expect_mm: 잡은 뒤 예상 폭 = 물건 짧은 변 (grip, 잡기 확인 기준)
    """
    label: str
    kind: str
    posx: tuple[float, ...] = ()
    vel_mm_s: float = 0.0
    width_mm: float = 0.0
    force_n: float = 0.0
    expect_mm: float = 0.0


def raised(posx, dz_mm: float) -> tuple[float, ...]:
    """같은 자리, 같은 자세에서 z 만 dz 만큼 올린 posx."""
    moved = list(posx)
    moved[2] += dz_mm
    return tuple(moved)


def hub_step(label: str, hub: str, cfg: MotionConfig) -> Step:
    if hub not in cfg.hubs:
        raise ValueError(f'robot.yaml waypoints 에 거점 {hub!r} 이 없음')
    return Step(f'{label} ({hub})', MOVE_HUB, cfg.hubs[hub])


def pick_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """ⓐ ~ ④: 집는 거점 → 물건 위 접근점 → 수직으로 잡고 접근점까지 들어 올린다."""
    grasp = task.poses['grasp']
    return [
        Step('그리퍼 벌리기', GRIPPER_OPEN, width_mm=task.open_width_mm),
        hub_step('ⓐ 집는 거점', task.pick_hub, cfg),
        Step('① 물건 위 접근점 (pre_grasp)', MOVE_JOINT, tuple(task.poses['pre_grasp'])),
        Step('② 감속점', MOVE_LINE, raised(grasp, cfg.slow_zone_mm), cfg.movel_vel_mm_s),
        Step('③ 잡는 높이 (grasp)', MOVE_LINE, tuple(grasp), cfg.slow_vel_mm_s),
        Step('잡기 · 폭 확인', GRIPPER_GRIP, width_mm=task.grip_width_mm - cfg.grip_squeeze_mm,
             force_n=task.grip_force_n, expect_mm=task.grip_width_mm),
        Step('④ 천천히 들기', MOVE_LINE, raised(grasp, cfg.lift_slow_mm), cfg.slow_vel_mm_s),
        Step('④ 접근점까지 (lift)', MOVE_LINE, tuple(task.poses['lift']), cfg.movel_vel_mm_s),
    ]


def transfer_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """ⓑ: 거점이 다르면 집는 거점 → 놓는 거점 (같으면 접근점끼리 movejx 로 바로 감)."""
    if task.pick_hub == task.place_hub:
        return []
    return [hub_step('ⓑ 집는 거점으로', task.pick_hub, cfg),
            hub_step('ⓑ 놓는 거점으로', task.place_hub, cfg)]


def place_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """⑤ ~ ⓒ: 놓을 곳 위 접근점 → 수직으로 내려놓고 접근점 → 놓는 거점."""
    place = task.poses['place']
    start = raised(place, cfg.place_start_above_mm)
    if cfg.place_force_enabled:
        lower = Step('⑦ 닿을 때까지 (힘 제어)', PLACE_BY_CONTACT, start, cfg.slow_vel_mm_s)
    else:
        lower = Step('⑦ 놓는 높이 (place, 위치 제어)', MOVE_LINE, tuple(place), cfg.slow_vel_mm_s)
    return [
        Step('⑤ 놓을 곳 위 접근점 (pre_place)', MOVE_JOINT, tuple(task.poses['pre_place'])),
        Step('⑥ 놓기 시작점', MOVE_LINE, start, cfg.movel_vel_mm_s),
        lower,
        Step('⑧ 그리퍼 열기', GRIPPER_OPEN, width_mm=task.open_width_mm),
        Step('⑨ 천천히 빠지기', MOVE_LINE, raised(place, cfg.lift_slow_mm), cfg.slow_vel_mm_s),
        Step('⑨ 접근점까지 (retreat)', MOVE_LINE, tuple(task.poses['retreat']),
             cfg.movel_vel_mm_s),
        hub_step('ⓒ 놓는 거점', task.place_hub, cfg),
    ]


def pick_place_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """물건 1개 전체 순서."""
    return pick_steps(task, cfg) + transfer_steps(task, cfg) + place_steps(task, cfg)


def describe(step: Step) -> str:
    """dry run 출력용 한 줄."""
    if step.kind in (GRIPPER_OPEN, GRIPPER_GRIP):
        force = f', 힘 {step.force_n:.0f} N' if step.kind == GRIPPER_GRIP else ''
        return f'{step.label:<28} {step.kind:<8} 폭 {step.width_mm:.0f} mm{force}'
    pos = ', '.join(f'{v:.1f}' for v in step.posx)
    speed = f'  {step.vel_mm_s:.0f} mm/s' if step.vel_mm_s else ''
    return f'{step.label:<28} {step.kind:<8} [{pos}]{speed}'
