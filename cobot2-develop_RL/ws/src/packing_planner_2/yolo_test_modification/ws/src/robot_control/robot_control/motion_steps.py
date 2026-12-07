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

밀기 (push.py 설명 참고. 만들어만 둠: pick_test · pack_server 는 아직 쓰지 않는다)
  push_steps       빈손 밀기: 오므리기 → 물건 옆 위 → 옆으로 내려감 → 벽 쪽으로 밀기 → 위로
  push_place_steps 잡고 밀기: ⑤ ~ ⑦ 을 벽에서 wall_gap 떨어진 곳에서 하고, 쥔 채 벽까지 밀고 나서 ⑧ 열기
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .push import PushMove, PushTask, shift_along
from .task import POSE_STAGES, PickPlaceTask

# 단계 종류
MOVE_HUB = 'movej'             # 거점(관절 좌표 posj)으로 이동
MOVE_JOINT = 'movejx'          # 자세(posx)로 관절 보간 이동
MOVE_LINE = 'movel'            # 직선 이동
GRIPPER_OPEN = 'open'
GRIPPER_GRIP = 'grip'          # 닫고 폭 확인
PLACE_BY_CONTACT = 'contact'   # 순응 + 힘 제어로 닿을 때까지 내려감
PUSH_BY_CONTACT = 'push'       # 순응 + 힘 제어로 옆(x · y)으로 밀다가 닿으면 멈춤

# 계획 약속의 6단계 이름 (task.POSE_STAGES 와 같음). 단계마다 붙여 실패 · 진행 보고에 쓴다
PRE_GRASP, GRASP, LIFT, PRE_PLACE, PLACE, RETREAT = POSE_STAGES


@dataclass(frozen=True)
class MotionConfig:
    """robot.yaml 의 motion · place_force · gripper 일부."""
    movel_vel_mm_s: float
    slow_vel_mm_s: float
    slow_zone_mm: float
    lift_slow_mm: float
    place_force_enabled: bool
    place_start_above_mm: float
    grip_squeeze_mm: float         # 쥘 때 목표 폭 = 쥐는 폭 − 이 값 (물건별 값이 없을 때)
    hubs: dict                     # 거점 이름 → 관절 좌표 (deg)
    squeeze_by_product: dict = field(default_factory=dict)   # 상품 ID → 물건별 덜 닫기 양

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
            squeeze_by_product={str(raw['product_id']): float(raw['grip_squeeze_mm'])
                                for raw in cfg['items'].values() if 'grip_squeeze_mm' in raw},
            hubs={name: tuple(float(v) for v in posj)
                  for name, posj in cfg['waypoints'].items()},
        )

    def squeeze_for(self, product_id: str) -> float:
        """이 상품을 쥘 때 덜 닫기 양. robot.yaml items.<종류>.grip_squeeze_mm, 없으면 공통값."""
        return self.squeeze_by_product.get(product_id, self.grip_squeeze_mm)


@dataclass(frozen=True)
class Step:
    """실행할 동작 1개.

    posx    : 이동 목표 (이동 · 닿음 단계). movej(거점) 이면 관절 좌표 posj
    vel_mm_s: 직선 이동 속도 (movel · contact). movejx 는 robot.yaml 의 관절 속도를 쓴다
    width_mm: 그리퍼 목표 폭 (open · grip)
    force_n : 그리퍼 힘 (grip)
    expect_mm: 잡은 뒤 예상 폭 = 물건 짧은 변 (grip, 잡기 확인 기준)
    stage   : 계획 약속의 6단계 이름 (pre_grasp · grasp · lift · pre_place · place · retreat).
              /pack feedback · 실패 보고(failed_stage) 에 쓴다
    push    : 밀기 방향 · 힘 · 예상 거리 (push 단계만)
    """
    label: str
    kind: str
    posx: tuple[float, ...] = ()
    vel_mm_s: float = 0.0
    width_mm: float = 0.0
    force_n: float = 0.0
    expect_mm: float = 0.0
    stage: str = ''
    push: PushMove | None = None


def raised(posx, dz_mm: float) -> tuple[float, ...]:
    """같은 자리, 같은 자세에서 z 만 dz 만큼 올린 posx."""
    moved = list(posx)
    moved[2] += dz_mm
    return tuple(moved)


def hub_step(label: str, hub: str, cfg: MotionConfig, stage: str = '') -> Step:
    if hub not in cfg.hubs:
        raise ValueError(f'robot.yaml waypoints 에 거점 {hub!r} 이 없음')
    return Step(f'{label} ({hub})', MOVE_HUB, cfg.hubs[hub], stage=stage)


def pick_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """ⓐ ~ ④: 집는 거점 → 물건 위 접근점 → 수직으로 잡고 접근점까지 들어 올린다."""
    return pick_approach_steps(task, cfg) + pick_grasp_steps(task, cfg)


def pick_approach_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """ⓐ ~ ①: 그리퍼 벌리기 → 집는 거점 → 물건 위 접근점."""
    return [
        Step('그리퍼 벌리기', GRIPPER_OPEN, width_mm=task.open_width_mm, stage=PRE_GRASP),
        hub_step('ⓐ 집는 거점', task.pick_hub, cfg, PRE_GRASP),
        Step('① 물건 위 접근점 (pre_grasp)', MOVE_JOINT, tuple(task.poses['pre_grasp']),
             stage=PRE_GRASP),
    ]


def pick_grasp_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """② ~ ④: 접근점에서 수직으로 내려가 잡고, 접근점까지 들어 올린다."""
    grasp = task.poses['grasp']
    return [
        Step('② 감속점', MOVE_LINE, raised(grasp, cfg.slow_zone_mm), cfg.movel_vel_mm_s,
             stage=GRASP),
        Step('③ 잡는 높이 (grasp)', MOVE_LINE, tuple(grasp), cfg.slow_vel_mm_s, stage=GRASP),
        Step('잡기 · 폭 확인', GRIPPER_GRIP,
             width_mm=task.grip_width_mm - cfg.squeeze_for(task.product_id),
             force_n=task.grip_force_n, expect_mm=task.grip_width_mm, stage=GRASP),
        Step('④ 천천히 들기', MOVE_LINE, raised(grasp, cfg.lift_slow_mm), cfg.slow_vel_mm_s,
             stage=LIFT),
        Step('④ 접근점까지 (lift)', MOVE_LINE, tuple(task.poses['lift']), cfg.movel_vel_mm_s,
             stage=LIFT),
    ]


def look_steps(task: PickPlaceTask, look: list[float], cfg: MotionConfig) -> list[Step]:
    """카메라 보정용 ⓐ ~ 👁: 그리퍼 벌리기 → 집는 거점 → 물건 위 촬영 자세 (pre_grasp 대신)."""
    return [
        Step('그리퍼 벌리기', GRIPPER_OPEN, width_mm=task.open_width_mm, stage=PRE_GRASP),
        hub_step('ⓐ 집는 거점', task.pick_hub, cfg, PRE_GRASP),
        Step('👁 촬영 자세 (물건 위)', MOVE_JOINT, tuple(look), stage=PRE_GRASP),
    ]


def after_look_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """카메라 보정 뒤: 촬영 자세 → 보정된 접근점 (직선) → 잡기 → 옮기기 → 놓기."""
    to_approach = Step('① 보정된 접근점 (pre_grasp)', MOVE_LINE, tuple(task.poses['pre_grasp']),
                       cfg.movel_vel_mm_s, stage=PRE_GRASP)
    return [to_approach, *pick_grasp_steps(task, cfg), *transfer_steps(task, cfg),
            *place_steps(task, cfg)]


def transfer_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """ⓑ: 거점이 다르면 집는 거점 → 놓는 거점 (같으면 접근점끼리 movejx 로 바로 감)."""
    if task.pick_hub == task.place_hub:
        return []
    return [hub_step('ⓑ 집는 거점으로', task.pick_hub, cfg, PRE_PLACE),
            hub_step('ⓑ 놓는 거점으로', task.place_hub, cfg, PRE_PLACE)]


def place_steps(task: PickPlaceTask, cfg: MotionConfig) -> list[Step]:
    """⑤ ~ ⓒ: 놓을 곳 위 접근점 → 수직으로 내려놓고 접근점 → 놓는 거점."""
    place = task.poses['place']
    start = raised(place, cfg.place_start_above_mm)
    if cfg.place_force_enabled:
        lower = Step('⑦ 닿을 때까지 (힘 제어)', PLACE_BY_CONTACT, start, cfg.slow_vel_mm_s,
                     stage=PLACE)
    else:
        lower = Step('⑦ 놓는 높이 (place, 위치 제어)', MOVE_LINE, tuple(place), cfg.slow_vel_mm_s,
                     stage=PLACE)
    return [
        Step('⑤ 놓을 곳 위 접근점 (pre_place)', MOVE_JOINT, tuple(task.poses['pre_place']),
             stage=PRE_PLACE),
        Step('⑥ 놓기 시작점', MOVE_LINE, start, cfg.movel_vel_mm_s, stage=PLACE),
        lower,
        Step('⑧ 그리퍼 열기', GRIPPER_OPEN, width_mm=task.place_open_mm, stage=PLACE),
        Step('⑨ 천천히 빠지기', MOVE_LINE, raised(place, cfg.lift_slow_mm), cfg.slow_vel_mm_s,
             stage=RETREAT),
        Step('⑨ 접근점까지 (retreat)', MOVE_LINE, tuple(task.poses['retreat']),
             cfg.movel_vel_mm_s, stage=RETREAT),
        hub_step('ⓒ 놓는 거점', task.place_hub, cfg, RETREAT),
    ]


PUT_BACK_GAP_MM = 2.0   # 작업대에 다시 내려놓을 때 잡던 높이보다 이만큼 위에서 연다


def put_back_steps(task: PickPlaceTask, cfg: MotionConfig, from_box: bool) -> list[Step]:
    """쥔 채 실패했을 때: 집었던 자리에 다시 내려놓는다 (계획 부탁: 실패 보고 전에 내려놓기).

    from_box: 상자 쪽에서 실패했으면 놓는 거점 → 집는 거점 순서로 돌아온다 (옮길 때 경로를 거꾸로).
    """
    steps = []
    if from_box and task.place_hub != task.pick_hub:
        steps.append(hub_step('↩ 놓는 거점으로', task.place_hub, cfg, RETREAT))
    steps += [
        hub_step('↩ 집는 거점으로', task.pick_hub, cfg, RETREAT),
        Step('↩ 집은 자리 위 접근점', MOVE_JOINT, tuple(task.poses['lift']), stage=RETREAT),
        Step('↩ 내려놓는 높이', MOVE_LINE, raised(task.poses['grasp'], PUT_BACK_GAP_MM),
             cfg.slow_vel_mm_s, stage=RETREAT),
        Step('↩ 그리퍼 열기', GRIPPER_OPEN, width_mm=task.place_open_mm, stage=RETREAT),
        Step('↩ 접근점까지', MOVE_LINE, tuple(task.poses['lift']), cfg.movel_vel_mm_s,
             stage=RETREAT),
    ]
    return steps


def carry_steps(task: PickPlaceTask, cfg: MotionConfig, carry_z_mm: float, up_z_mm: float | None = None,
                entry_xy: tuple[float, float] | None = None) -> list[Step]:
    """ⓑ 대신 (2026-12-02): 거점(box_hub)을 지나면 쥔 물건 아랫면이 상자 벽보다 낮을 때 (키 큰 물건),
    접근점에서 곧게 들고(up_z, 그 자리 팔 높이 한도까지) → 놓을 곳 위 carry_z 로 직선 (올라가며 다가감) → ⑤ 접근점으로 내려간다."""
    up, over = list(task.poses['lift']), list(task.poses['pre_place'])
    up[2], over[2] = max(up[2], carry_z_mm if up_z_mm is None else up_z_mm), max(over[2], carry_z_mm)
    steps = [Step('ⓑ 상자 벽보다 높이 들기', MOVE_LINE, tuple(up), cfg.movel_vel_mm_s, stage=PRE_PLACE)]
    if entry_xy is not None:                       # 벽 바로 바깥에서 이미 넘는 높이 → 벽 위는 수평으로
        edge = list(over)
        edge[0], edge[1] = entry_xy
        steps.append(Step('ⓑ 상자 벽 바로 바깥 (넘는 높이)', MOVE_LINE, tuple(edge), cfg.movel_vel_mm_s, stage=PRE_PLACE))
    return steps + [Step('ⓑ 높이를 지키며 놓을 곳 위로', MOVE_LINE, tuple(over), cfg.movel_vel_mm_s, stage=PRE_PLACE)]


def pick_place_steps(task: PickPlaceTask, cfg: MotionConfig, carry_z_mm: float | None = None,
                     up_z_mm: float | None = None, entry_xy: tuple[float, float] | None = None) -> list[Step]:
    """물건 1개 전체 순서. carry_z_mm 가 있으면 거점 대신 그 높이로 옮긴다 (carry_steps)."""
    move = carry_steps(task, cfg, carry_z_mm, up_z_mm, entry_xy) if carry_z_mm is not None else transfer_steps(task, cfg)
    return pick_steps(task, cfg) + move + place_steps(task, cfg)


def push_steps(task: PushTask, cfg: MotionConfig, stage: str = PLACE) -> list[Step]:
    """빈손 밀기: 손가락 오므리기 → 물건 옆 위 → 옆으로 내려감 → 벽 쪽으로 밀기 → 위로.

    다 밀고 나면 '위' 자세(시작점 위)로 movel → 물건에서 뒤로 · 위로 동시에 떨어진다.
    """
    return [
        Step('그리퍼 오므리기 (밀기)', GRIPPER_OPEN, width_mm=0.0, stage=stage),
        Step('▷ 물건 옆 위', MOVE_JOINT, tuple(task.above_posx), stage=stage),
        Step('▷ 밀기 시작점 (물건 옆)', MOVE_LINE, tuple(task.start_posx), cfg.slow_vel_mm_s,
             stage=stage),
        _push_step('▷ 벽 쪽으로 밀기 (힘 제어)', task.start_posx, task.move, cfg, stage),
        Step('▷ 위로 빠지기', MOVE_LINE, tuple(task.above_posx), cfg.slow_vel_mm_s,
             stage=RETREAT),
    ]


def push_place_steps(task: PickPlaceTask, move: PushMove, cfg: MotionConfig) -> list[Step]:
    """잡고 밀기: place_steps 와 같되, 벽에서 move.expect_mm 떨어진 곳에 내려가 쥔 채 벽까지 민다.

    task.poses['place'] = 다 밀었을 때 자리 (벽에 붙은 자리). 놓는 높이(바닥 + release_gap)에서 밀어
    물건이 바닥에 거의 끌리지 않는다. 다 밀고 열면 place 위로 빠진다 (실제 위치와 차이 ≤ distance_tol).
    """
    def before_wall(posx):
        return tuple(shift_along(posx, move.direction, -move.expect_mm))
    place = task.poses['place']
    release_spot = before_wall(place)
    return [
        Step('⑤ 놓을 곳 위 접근점 (벽 앞)', MOVE_JOINT, before_wall(task.poses['pre_place']),
             stage=PRE_PLACE),
        Step('⑥ 놓기 시작점 (벽 앞)', MOVE_LINE, raised(release_spot, cfg.place_start_above_mm),
             cfg.movel_vel_mm_s, stage=PLACE),
        Step('⑦ 놓는 높이 (벽 앞)', MOVE_LINE, release_spot, cfg.slow_vel_mm_s, stage=PLACE),
        _push_step('⑦ 쥔 채 벽 쪽으로 밀기 (힘 제어)', release_spot, move, cfg, PLACE),
        Step('⑧ 그리퍼 열기', GRIPPER_OPEN, width_mm=task.place_open_mm, stage=PLACE),
        Step('⑨ 천천히 빠지기', MOVE_LINE, raised(place, cfg.lift_slow_mm), cfg.slow_vel_mm_s,
             stage=RETREAT),
        Step('⑨ 접근점까지 (retreat)', MOVE_LINE, tuple(task.poses['retreat']),
             cfg.movel_vel_mm_s, stage=RETREAT),
        hub_step('ⓒ 놓는 거점', task.place_hub, cfg, RETREAT),
    ]


def pick_push_place_steps(task: PickPlaceTask, move: PushMove, cfg: MotionConfig) -> list[Step]:
    """물건 1개 전체 순서 (놓을 때 잡고 밀기)."""
    return pick_steps(task, cfg) + transfer_steps(task, cfg) + push_place_steps(task, move, cfg)


def _push_step(label: str, start, move: PushMove, cfg: MotionConfig, stage: str) -> Step:
    return Step(label, PUSH_BY_CONTACT, tuple(start), cfg.slow_vel_mm_s, force_n=move.force_n,
                expect_mm=move.expect_mm, stage=stage, push=move)


def describe(step: Step) -> str:
    """dry run 출력용 한 줄."""
    if step.kind in (GRIPPER_OPEN, GRIPPER_GRIP):
        force = f', 힘 {step.force_n:.0f} N' if step.kind == GRIPPER_GRIP else ''
        return f'{step.label:<28} {step.kind:<8} 폭 {step.width_mm:.0f} mm{force}'
    pos = ', '.join(f'{v:.1f}' for v in step.posx)
    speed = f'  {step.vel_mm_s:.0f} mm/s' if step.vel_mm_s else ''
    if step.push is not None:
        d = step.push.direction
        speed += (f'  {"+" if d.sign > 0 else "−"}{d.axis} {step.push.force_n:.0f} N, '
                  f'예상 {step.push.expect_mm:.0f} mm')
    return f'{step.label:<28} {step.kind:<8} [{pos}]{speed}'
