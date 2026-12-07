"""옆으로 밀기 계산 (상자 안에서 물건을 벽 · 모서리 쪽으로 붙이기). ROS · DSR_ROBOT2 를 import 하지 않는다.

밀기 2가지 (단계 목록은 motion_steps.push_steps · push_place_steps)
  A. 빈손 밀기   : 손가락을 오므리고, 이미 놓인 물건의 반대쪽 옆면을 벽 쪽으로 민다
  B. 잡고 밀기   : 쥔 채 벽에서 wall_gap 만큼 떨어진 곳에 내려가, 쥔 채로 벽까지 미끄러뜨린 뒤 놓는다

멈추는 방법 (robot.push_until_contact)
  미는 방향으로만 힘 제어 (set_desired_force) → 반력이 '미는 힘 × contact_ratio' 이상이면 닿음.
  옆으로 밀면 바닥 마찰이 처음부터 반력으로 잡히므로 힘만 보지 않고 민 거리도 본다 (judge_push):
    닿음 + 예상 거리 근처   → 성공 (벽에 닿음)
    닿음 + 예상보다 짧음    → PUSH_BLOCKED (마찰이 크거나 옆 물건에 걸림)
    안 닿음 + 너무 멀리 감  → PUSH_NO_WALL (벽이 없음 = 상자 위치가 틀림)

힘은 물건마다 다르게 (종이 상자는 찌그러짐): robot.yaml items.<kind>.push_force_n, 없으면 push.default_force_n,
어느 쪽이든 push.max_force_n 을 넘지 않는다. 값은 모두 [추정] → 실물에서 정한다.
"""
from __future__ import annotations

from dataclasses import dataclass

from .grasp_geometry import GraspConfig, GraspError, tip_offset_mm, wrist_deg_for_close_dir
from .task import ItemSpec
from .transforms import tool_down_posx

AXES = ('x', 'y')
CLOSED_WIDTH_MM = 0.0           # 빈손 밀기는 손가락을 다 오므린다
MIN_TIP_ABOVE_FLOOR_MM = 3.0    # 빈손 밀기에서 손끝이 바닥에 끌리지 않게


@dataclass(frozen=True)
class PushDirection:
    """BASE 축 하나를 따라 + 또는 − 로 민다 (계획 push_axis_in_box · push_dir 과 같은 형식)."""
    axis: str      # 'x' | 'y'
    sign: int      # +1 | −1

    def __post_init__(self):
        if self.axis not in AXES or self.sign not in (1, -1):
            raise ValueError(f'밀기 방향은 axis x · y, sign ±1: {self.axis!r}, {self.sign!r}')

    @property
    def index(self) -> int:
        """posx 에서 이 축의 자리 (x = 0, y = 1)."""
        return AXES.index(self.axis)

    @property
    def angle_deg(self) -> float:
        """BASE 에서 미는 방향의 각도."""
        return {('x', 1): 0.0, ('y', 1): 90.0, ('x', -1): 180.0, ('y', -1): -90.0}[
            (self.axis, self.sign)]


@dataclass(frozen=True)
class PushMove:
    """한 번 밀기: 방향 · 힘 · 벽까지 예상 거리."""
    direction: PushDirection
    force_n: float
    expect_mm: float

    def force_vector(self) -> list[float]:
        """set_desired_force 의 fd: 미는 방향 축에만 힘."""
        fd = [0.0] * 6
        fd[self.direction.index] = self.direction.sign * self.force_n
        return fd

    def selection(self) -> list[int]:
        """set_desired_force 의 dir: 미는 축만 힘 제어 (나머지는 순응)."""
        sel = [0] * 6
        sel[self.direction.index] = 1
        return sel

    def moved_mm(self, start_posx, now_posx) -> float:
        """시작점에서 미는 방향으로 간 거리 (반대로 가면 음수)."""
        i = self.direction.index
        return self.direction.sign * (float(now_posx[i]) - float(start_posx[i]))


@dataclass(frozen=True)
class PushConfig:
    """robot.yaml push."""
    default_force_n: float
    max_force_n: float
    contact_ratio: float
    wall_gap_mm: float
    distance_tol_mm: float
    max_extra_mm: float
    pusher_half_mm: float
    finger_clearance_mm: float
    push_depth_mm: float
    approach_above_mm: float
    timeout_s: float
    stiffness: tuple

    @classmethod
    def from_config(cls, cfg: dict) -> 'PushConfig':
        p = cfg['push']
        return cls(**{name: float(p[name]) for name in (
            'default_force_n', 'max_force_n', 'contact_ratio', 'wall_gap_mm', 'distance_tol_mm',
            'max_extra_mm', 'pusher_half_mm', 'finger_clearance_mm', 'push_depth_mm',
            'approach_above_mm', 'timeout_s')},
            stiffness=tuple(float(v) for v in p['stiffness']))

    def contact_force_n(self, move: PushMove) -> float:
        """이 반력 이상이면 닿음 (check_force_condition min). 마찰보다 커야 한다."""
        return move.force_n * self.contact_ratio

    def max_travel_mm(self, move: PushMove) -> float:
        """이만큼 밀려도 안 닿으면 벽이 없는 것."""
        return move.expect_mm + self.max_extra_mm


@dataclass(frozen=True)
class PushTask:
    """빈손 밀기 1번: 위 → 시작점(물건 옆) → 밀기 → 위로."""
    item_id: str
    above_posx: list[float]
    start_posx: list[float]
    move: PushMove


def item_push_force_n(cfg: dict, kind: str, pcfg: PushConfig) -> float:
    """물건별 미는 힘. items.<kind>.push_force_n → 없으면 기본값, 최대값으로 자름."""
    raw = cfg['items'].get(kind, {})
    return min(float(raw.get('push_force_n', pcfg.default_force_n)), pcfg.max_force_n)


def shift_along(posx, direction: PushDirection, mm: float) -> list[float]:
    """posx 를 미는 방향으로 mm 만큼 옮긴 자세 (음수면 반대쪽)."""
    moved = [float(v) for v in posx]
    moved[direction.index] += direction.sign * mm
    return moved


def judge_push(moved_mm: float, touched: bool, move: PushMove,
               pcfg: PushConfig) -> tuple[str, str] | None:
    """밀기 결과 판정. 성공이면 None, 실패면 (코드, 이유)."""
    if not touched:
        return 'PUSH_NO_WALL', (f'{moved_mm:.0f} mm 밀어도 닿지 않음 '
                                f'(최대 {pcfg.max_travel_mm(move):.0f}) → 상자 위치 확인')
    if moved_mm < move.expect_mm - pcfg.distance_tol_mm:
        return 'PUSH_BLOCKED', (f'{moved_mm:.0f} mm 에서 막힘 (예상 {move.expect_mm:.0f} ± '
                                f'{pcfg.distance_tol_mm:.0f}) → 마찰 · 옆 물건 확인')
    return None


def build_push_task(item: ItemSpec, floor_z_mm: float, move: PushMove, pcfg: PushConfig,
                    gcfg: GraspConfig) -> PushTask:
    """놓여 있는 물건(item, 바닥 floor_z)을 move 방향으로 미는 빈손 밀기 자세.

    시작점: 물건의 '벽 반대쪽' 옆면에서 손가락(두께 반 pusher_half)이 finger_clearance 떨어진 곳
    높이  : 손끝이 물건 윗면에서 push_depth 아래 (옆면 위쪽을 밀어 넘어지지 않게 너무 높지 않게)
    손목  : 손가락이 미는 방향과 수직으로 닫히게 (오므린 두 손가락이 나란히 옆면을 민다)
    """
    if pcfg.push_depth_mm >= item.height_mm:
        raise GraspError('PUSH_TOO_LOW', f'{item.name}: 밀 깊이 {pcfg.push_depth_mm:.0f} ≥ '
                                         f'높이 {item.height_mm:.0f}')
    d = move.direction
    half_along = item.length_mm / 2 if _length_along(item, d) else item.width_mm / 2
    behind = half_along + pcfg.pusher_half_mm + pcfg.finger_clearance_mm
    tip = tip_offset_mm(CLOSED_WIDTH_MM, gcfg)
    tip_z = max(floor_z_mm + item.height_mm - pcfg.push_depth_mm,
                floor_z_mm + MIN_TIP_ABOVE_FLOOR_MM)
    wrist = wrist_deg_for_close_dir(d.angle_deg + 90.0, gcfg)
    start = shift_along(tool_down_posx(*item.center_mm, tip_z + tip, wrist), d, -behind)
    above = list(start)
    above[2] = floor_z_mm + item.height_mm + pcfg.approach_above_mm + tip
    return PushTask(item.name, above, start, move)


def _length_along(item: ItemSpec, direction: PushDirection) -> bool:
    """물건 긴 변이 미는 축과 나란한가 (yaw 0° = 긴 변이 x 축)."""
    yaw = abs(item.yaw_deg) % 180.0
    along_x = yaw < 45.0 or yaw > 135.0
    return along_x == (direction.axis == 'x')
