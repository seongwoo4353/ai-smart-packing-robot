"""물건 정보 → 로봇 손(TCP) 자세 6개 계산. ROS · DSR_ROBOT2 를 import 하지 않는다.

계산식은 계획 파트 문서 `계획-제어_역할분담_TCP제어담당안` 4장 (grasp.plan_item_motion) 과 같다.
  파지 깊이   gd       = min(20, 0.6 × h)                     윗면에서 손가락이 내려가는 깊이
  집기 높이   grasp_z  = 바닥 z + (h − gd)                     TCP(손가락 끝) 높이
  놓기 높이   place_z  = 놓을 바닥 z + (h − gd) + 2            물건 바닥이 2 mm 떠 있을 때 열기
  접근점 높이 approach_z = 넘어야 할 것 + (h − gd) + 여유     쥔 물건 바닥이 장애물보다 여유만큼 위
              집는 쪽 · 놓는 쪽을 따로 계산한다 (거점 + 접근점 + 수직 통로 구조, motion_steps.py)

손목 각도 (두산 posx 의 A − C, transforms.py 설명 참고)
  손가락이 닫힐 방향 = 물건 yaw + 90° (짧은 변을 쥘 때)
  손목 각도          = 닫힐 방향 − (손목 0° 일 때 손가락이 닫히는 방향)   → (−90°, 90°] 로 접음
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .task import ItemSpec, PickPlaceTask, PlaceTarget
from .transforms import fold_parallel_wrist, tool_down_posx


class GraspError(Exception):
    """이 물건은 이 그리퍼로 위에서 집을 수 없다."""

    def __init__(self, code: str, message: str):
        super().__init__(f'{code}: {message}')
        self.code = code


@dataclass(frozen=True)
class GraspConfig:
    """자세 계산에 필요한 값 (robot.yaml 의 table · gripper · motion)."""
    table_z_mm: float
    max_open_mm: float
    min_grip_mm: float
    open_margin_mm: float
    grasp_depth_max_mm: float
    grasp_depth_ratio: float
    approach_clearance_mm: float
    release_gap_mm: float
    finger_close_dir_at_wrist0_deg: float
    grip_force_default_n: float

    @classmethod
    def from_config(cls, cfg: dict) -> 'GraspConfig':
        gripper, motion = cfg['gripper'], cfg['motion']
        return cls(
            table_z_mm=float(cfg['table']['z_mm']),
            max_open_mm=float(gripper['max_open_mm']),
            min_grip_mm=float(gripper['min_grip_mm']),
            open_margin_mm=float(gripper['open_margin_mm']),
            grasp_depth_max_mm=float(gripper['grasp_depth_max_mm']),
            grasp_depth_ratio=float(gripper['grasp_depth_ratio']),
            approach_clearance_mm=float(cfg['approach']['clearance_mm']),
            release_gap_mm=float(motion['release_gap_mm']),
            finger_close_dir_at_wrist0_deg=float(gripper['finger_close_dir_at_wrist0_deg']),
            grip_force_default_n=float(gripper['grip_force_default_n']),
        )


# ---------------------------------------------------------------- 그리퍼 폭
def grip_width_mm(item: ItemSpec, cfg: GraspConfig) -> float:
    """짧은 변을 쥔다. 벌림 폭(잡는 폭 + 여유)이 최대 벌림을 넘으면 집을 수 없다."""
    width = item.width_mm
    if width < cfg.min_grip_mm:
        raise GraspError('GRIP_WIDTH_TOO_SMALL',
                         f'{item.name}: 잡는 폭 {width:.0f} mm < 최소 {cfg.min_grip_mm:.0f}')
    if width + cfg.open_margin_mm > cfg.max_open_mm:
        raise GraspError('GRIP_WIDTH_EXCEEDED',
                         f'{item.name}: 잡는 폭 {width:.0f} + 여유 {cfg.open_margin_mm:.0f}'
                         f' > 최대 벌림 {cfg.max_open_mm:.0f} mm')
    return width


def open_width_mm(grip_width: float, cfg: GraspConfig) -> float:
    """접근할 때 벌릴 폭."""
    return min(grip_width + cfg.open_margin_mm, cfg.max_open_mm)


# ---------------------------------------------------------------- 높이
def grasp_depth_mm(height_mm: float, cfg: GraspConfig) -> float:
    """윗면에서 손가락 끝이 내려가는 깊이. 얇은 물건은 높이의 60% 까지만."""
    return min(cfg.grasp_depth_max_mm, cfg.grasp_depth_ratio * height_mm)


def tcp_z_for_floor(floor_z_mm: float, height_mm: float, cfg: GraspConfig) -> float:
    """물건 바닥이 floor_z 에 있을 때 쥐고 있는 TCP 높이."""
    return floor_z_mm + height_mm - grasp_depth_mm(height_mm, cfg)


def transit_z_mm(obstacle_top_mm: float, height_mm: float, cfg: GraspConfig) -> float:
    """물건을 쥔 채 이동할 높이: 물건 바닥이 가장 높은 장애물보다 approach_clearance 위."""
    return tcp_z_for_floor(obstacle_top_mm, height_mm, cfg) + cfg.approach_clearance_mm


# ---------------------------------------------------------------- 손목 각도
def wrist_deg_for_item(item_yaw_deg: float, cfg: GraspConfig) -> float:
    """짧은 변을 쥐도록 손목 각도를 정한다 (손가락 닫힘 방향 = 물건 yaw + 90°)."""
    close_dir = item_yaw_deg + 90.0
    return fold_parallel_wrist(close_dir - cfg.finger_close_dir_at_wrist0_deg)


# ---------------------------------------------------------------- 자세 6개
def build_pick_place_task(item: ItemSpec, place: PlaceTarget, pick_obstacle_top_mm: float,
                          place_obstacle_top_mm: float, cfg: GraspConfig,
                          pick_hub: str = 'table_hub',
                          place_hub: str = 'table_hub') -> PickPlaceTask:
    """물건 1개를 집어서 place 에 놓는 6단계 자세를 만든다.

    pick_obstacle_top_mm : 집는 자리 주변에서 넘어야 할 가장 높은 곳 (작업대 위 물건 윗면)
    place_obstacle_top_mm: 놓는 자리에서 넘어야 할 가장 높은 곳 (상자 벽 윗면 등)
    pre_grasp · lift = 집는 쪽 접근점, pre_place · retreat = 놓는 쪽 접근점 (높이를 따로 계산)
    """
    grip = grip_width_mm(item, cfg)
    h = item.height_mm
    pick_x, pick_y = item.center_mm
    place_x, place_y = place.center_mm
    pick_wrist = wrist_deg_for_item(item.yaw_deg, cfg)
    place_wrist = wrist_deg_for_item(place.yaw_deg, cfg)
    pick_approach_z = transit_z_mm(pick_obstacle_top_mm, h, cfg)
    place_approach_z = transit_z_mm(place_obstacle_top_mm, h, cfg)
    grasp_z = tcp_z_for_floor(cfg.table_z_mm, h, cfg)
    place_z = tcp_z_for_floor(place.floor_z_mm, h, cfg) + cfg.release_gap_mm

    poses = {
        'pre_grasp': tool_down_posx(pick_x, pick_y, pick_approach_z, pick_wrist),
        'grasp': tool_down_posx(pick_x, pick_y, grasp_z, pick_wrist),
        'lift': tool_down_posx(pick_x, pick_y, pick_approach_z, pick_wrist),
        'pre_place': tool_down_posx(place_x, place_y, place_approach_z, place_wrist),
        'place': tool_down_posx(place_x, place_y, place_z, place_wrist),
        'retreat': tool_down_posx(place_x, place_y, place_approach_z, place_wrist),
    }
    return PickPlaceTask(item_id=item.name, product_id=item.product_id, poses=poses,
                         open_width_mm=open_width_mm(grip, cfg), grip_width_mm=grip,
                         grip_force_n=item.grip_force_n or cfg.grip_force_default_n,
                         pick_hub=pick_hub, place_hub=place_hub)


def put_back_target(item: ItemSpec, cfg: GraspConfig) -> PlaceTarget:
    """집기 시험용: 집은 자리에 그대로 다시 내려놓는다."""
    return PlaceTarget(center_mm=item.center_mm, floor_z_mm=cfg.table_z_mm, yaw_deg=item.yaw_deg)


def footprint_bounds(item: ItemSpec) -> tuple[float, float, float, float]:
    """물건 바닥면을 감싸는 축 정렬 사각형 (x_min, x_max, y_min, y_max). yaw 로 돌린 것까지 감쌈."""
    yaw = math.radians(item.yaw_deg)
    half_x = abs(item.length_mm / 2 * math.cos(yaw)) + abs(item.width_mm / 2 * math.sin(yaw))
    half_y = abs(item.length_mm / 2 * math.sin(yaw)) + abs(item.width_mm / 2 * math.cos(yaw))
    cx, cy = item.center_mm
    return cx - half_x, cx + half_x, cy - half_y, cy + half_y


def footprint_gap_mm(a: ItemSpec, b: ItemSpec) -> float:
    """두 물건 바닥면 사이 가장 가까운 거리 (겹치면 0)."""
    ax0, ax1, ay0, ay1 = footprint_bounds(a)
    bx0, bx1, by0, by1 = footprint_bounds(b)
    dx = max(bx0 - ax1, ax0 - bx1, 0.0)
    dy = max(by0 - ay1, ay0 - by1, 0.0)
    return math.hypot(dx, dy)


def local_obstacle_top_mm(item: ItemSpec, items: list[ItemSpec], cfg: GraspConfig,
                          neighbor_gap_mm: float) -> float:
    """집는 자리 수직 통로 근처(neighbor_gap_mm 안)의 다른 물건 중 가장 높은 윗면.

    물건을 들어 올릴 때는 바로 옆 물건만 넘으면 된다. 먼 물건은 거점 사이 이동에서 넘는다.
    """
    top = cfg.table_z_mm
    for other in items:
        if other.name != item.name and footprint_gap_mm(item, other) <= neighbor_gap_mm:
            top = max(top, cfg.table_z_mm + other.height_mm)
    return top


def table_obstacle_top_mm(items: list[ItemSpec], cfg: GraspConfig) -> float:
    """작업대 위 물건 중 가장 높은 윗면."""
    return cfg.table_z_mm + max((it.height_mm for it in items), default=0.0)
