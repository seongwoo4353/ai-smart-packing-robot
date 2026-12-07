"""물건 정보 → 로봇 손(TCP) 자세 6개 계산. ROS · DSR_ROBOT2 를 import 하지 않는다.

계산식은 계획 파트 문서 `계획-제어_역할분담_TCP제어담당안` 4장 (grasp.plan_item_motion) 과 같다.
  파지 깊이   gd       = min(20, 0.6 × h)                     윗면에서 손가락이 내려가는 깊이
  집기 높이   grasp_z  = 바닥 z + (h − gd)                     TCP(손가락 끝) 높이
  놓기 높이   place_z  = 놓을 바닥 z + (h − gd) + 2            물건 바닥이 2 mm 떠 있을 때 열기
  접근점 높이 approach_z = 넘어야 할 것 + (h − gd) + 여유     쥔 물건 바닥이 장애물보다 여유만큼 위
              집는 쪽 · 놓는 쪽을 따로 계산한다 (거점 + 접근점 + 수직 통로 구조, motion_steps.py)

손목 각도 (두산 posx 의 A − C, transforms.py 설명 참고)
  손가락이 닫힐 방향 = 물건 yaw + 90° (짧은 변을 쥘 때) / 물건 yaw (긴 변을 쥘 때, grip_axis='length')
  놓을 때 닫힐 방향  = PlaceTarget.grip_close_deg (계획 grip_axis_in_box), 없으면 놓일 yaw + 90°
  손목 각도          = 닫힐 방향 − (손목 0° 일 때 손가락이 닫히는 방향)   → (−90°, 90°] 로 접음
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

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
    finger_thickness_mm: float = 10.0
    finger_width_mm: float = 20.0
    approach_open_margin_mm: float = 0.0    # 집으러 갈 때 벌림 여유 (0 이면 open_margin 과 같음)
    # RG2 손끝 길이 (벌림 폭에 따라 달라짐). finger_length_closed_mm 가 0 이면 보정 안 함
    tcp_length_mm: float = 206.0            # TP 에 등록된 TCP Z (robot.tcp_offset_mm)
    finger_length_closed_mm: float = 0.0    # 폭 0 (오므림) 일 때 장착면 → 손끝
    finger_link_radius_mm: float = 55.0     # RG2 손가락 링크 반지름 (OnRobot 매뉴얼 도면)
    finger_pivot_gap_mm: float = 4.6        # 두 링크 회전 중심 간격 (매뉴얼 도면)
    # 집는 쪽 손끝 보정 기준: 'grip' = 쥐었을 때 폭 (닫으며 손끝이 내려온다고 봄)
    #                         'open' = 내려갈 때 벌린 폭 (벌린 상태에서 이미 잡을 높이에 둠)
    pick_compensation: str = 'grip'
    # 물건별로 잡는 높이(grasp)만 올림 (상품 ID → mm). robot.yaml items.<종류>.grasp_raise_mm
    grasp_raise_by_product: dict = field(default_factory=dict)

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
            finger_thickness_mm=float(gripper.get('finger_thickness_mm', 10.0)),
            finger_width_mm=float(gripper.get('finger_width_mm', 20.0)),
            approach_open_margin_mm=float(gripper.get('approach_open_margin_mm', 0.0)),
            tcp_length_mm=float(cfg['robot']['tcp_offset_mm'][2]),
            finger_length_closed_mm=float(gripper.get('finger_length_closed_mm', 0.0)),
            finger_link_radius_mm=float(gripper.get('finger_link_radius_mm', 55.0)),
            finger_pivot_gap_mm=float(gripper.get('finger_pivot_gap_mm', 4.6)),
            pick_compensation=str(gripper.get('pick_compensation', 'grip')),
            grasp_raise_by_product={str(raw['product_id']): float(raw['grasp_raise_mm'])
                                    for raw in cfg.get('items', {}).values()
                                    if 'grasp_raise_mm' in raw},
        )

    def grasp_raise_for(self, product_id: str) -> float:
        """이 상품을 잡는 높이를 얼마나 올릴지 (없으면 0)."""
        return self.grasp_raise_by_product.get(product_id, 0.0)


# ---------------------------------------------------------------- 그리퍼 폭
def grip_width_mm(item: ItemSpec, cfg: GraspConfig) -> float:
    """쥐는 변(기본 짧은 변)의 길이. 벌림 폭(잡는 폭 + 여유)이 최대 벌림을 넘으면 집을 수 없다."""
    width = item.grip_span_mm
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


# ---------------------------------------------------------------- RG2 손끝 길이
def fingertip_length_mm(width_mm: float, cfg: GraspConfig) -> float:
    """벌림 폭 width 일 때 장착면 → 손끝 Z 거리. RG2 손가락은 원호로 움직여 벌릴수록 짧아진다.

        h(w) = √(R² − ((w − g) / 2)²),  길이(w) = 길이(0) + h(w) − h(0)
        R = 링크 반지름 55, g = 회전 중심 간격 4.6 (OnRobot 매뉴얼 도면: 0 → 110 에서 39.2 mm 짧아짐)
    """
    r, g = cfg.finger_link_radius_mm, cfg.finger_pivot_gap_mm
    w = min(max(width_mm, 0.0), cfg.max_open_mm)

    def h(x):
        return math.sqrt(max(r * r - ((x - g) / 2.0) ** 2, 0.0))
    return cfg.finger_length_closed_mm + h(w) - h(0.0)


def tip_offset_mm(width_mm: float, cfg: GraspConfig) -> float:
    """TCP 명령 z − 실제 손끝 z (그 폭으로 쥐고 있을 때). 보정을 안 쓰면 0.

    로봇은 손끝이 장착면에서 tcp_length(206) 아래라고 알고 움직인다. 실제 손끝은 fingertip_length(w).
    손끝을 z 에 두려면 TCP 를 z + (fingertip_length(w) − tcp_length) 에 명령한다.
    예) 빼빼로 85 mm: 197.6 − 206 = −8.4 → 8.4 mm 더 내려감, 오레오 50 mm: 210.1 − 206 = +4.1
    """
    if cfg.finger_length_closed_mm <= 0.0:
        return 0.0
    return fingertip_length_mm(width_mm, cfg) - cfg.tcp_length_mm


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
    return wrist_deg_for_close_dir(item_yaw_deg + 90.0, cfg)


def wrist_deg_for_close_dir(close_dir_deg: float, cfg: GraspConfig) -> float:
    """손가락이 close_dir 방향(BASE 각도)으로 닫히게 하는 손목 각도."""
    return fold_parallel_wrist(close_dir_deg - cfg.finger_close_dir_at_wrist0_deg)


def pick_close_dir_deg(item: ItemSpec) -> float:
    """집을 때 손가락이 닫히는 방향: 짧은 변을 쥐면 yaw + 90°, 긴 변을 쥐면 yaw."""
    return item.yaw_deg + (0.0 if item.grip_axis == 'length' else 90.0)


def place_close_dir_deg(place: PlaceTarget) -> float:
    """놓을 때 손가락이 닫힌 방향."""
    return place.yaw_deg + 90.0 if place.grip_close_deg is None else place.grip_close_deg


# ---------------------------------------------------------------- 자세 6개
def build_pick_place_task(item: ItemSpec, place: PlaceTarget, pick_obstacle_top_mm: float,
                          place_obstacle_top_mm: float, cfg: GraspConfig,
                          pick_hub: str = 'table_hub',
                          place_hub: str = 'table_hub',
                          approach_open_mm: float | None = None,
                          release_open_mm: float | None = None) -> PickPlaceTask:
    """물건 1개를 집어서 place 에 놓는 6단계 자세를 만든다.

    pick_obstacle_top_mm : 집는 자리 주변에서 넘어야 할 가장 높은 곳 (작업대 위 물건 윗면)
    place_obstacle_top_mm: 놓는 자리에서 넘어야 할 가장 높은 곳 (상자 벽 윗면 등)
    pre_grasp · lift = 집는 쪽 접근점, pre_place · retreat = 놓는 쪽 접근점 (높이를 따로 계산)
    approach_open_mm: 집으러 내려갈 때 벌림 (없으면 쥐는 폭 + 여유). 계획 gripper_open_width_mm
    release_open_mm : 놓을 때 벌림 (없으면 쥐는 폭 + 여유). 계획 gripper_release_width_mm
    """
    grip = grip_width_mm(item, cfg)
    h = item.height_mm
    pick_x, pick_y = item_grip_xy_mm(item)
    place_x, place_y = place.grip_xy_mm or place.center_mm
    pick_wrist = wrist_deg_for_close_dir(pick_close_dir_deg(item), cfg)
    place_wrist = wrist_deg_for_close_dir(place_close_dir_deg(place), cfg)
    pick_approach_z = transit_z_mm(pick_obstacle_top_mm, h, cfg)
    place_approach_z = transit_z_mm(place_obstacle_top_mm, h, cfg)
    # 쥐고 있는 동안 손끝 길이는 쥐는 폭 기준 → 모든 자세를 같은 만큼 올리거나 내린다 (수직 통로 유지)
    # 놓는 쪽: 쥐고 있으니 쥐는 폭 기준. 집는 쪽: pick_compensation 에 따라 쥐는 폭 또는 벌린 폭 기준
    default_open = open_width_mm(grip, cfg)
    margin = cfg.approach_open_margin_mm or cfg.open_margin_mm
    approach_w = _clamp_open(approach_open_mm, grip, min(grip + margin, cfg.max_open_mm), cfg)
    tip = tip_offset_mm(grip, cfg)
    pick_tip = tip_offset_mm(approach_w, cfg) if cfg.pick_compensation == 'open' else tip
    pick_approach_z += pick_tip
    place_approach_z += tip
    raise_mm = cfg.grasp_raise_for(item.product_id)      # 물건별 잡는 높이 올림 (실물 조정)
    grasp_z = tcp_z_for_floor(cfg.table_z_mm, h, cfg) + pick_tip + raise_mm
    place_z = tcp_z_for_floor(place.floor_z_mm, h, cfg) + cfg.release_gap_mm + tip

    poses = {
        'pre_grasp': tool_down_posx(pick_x, pick_y, pick_approach_z, pick_wrist),
        'grasp': tool_down_posx(pick_x, pick_y, grasp_z, pick_wrist),
        'lift': tool_down_posx(pick_x, pick_y, pick_approach_z, pick_wrist),
        'pre_place': tool_down_posx(place_x, place_y, place_approach_z, place_wrist),
        'place': tool_down_posx(place_x, place_y, place_z, place_wrist),
        'retreat': tool_down_posx(place_x, place_y, place_approach_z, place_wrist),
    }
    return PickPlaceTask(item_id=item.name, product_id=item.product_id, poses=poses,
                         open_width_mm=approach_w,
                         grip_width_mm=grip,
                         grip_force_n=item.grip_force_n or cfg.grip_force_default_n,
                         pick_hub=pick_hub, place_hub=place_hub,
                         release_width_mm=_clamp_open(release_open_mm, grip, default_open, cfg),
                         tip_offset_mm=tip, pick_tip_offset_mm=pick_tip)


def _clamp_open(wanted: float | None, grip: float, default: float, cfg: GraspConfig) -> float:
    """벌림 폭: 없거나 0 이면 기본값, 쥐는 폭보다 좁으면 기본값, 최대 벌림을 넘으면 최대."""
    if not wanted or wanted <= grip:
        return default
    return min(float(wanted), cfg.max_open_mm)


def item_grip_xy_mm(item: ItemSpec) -> tuple[float, float]:
    """집을 때 TCP 수평 위치 = 바닥면 중심 + (물건 yaw 로 돌린) 쥐는 점 오프셋."""
    dx, dy = item.grip_offset_mm
    yaw = math.radians(item.yaw_deg)
    cx, cy = item.center_mm
    return (cx + dx * math.cos(yaw) - dy * math.sin(yaw),
            cy + dx * math.sin(yaw) + dy * math.cos(yaw))


def put_back_target(item: ItemSpec, cfg: GraspConfig) -> PlaceTarget:
    """집기 시험용: 집은 자리에 그대로 다시 내려놓는다 (쥔 점 그대로)."""
    return PlaceTarget(center_mm=item.center_mm, floor_z_mm=cfg.table_z_mm, yaw_deg=item.yaw_deg,
                       grip_xy_mm=item_grip_xy_mm(item))


# ---------------------------------------------------------------- 작업대에서 벌린 손가락 자리
def fingers_clear_on_table(item: ItemSpec, others: list[ItemSpec], open_mm: float,
                           cfg: GraspConfig) -> list[str]:
    """open_mm 로 벌리고 내려갈 때 손가락이 닿는 옆 물건 이름 목록 (비면 괜찮음).

    손가락 한쪽 = 닫히는 방향으로 [open/2, open/2 + 두께], 옆 방향으로 손가락 폭.
    손가락 끝은 (물건 높이 − 파지 깊이) 까지 내려가므로, 그보다 높은 옆 물건만 본다.
    """
    close = math.radians(pick_close_dir_deg(item))
    u = (math.cos(close), math.sin(close))
    v = (-u[1], u[0])
    gx, gy = item_grip_xy_mm(item)
    tip_height = item.height_mm - grasp_depth_mm(item.height_mm, cfg)
    mid = open_mm / 2.0 + cfg.finger_thickness_mm / 2.0
    half = (cfg.finger_thickness_mm / 2.0, cfg.finger_width_mm / 2.0)
    hits = []
    for other in others:
        if other.name == item.name or other.height_mm <= tip_height:
            continue
        o_yaw = math.radians(other.yaw_deg)
        o_axes = ((math.cos(o_yaw), math.sin(o_yaw)), (-math.sin(o_yaw), math.cos(o_yaw)))
        o_half = (other.length_mm / 2.0, other.width_mm / 2.0)
        for side in (-1.0, 1.0):
            finger_center = (gx + side * mid * u[0], gy + side * mid * u[1])
            if _rects_overlap(finger_center, (u, v), half, other.center_mm, o_axes, o_half):
                hits.append(other.name)
                break
    return hits


def _rects_overlap(c1, axes1, half1, c2, axes2, half2) -> bool:
    """돌아간 직사각형 2개가 겹치는지 (분리축 검사)."""
    d = (c2[0] - c1[0], c2[1] - c1[1])
    for axis in (*axes1, *axes2):
        r1 = sum(h * abs(a[0] * axis[0] + a[1] * axis[1]) for a, h in zip(axes1, half1))
        r2 = sum(h * abs(a[0] * axis[0] + a[1] * axis[1]) for a, h in zip(axes2, half2))
        if abs(d[0] * axis[0] + d[1] * axis[1]) >= r1 + r2:
            return False
    return True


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
