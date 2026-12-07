"""상자 안 놓을 자리 → BASE 좌표의 놓을 자리(PlaceTarget). ROS · DSR_ROBOT2 를 import 하지 않는다.

상자 좌표계 (계획 파트 placement_min_corner_mm 과 같은 뜻)
  원점 = 상자 내부 바닥의 최소 모서리 (x 최소, y 최소), 축은 BASE 와 평행 (상자 yaw 0)
  min_corner_mm  : 놓였을 때 물건의 최소 모서리 (x, y)
  yaw_deg        : 0 = 긴 변이 상자 X 방향, 90 = 긴 변이 상자 Y 방향
  base_height_mm : 상자 바닥에서 물건이 놓일 바닥까지 (다른 물건 위에 놓을 때)

  BASE 중심 = 상자 내부 모서리 + min_corner + 놓인 크기 ÷ 2
  놓일 바닥 z = 상자 바닥 z + base_height
"""
from __future__ import annotations

from dataclasses import dataclass

from .task import ItemSpec, PlaceTarget


@dataclass(frozen=True)
class BoxSpec:
    """robot.yaml box."""
    inner_corner_mm: tuple[float, float]
    inner_size_mm: tuple[float, float, float]
    floor_z_mm: float
    wall_top_z_mm: float

    @classmethod
    def from_config(cls, cfg: dict) -> 'BoxSpec':
        return cls.from_dict(cfg['box'])

    @classmethod
    def from_dict(cls, box: dict) -> 'BoxSpec':
        """robot.yaml box 또는 other_boxes 의 한 항목."""
        return cls(tuple(float(v) for v in box['inner_corner_mm']),
                   tuple(float(v) for v in box['inner_mm']),
                   float(box['floor_z_mm']), float(box['wall_top_z_mm']))


def configured_boxes(cfg: dict) -> dict:
    """robot.yaml 에 실측해 둔 상자 전부 {box_id: 설정}. 기본 box 가 먼저."""
    boxes = {str(cfg['box'].get('id', 'default')): cfg['box']}
    for box_id, raw in (cfg.get('other_boxes') or {}).items():
        boxes[str(box_id)] = raw
    return boxes


@dataclass(frozen=True)
class BoxPlacement:
    """상자 안 물건 1개의 자리 (robot.yaml box_layout.placements 한 줄)."""
    name: str
    min_corner_mm: tuple[float, float]
    yaw_deg: float
    base_height_mm: float


def placements_from_config(cfg: dict) -> list[BoxPlacement]:
    """넣는 순서대로 (yaml 에 적힌 순서 = 큰 것 먼저)."""
    return [BoxPlacement(p['name'], tuple(float(v) for v in p['min_corner_mm']),
                         float(p['yaw_deg']), float(p['base_height_mm']))
            for p in cfg['box_layout']['placements']]


def placed_footprint_mm(item: ItemSpec, yaw_deg: float) -> tuple[float, float]:
    """놓였을 때 상자 X · Y 방향 크기. 0° 또는 90° 만 다룬다."""
    if round(yaw_deg) % 180 == 0:
        return item.length_mm, item.width_mm
    if round(yaw_deg) % 180 == 90:
        return item.width_mm, item.length_mm
    raise ValueError(f'상자 안 회전은 0° 또는 90° 만: {yaw_deg}')


def check_inside_box(item: ItemSpec, placement: BoxPlacement, box: BoxSpec) -> None:
    """물건이 상자 내부를 벗어나면 ValueError."""
    size_x, size_y = placed_footprint_mm(item, placement.yaw_deg)
    x0, y0 = placement.min_corner_mm
    top = placement.base_height_mm + item.height_mm
    inner_x, inner_y, inner_z = box.inner_size_mm
    if x0 < 0 or y0 < 0 or x0 + size_x > inner_x or y0 + size_y > inner_y or top > inner_z:
        raise ValueError(f'{item.name}: 상자 밖으로 나감 (x {x0}+{size_x}, y {y0}+{size_y},'
                         f' 높이 {top} / 내부 {box.inner_size_mm})')


def place_target_in_box(item: ItemSpec, placement: BoxPlacement, box: BoxSpec) -> PlaceTarget:
    """상자 안 자리 → BASE 기준 놓을 자리."""
    check_inside_box(item, placement, box)
    size_x, size_y = placed_footprint_mm(item, placement.yaw_deg)
    corner_x, corner_y = box.inner_corner_mm
    center = (corner_x + placement.min_corner_mm[0] + size_x / 2.0,
              corner_y + placement.min_corner_mm[1] + size_y / 2.0)
    return PlaceTarget(center_mm=center,
                       floor_z_mm=box.floor_z_mm + placement.base_height_mm,
                       yaw_deg=placement.yaw_deg)
