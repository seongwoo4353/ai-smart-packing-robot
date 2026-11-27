"""제어 내부 데이터 형식.

입력이 무엇이든 (지금: robot.yaml 고정값 / 나중: 계획 파트 /pack Goal) 이 형식으로 바꾼 뒤 실행한다.
그래서 계획 메시지 형식이 바뀌어도 '변환 함수'만 고치면 되고, 움직이는 코드는 그대로 쓴다.

  고정값(items) ──▶ ItemSpec ──grasp_geometry──▶ PickPlaceTask ──▶ 안전 검사 ──▶ 실행
  /pack Goal ─────────────── (10단계 변환 함수) ──▶ PickPlaceTask ─┘
"""
from __future__ import annotations

from dataclasses import dataclass, field

# 물건 1개를 집어서 놓는 6단계 자세. 이름과 순서는 계획 파트 PackingItem 의 *_pose 와 같다.
POSE_STAGES = ('pre_grasp', 'grasp', 'lift', 'pre_place', 'place', 'retreat')


@dataclass(frozen=True)
class ItemSpec:
    """작업대 위 물건 1개 (인지 결과 또는 고정값).

    size_mm   : (긴 변, 짧은 변, 높이) mm. 놓인 그대로의 높이
    center_mm : 바닥면 중심 (x, y) mm, BASE 좌표계
    yaw_deg   : 긴 변이 BASE X 축과 이루는 각 deg
    grip_force_n: 쥐는 힘 N. 0 이면 그리퍼 기본값을 쓴다 (지금은 물건별 고정값)
    """
    name: str
    product_id: str
    size_mm: tuple[float, float, float]
    center_mm: tuple[float, float]
    yaw_deg: float = 0.0
    grip_force_n: float = 0.0

    @property
    def length_mm(self) -> float:
        return self.size_mm[0]

    @property
    def width_mm(self) -> float:
        return self.size_mm[1]

    @property
    def height_mm(self) -> float:
        return self.size_mm[2]


@dataclass(frozen=True)
class PlaceTarget:
    """놓을 자리 (BASE 좌표계).

    center_mm : 놓일 바닥면 중심 (x, y) mm
    floor_z_mm: 놓일 바닥 높이 mm (작업면, 상자 바닥, 또는 아래 물건 윗면)
    yaw_deg   : 놓였을 때 긴 변이 BASE X 축과 이루는 각 deg
    """
    center_mm: tuple[float, float]
    floor_z_mm: float
    yaw_deg: float = 0.0


@dataclass
class PickPlaceTask:
    """제어가 실행할 물건 1개 분량의 일.

    poses        : POSE_STAGES 각 단계의 두산 posx [x, y, z, A, B, C] (mm, deg)
    open_width_mm: 접근할 때 그리퍼를 벌릴 폭
    grip_width_mm: 잡았을 때 예상 폭 (잡기 확인 기준)
    grip_force_n : 쥐는 힘
    pick_hub     : 집으러 갈 때 지나는 거점 이름 (robot.yaml waypoints)
    place_hub    : 놓으러 갈 때 지나는 거점 이름. pick_hub 와 다르면 거점 사이를 movej 로 이동
    """
    item_id: str
    product_id: str
    poses: dict[str, list[float]] = field(default_factory=dict)
    open_width_mm: float = 0.0
    grip_width_mm: float = 0.0
    grip_force_n: float = 0.0
    pick_hub: str = 'table_hub'
    place_hub: str = 'table_hub'

    def ordered_poses(self) -> list[tuple[str, list[float]]]:
        """실행 순서대로 (단계 이름, posx) 목록."""
        return [(stage, self.poses[stage]) for stage in POSE_STAGES]


def items_from_config(cfg: dict) -> dict[str, ItemSpec]:
    """robot.yaml 의 items 섹션 → {이름: ItemSpec}."""
    specs = {}
    for name, raw in cfg['items'].items():
        specs[name] = ItemSpec(
            name=name,
            product_id=raw['product_id'],
            size_mm=tuple(float(v) for v in raw['size_mm']),
            center_mm=tuple(float(v) for v in raw['center_mm']),
            yaw_deg=float(raw.get('yaw_deg', 0.0)),
            grip_force_n=float(raw.get('grip_force_n', 0.0)),
        )
    return specs
