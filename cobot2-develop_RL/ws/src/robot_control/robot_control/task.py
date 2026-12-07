"""제어 내부 데이터 형식.

입력이 무엇이든 (지금: robot.yaml 고정값 / 나중: 계획 파트 /pack Goal) 이 형식으로 바꾼 뒤 실행한다.
그래서 계획 메시지 형식이 바뀌어도 '변환 함수'만 고치면 되고, 움직이는 코드는 그대로 쓴다.

  고정값(items) ──▶ ItemSpec ──grasp_geometry──▶ PickPlaceTask ──▶ 안전 검사 ──▶ 실행
  인지 SceneObject ─(perception_adapter)─▶ ItemSpec ─┘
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
    kind      : robot.yaml items 의 키 (oreo · pepero · mychew · monshell). 상자 자리 · 쥐는 힘을 찾을 때 쓴다
                고정값이면 name 과 같고, 인지 결과면 name = instance_id, kind = 상품 종류
    grip_axis : 어느 변을 쥐는지. 'width' = 짧은 변 (기본, 손가락이 긴 변과 90° 로 닫힘)
                'length' = 긴 변 (손가락이 긴 변 방향으로 닫힘). 계획 PackingItem.grip_axis_on_object
    grip_offset_mm: 쥐는 점 − 바닥면 중심, 물건 좌표 (긴 변 방향, 짧은 변 방향) mm.
                    계획이 무게중심 쪽을 쥐라고 할 때 (use_grip_point). 기본 (0, 0) = 중심을 쥠
    grasp_pose   : 자세별 실물 시험에서 카메라로 판정한 안정 자세 이름. 빈 값이면 기존 경로.
    """
    name: str
    product_id: str
    size_mm: tuple[float, float, float]
    center_mm: tuple[float, float]
    yaw_deg: float = 0.0
    grip_force_n: float = 0.0
    kind: str = ''
    grip_axis: str = 'width'
    grip_offset_mm: tuple[float, float] = (0.0, 0.0)
    grasp_pose: str = ''

    @property
    def length_mm(self) -> float:
        return self.size_mm[0]

    @property
    def width_mm(self) -> float:
        return self.size_mm[1]

    @property
    def height_mm(self) -> float:
        return self.size_mm[2]

    @property
    def grip_span_mm(self) -> float:
        """손가락 사이에 들어갈 폭 (쥐는 변의 길이)."""
        return self.length_mm if self.grip_axis == 'length' else self.width_mm


@dataclass(frozen=True)
class PlaceTarget:
    """놓을 자리 (BASE 좌표계).

    center_mm : 놓일 바닥면 중심 (x, y) mm
    floor_z_mm: 놓일 바닥 높이 mm (작업면, 상자 바닥, 또는 아래 물건 윗면)
    yaw_deg   : 놓였을 때 긴 변이 BASE X 축과 이루는 각 deg
    grip_close_deg: 놓을 때 손가락이 닫힌 방향 (BASE 각도). None 이면 yaw + 90 (짧은 변을 쥔 채 놓음)
                    계획 /pack 이면 grip_axis_in_box 로 정한다 ('x' = 상자 x 축, 'y' = 상자 y 축)
    grip_xy_mm: 놓을 때 TCP 수평 위치 (BASE). None 이면 center_mm (계획 grip_point_place_mm)
    """
    center_mm: tuple[float, float]
    floor_z_mm: float
    yaw_deg: float = 0.0
    grip_close_deg: float | None = None
    grip_xy_mm: tuple[float, float] | None = None


@dataclass
class PickPlaceTask:
    """제어가 실행할 물건 1개 분량의 일.

    poses        : POSE_STAGES 각 단계의 두산 posx [x, y, z, A, B, C] (mm, deg)
    open_width_mm: 집으러 내려갈 때 그리퍼를 벌릴 폭
    release_width_mm: 놓을 때 벌릴 폭 (0 이면 open_width_mm). 상자 안 옆 물건 · 벽에 손가락이 안 닿게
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
    release_width_mm: float = 0.0
    tip_offset_mm: float = 0.0       # TCP 명령 z − 실제 손끝 z (RG2 벌림에 따른 손끝 길이 보정, grasp_geometry)
    pick_tip_offset_mm: float | None = None   # 집는 쪽 (pre_grasp · grasp · lift) 만 다를 때. None = 위와 같음

    def tip_offset_for(self, stage: str) -> float:
        """그 단계의 TCP − 손끝 차이 (안전 검사에서 실제 손끝 높이를 구할 때)."""
        if stage in ('pre_grasp', 'grasp', 'lift') and self.pick_tip_offset_mm is not None:
            return self.pick_tip_offset_mm
        return self.tip_offset_mm
    grip_force_n: float = 0.0
    pick_hub: str = 'table_hub'
    place_hub: str = 'table_hub'
    tool_tilt_deg: float = 0.0    # 감독 시험에서만 허용할 손목 기울기

    @property
    def place_open_mm(self) -> float:
        """놓을 때 실제로 벌릴 폭."""
        return self.release_width_mm or self.open_width_mm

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
            kind=name,
        )
    return specs
