"""인지 결과(SceneObject) → 제어 내부 형식(ItemSpec). ROS · DSR_ROBOT2 를 import 하지 않는다.

SceneObject (packing_interfaces/msg, 인지 → 계획 · 제어)
  pose          : 물체 중심 위치 (m) + 쿼터니언. 물체 로컬 x = 긴 변(length), y = 짧은 변(width), z = 높이
  dimensions_m  : [선택] 로컬 x, y, z 크기 (m). 0 이면 robot.yaml items 의 size_mm 를 쓴다
  frame_id      : 비어 있으면 응답 header.frame_id. 선반 좌표계 shelf = 로봇 BASE 로 가정 [제안]

바꾸는 규칙
  1. 상품 이름 : product_id → robot.yaml items 의 product_id 와 같은 것. 없으면 product_aliases,
                 그래도 없으면 class_name 으로 같은 순서로 찾는다
  2. 위치      : m → mm. 바닥면 중심 (x, y) = 물체 중심 (x, y)
  3. 회전      : 쿼터니언 → 회전행렬. 위를 보는 로컬 축 = 높이, 남은 두 축 중 긴 쪽 = 긴 변,
                 yaw = 긴 변이 BASE X 축과 이루는 각 (−90°, 90°] (상자는 180° 돌려도 같음)
  4. 기울기    : 위를 보는 축이 수직에서 15° 넘게 기울면 집지 않음 (BAD_POSE)

이 파일은 msg 타입을 몰라도 된다 (속성 이름만 맞으면 됨) → 로봇 · ROS 없이 pytest 로 시험한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .task import ItemSpec
from .transforms import fold_parallel_wrist, quat_to_matrix

MAX_TILT_DEG = 15.0


class PerceptionError(Exception):
    """이 인식 결과로는 집을 수 없다."""

    def __init__(self, code: str, message: str):
        super().__init__(f'{code}: {message}')
        self.code = code


@dataclass(frozen=True)
class PerceptionConfig:
    """robot.yaml 의 perception · items · table."""
    min_confidence: float
    accepted_frames: tuple[str, ...]
    center_z_warn_mm: float
    aliases: dict
    items: dict                    # robot.yaml items 원본 (키 → product_id · size_mm · grip_force_n)
    table_z_mm: float

    @classmethod
    def from_config(cls, cfg: dict) -> 'PerceptionConfig':
        p = cfg['perception']
        return cls(
            min_confidence=float(p['min_confidence']),
            accepted_frames=tuple(str(f) for f in p['accepted_frames']),
            center_z_warn_mm=float(p['center_z_warn_mm']),
            aliases=dict(p.get('product_aliases') or {}),
            items=cfg['items'],
            table_z_mm=float(cfg['table']['z_mm']),
        )


# ---------------------------------------------------------------- 1. 상품 이름
def resolve_kind(product_id: str, class_name: str, pcfg: PerceptionConfig) -> tuple[str, str]:
    """(robot.yaml items 키, 상품 DB product_id). 모르는 상품이면 PerceptionError."""
    key_of = {str(raw['product_id']): key for key, raw in pcfg.items.items()}
    for name in (product_id, class_name):
        name = (name or '').strip()
        if not name:
            continue
        db_id = name if name in key_of else pcfg.aliases.get(name, pcfg.aliases.get(name.lower()))
        if db_id in key_of:
            return key_of[db_id], db_id
    raise PerceptionError('UNKNOWN_PRODUCT',
                          f'product_id {product_id!r} · class_name {class_name!r} 를 '
                          f'robot.yaml 에서 못 찾음')


# ---------------------------------------------------------------- 3. 회전 → 크기 · yaw
@dataclass(frozen=True)
class Footprint:
    """물체가 작업대 위에 놓인 모양 (BASE 기준)."""
    size_mm: tuple[float, float, float]     # (긴 변, 짧은 변, 높이)
    yaw_deg: float                          # 긴 변 방향 (−90°, 90°]
    long_axis: int                          # 긴 변이 물체 로컬 몇 번 축인지 (0 = x(length), 1 = y, 2 = z)
    short_axis: int
    up_axis: int                            # 위를 보는 로컬 축


def footprint_axes(rot: np.ndarray, local_dims_mm: tuple[float, float, float]) -> Footprint:
    """물체 회전행렬 + 로컬 크기 → Footprint. rot 의 열 i = 물체 로컬 축 i 가 BASE 에서 가리키는 방향."""
    up = int(np.argmax(np.abs(rot[2, :])))
    tilt_deg = math.degrees(math.acos(min(1.0, abs(float(rot[2, up])))))
    if tilt_deg > MAX_TILT_DEG:
        raise PerceptionError('BAD_POSE',
                              f'물건이 {tilt_deg:.0f}° 기울어져 있음 (한도 {MAX_TILT_DEG:.0f}°)')
    flat = [i for i in range(3) if i != up]
    long_axis, short_axis = sorted(flat, key=lambda i: local_dims_mm[i], reverse=True)
    direction = rot[:, long_axis]
    yaw = fold_parallel_wrist(math.degrees(math.atan2(direction[1], direction[0])))
    size = tuple(float(local_dims_mm[i]) for i in (long_axis, short_axis, up))
    return Footprint(size, yaw, long_axis, short_axis, up)


def footprint_from_rotation(rot: np.ndarray,
                            local_dims_mm: tuple[float, float, float]) -> tuple[tuple, float]:
    """물체 회전행렬 + 로컬 크기 → ((긴 변, 짧은 변, 높이), yaw_deg)."""
    fp = footprint_axes(rot, local_dims_mm)
    return fp.size_mm, fp.yaw_deg


def _local_dims_mm(obj, raw_item: dict) -> tuple[float, float, float]:
    """인지가 잰 크기가 있으면 그것, 없으면 robot.yaml size_mm (로컬 x, y, z = 긴 변, 짧은 변, 높이)."""
    dims = getattr(obj, 'dimensions_m', None)
    measured = (0.0, 0.0, 0.0) if dims is None else (float(dims.x), float(dims.y), float(dims.z))
    if min(measured) > 0.0:
        return tuple(v * 1000.0 for v in measured)
    return tuple(float(v) for v in raw_item['size_mm'])


# ---------------------------------------------------------------- SceneObject 1개
def scene_object_to_item(obj, header_frame: str, pcfg: PerceptionConfig,
                         fallback_name: str = '') -> tuple[ItemSpec, list[str]]:
    """SceneObject 1개 → (ItemSpec, 경고 목록). 집을 수 없는 결과면 PerceptionError."""
    label = obj.instance_id or fallback_name
    confidence = float(obj.confidence)
    if confidence < pcfg.min_confidence:
        raise PerceptionError('LOW_CONFIDENCE',
                              f'{label}: 신뢰도 {confidence:.2f} < {pcfg.min_confidence:.2f}')
    frame = obj.frame_id or header_frame or ''
    if frame not in pcfg.accepted_frames:
        raise PerceptionError('BAD_FRAME', f'{label}: 좌표계 {frame!r} 는 BASE 로 볼 수 없음 '
                                           f'(robot.yaml perception.accepted_frames)')
    kind, product_id = resolve_kind(obj.product_id, obj.class_name, pcfg)
    raw = pcfg.items[kind]

    q = obj.pose.orientation
    rotation = quat_to_matrix((q.x, q.y, q.z, q.w))
    size, yaw = footprint_from_rotation(rotation, _local_dims_mm(obj, raw))
    p = obj.pose.position
    center = (float(p.x) * 1000.0, float(p.y) * 1000.0)

    warnings = []
    expected_z = pcfg.table_z_mm + size[2] / 2.0
    if abs(float(p.z) * 1000.0 - expected_z) > pcfg.center_z_warn_mm:
        warnings.append(f'{label}: 물체 중심 Z {float(p.z) * 1000.0:.0f} mm 가 '
                        f'작업면 + 높이/2 = {expected_z:.0f} mm 와 다름 (작업면 위에 놓였다고 보고 진행)')
    item = ItemSpec(name=label or kind, product_id=product_id, size_mm=size, center_mm=center,
                    yaw_deg=yaw, grip_force_n=float(raw.get('grip_force_n', 0.0)), kind=kind)
    return item, warnings


# ---------------------------------------------------------------- 응답 전체
@dataclass
class SceneItems:
    """인지 응답 1개를 바꾼 결과."""
    items: list[ItemSpec]
    rejected: list[str]            # 집지 않을 물체와 이유
    warnings: list[str]


def items_from_scene(objects, header_frame: str, cfg: dict) -> SceneItems:
    """SceneObject 목록 → SceneItems. instance_id 가 비어 있으면 '<종류>_<번호>' 로 이름을 붙인다."""
    pcfg = PerceptionConfig.from_config(cfg)
    result = SceneItems([], [], [])
    for index, obj in enumerate(objects, start=1):
        try:
            item, warnings = scene_object_to_item(obj, header_frame, pcfg,
                                                  fallback_name=f'object_{index}')
        except PerceptionError as e:
            result.rejected.append(str(e))
            continue
        result.items.append(item)
        result.warnings.extend(warnings)
    return result
