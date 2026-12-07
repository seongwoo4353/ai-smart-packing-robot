"""그리퍼가 잡을 yaw (손가락 닫힘 방향) 를 잰 값으로 정한다. 규칙이 시작 자세를 만들 때 쓴다.

실물과 같은 정보만 씀 (12-02: 예전엔 시뮬 물건의 실제 자세를 썼음):
  잰 yaw = 위에서 본 윤곽의 긴 변 방향 (camera_scan.Measurement.yaw_deg), 자세 = grasp_plan.estimate_pose
  닫힘 방향 = 잰 긴 변과 수직 (짧은 변을 가로질러)
    - 누운 원기둥 · 원뿔대 · 육각: 긴 변 = 물건 축 → 축과 수직. 180° 대칭
    - 상자: 짧은 변을 가로질러. 180° 대칭, 위에서 본 두 변이 같으면(세운 오레오) 90° 대칭
    - 세운 육각: 최소 외접 사각형의 긴 변 = 꼭짓점 방향(90 mm), 짧은 변 = 평평한 면 사이(78 mm)
      → 긴 변과 수직 = 평평한 면에 수직. 60° 대칭
    - 세운 원기둥 · 원뿔대: 어느 방향이나 같음 → 지금 그리퍼 yaw 를 그대로 둠
대칭인 후보 가운데 지금 그리퍼 yaw 에서 가장 적게 도는 것을 고른다 (손목 한계로 가지 않게).

가까이서 다시 맞추기 (기준선 v1.2, 12-02 19시): trusts_near_yaw 참고.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from .grasp_items import GraspItem
from .grasp_plan import top_view_is_square, top_view_size_m

ROUND_SHAPES = ("cylinder", "frustum")
HEX_SYMMETRY_RAD = math.pi / 3
SQUARE_SYMMETRY_RAD = math.pi / 2
PARALLEL_GRIPPER_SYMMETRY_RAD = math.pi      # 평행 그리퍼는 180° 돌려도 같다
# 가까이서 잰 윤곽이 DB 윗면 크기와 이만큼 안이면 그 yaw 를 믿는다.
# 근거 (12-02 맥 7종 300판): 처음 관찰에서 30 ~ 45° 틀린 상자 10판은 가까이 잰 윤곽 차이 1.8 ~ 6.2 mm (다 보임).
# 긴 상자는 시작 자세에서 화면 밖으로 잘려 차이가 큼 (중앙 21 mm) → 다시 맞추지 않음 (v1.1 과 같음, 안전한 쪽)
# 실물 vision_refine 의 max_size_diff_mm 25 보다 엄격 (25 는 세운 오레오 반쪽 윤곽 75 × 41 도 통과시킴)
NEAR_SIZE_TOLERANCE_MM = 10.0


def trusts_near_yaw(item: GraspItem, pose: str, measured_size_mm: Sequence[float]) -> bool:
    """시작 자세에서 다시 잰 윤곽으로 잡는 yaw 를 다시 맞춰도 되는지.

    상자만: 윤곽 크기가 DB 와 맞으면 그 방향은 믿을 만함 → 각도 제한 없이 맞춤 (처음 관찰에서 45° 틀린 세운 오레오를 고침).
    육각 · 원기둥 · 원뿔은 안 함: 위에서 본 윤곽(minAreaRect)으로 방향이 애매함 — 7종 시험에서 세운 초코비 ±30° 보정이
    좋아짐 6 · 나빠짐 4 로 잡음이었음. 다각형은 단면 판단(인수인계 3번) · D3 에서 따로.
    실물 vision_refine 은 각도 20° 넘으면 집기 포기 — 크기 기준이 더 맞다는 제안은 맥 작업기록 12-02 1840.
    """
    if item.shape != "box":
        return False
    db_long, db_short = (side * 1000 for side in top_view_size_m(item, pose))
    seen_long, seen_short = sorted(measured_size_mm, reverse=True)
    return max(abs(seen_long - db_long), abs(seen_short - db_short)) <= NEAR_SIZE_TOLERANCE_MM


def grasp_yaw(item: GraspItem, pose: str, measured_yaw_rad: float, current_yaw: float) -> float:
    """잡을 때 그리퍼 yaw (rad, current_yaw 에서 가장 가까운 대칭 후보)."""
    if pose == "standing" and item.shape in ROUND_SHAPES:
        return current_yaw
    closing = measured_yaw_rad + math.pi / 2
    return current_yaw + wrap(closing - current_yaw, symmetry_period(item, pose))


def symmetry_period(item: GraspItem, pose: str) -> float:
    if pose == "standing" and item.shape == "hex":
        return HEX_SYMMETRY_RAD
    if item.shape == "box" and top_view_is_square(item, pose):
        return SQUARE_SYMMETRY_RAD
    return PARALLEL_GRIPPER_SYMMETRY_RAD


def wrap(angle: float, period: float) -> float:
    """angle 을 (−period/2, period/2] 로 접는다."""
    return angle - period * math.floor(angle / period + 0.5)
