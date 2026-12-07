"""/pack result 만들기. ROS · DSR_ROBOT2 를 import 하지 않는다.

계획 파트 packing_planner/motion_tasks.py 의 make_result() 와 같은 규칙이다 (test_pack_result.py 에서 서로 비교).
계획 패키지를 import 하지 않고 따로 둔 이유: 제어가 계획 패키지 설치에 묶이지 않게 (11-27 계획 전달사항).

규칙
  - completed_ids 는 goal 순서의 앞부분 (중간을 건너뛰고 성공할 수 없음)
  - 실패면 failed_item_id = 성공한 다음 물건, reason_code 는 REASONS 중 하나, failed_stage 는 STAGES 중 하나
  - PLACE_OFFSET 이면 그 물건의 실제 위치(placed_actual)가 있어야 함

제어 안의 오류 코드 → 계획 약속 reason_code (REASON_MAP)
  계획 REASONS 에 없는 UNSAFE_POSE · GRIP_WIDTH_EXCEEDED 등은 가장 가까운 것으로 바꾸고, 원래 코드는 message 에 남긴다.
"""
from __future__ import annotations

from dataclasses import dataclass

from .task import POSE_STAGES

REASONS = ('GRASP_FAILED', 'PLACE_OFFSET', 'IK_FAILED', 'OUT_OF_REACH', 'COLLISION', 'TIMEOUT',
           'ABORTED')
STAGES = POSE_STAGES

# 제어 오류 코드 → 계획 reason_code. 계획 처리: IK_FAILED · OUT_OF_REACH = 그 자리를 빼고 재계획,
#   GRASP_FAILED · COLLISION · TIMEOUT · ABORTED = 재인식 후 다시 계획
REASON_MAP = {
    'UNSAFE_POSE': 'IK_FAILED',            # 작업면 아래 · 그리퍼가 아래를 안 봄 → 그 자리가 문제
    'GRIP_WIDTH_EXCEEDED': 'ABORTED',      # 계획이 RG2 로 못 쥐는 변을 골랐음
    'GRIP_WIDTH_TOO_SMALL': 'ABORTED',
    'VISION_FAILED': 'GRASP_FAILED',       # 손목 카메라로 물건을 못 봄 → 재인식
    'VISION_MISMATCH': 'GRASP_FAILED',     # 인지 위치와 실제가 많이 다름 → 재인식
    'UNKNOWN_PRODUCT': 'ABORTED',
    'BAD_POSE': 'GRASP_FAILED',            # 물건이 기울어져 있음 → 재인식
    'BAD_FRAME': 'ABORTED',
    'LOW_CONFIDENCE': 'GRASP_FAILED',
    'UNSUPPORTED': 'ABORTED',              # 밀어서 세우기(tipped) 등 아직 없는 동작
    'CANCELED': 'ABORTED',
}


def to_reason(code: str) -> str:
    """제어 오류 코드 → 계획 REASONS. PLACE_OFFSET 은 실제 위치를 못 재므로 GRASP_FAILED 로."""
    if code == 'PLACE_OFFSET':
        return 'GRASP_FAILED'
    if code in REASONS:
        return code
    return REASON_MAP.get(code, 'ABORTED')


def to_stage(stage: str) -> str:
    """제어 단계 이름 → STAGES. 모르는 이름(prepare · home 등)은 pre_grasp."""
    return stage if stage in STAGES else STAGES[0]


@dataclass(frozen=True)
class PackFailure:
    """물건 1개에서 멈춘 이유."""
    instance_id: str
    stage: str                 # STAGES 중 하나
    reason_code: str           # REASONS 중 하나
    message: str
    holding_item: bool = False

    @classmethod
    def from_error(cls, instance_id: str, stage: str, code: str, message: str,
                   holding: bool = False) -> 'PackFailure':
        reason = to_reason(code)
        detail = message if reason == code else f'[{code}] {message}'
        return cls(instance_id, to_stage(stage), reason, detail, holding)


def make_result(task_ids: list[str], completed_ids: list[str], failure: PackFailure | None = None,
                placed_actual: dict | None = None, message: str = '') -> dict:
    """/pack result 필드 dict. 성공: make_result(ids, ids) / 실패: make_result(ids, ids[:k], failure)."""
    placed_actual = placed_actual or {}
    if list(completed_ids) != list(task_ids[:len(completed_ids)]):
        raise ValueError(f'completed_ids {completed_ids} 는 goal 순서 앞부분이어야 함 ({task_ids})')
    success = failure is None and len(completed_ids) == len(task_ids)
    if not success:
        if failure is None:
            raise ValueError('끝까지 못 했으면 failure 가 있어야 함')
        expected = task_ids[len(completed_ids)] if len(completed_ids) < len(task_ids) else ''
        if failure.instance_id != expected:
            raise ValueError(f'failed_item_id 는 성공한 다음 물건 {expected!r} 이어야 함: '
                             f'{failure.instance_id!r}')
        if failure.reason_code not in REASONS:
            raise ValueError(f'reason_code {failure.reason_code!r} 는 {REASONS} 중 하나')
        if failure.stage not in STAGES:
            raise ValueError(f'failed_stage {failure.stage!r} 는 {STAGES} 중 하나')
        if failure.reason_code == 'PLACE_OFFSET' and failure.instance_id not in placed_actual:
            raise ValueError('PLACE_OFFSET 이면 failed_item_id 의 실제 위치(placed_actual)가 있어야 함')
    if success:
        default_message = '전부 적재'
    else:
        default_message = (f'{failure.instance_id} {failure.stage} {failure.reason_code}: '
                           f'{failure.message}')
    return {
        'success': success,
        'message': message or default_message,
        'completed_count': len(completed_ids),
        'completed_instance_ids': list(completed_ids),
        'failed_item_id': '' if success else failure.instance_id,
        'failed_stage': '' if success else failure.stage,
        'reason_code': '' if success else failure.reason_code,
        'holding_item': False if success else bool(failure.holding_item),
        'failed_instance_ids': [] if success else [failure.instance_id],
        'placed_actual_ids': list(placed_actual),
        'placed_actual_min_corner_mm': [tuple(v) for v in placed_actual.values()],
    }
