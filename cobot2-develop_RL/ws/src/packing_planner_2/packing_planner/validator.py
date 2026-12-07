"""배치 유효성 검사 (팀 흐름도의 '배치 유효성 검사' 단계).

계획이 만들어진 뒤, 실행 순서대로 처음부터 다시 검사한다. 하나라도 걸리면 계획을 내보내지 않는다.
"""
from __future__ import annotations

from .bin_packing import Box, GripperSpec, PackingConfig, Placement, check_placement, supporters
from .grasp import MotionConfig, PlannedItem


def validate_plan(items: list[PlannedItem], box: Box, grip: GripperSpec, pcfg: PackingConfig,
                  mcfg: MotionConfig, fixed: list[Placement] = (), placement_ok=None) -> list[str]:
    """fixed: 부분 재계획 시 이미 상자에 놓인 물건 (검사 시작 상태)."""
    errors: list[str] = []
    placed: list[Placement] = list(fixed)
    for it in items:
        p = it.placement
        tag = f"#{it.sequence} {it.instance_id}({it.product_id})"
        valid = (placement_ok(p, placed) if placement_ok is not None else
                 check_placement(p.pos_mm, p.size_mm, p.grip_axis_box, box, placed, grip, pcfg, p.item) is not None)
        if not valid:
            errors.append(f"{tag}: 적재 순서상 배치 제약 위반")
        for lower, _ in supporters(p.pos_mm, p.size_mm, placed):
            reason = lower.item.no_stack_reason(pcfg)
            if reason:
                errors.append(f"{tag}: {reason} 물건 {lower.item.instance_id} 위에 적재")
        if it.open_width_mm > grip.max_open_mm + 1e-6:
            errors.append(f"{tag}: 그리퍼 개방폭 {it.open_width_mm:.0f}mm 초과")
        if not it.reachable:
            errors.append(f"{tag}: {it.unreachable_pose} 자세 도달 범위 밖")
        if mcfg.enforce_negative_y:
            for name, pose in it.poses.items():
                if pose.position[1] > 1e-6:
                    errors.append(f"{tag}: {name} y={pose.position[1]:.3f}m (선반 좌표계 Y− 규칙 위반)")
        placed.append(p)
    return errors
