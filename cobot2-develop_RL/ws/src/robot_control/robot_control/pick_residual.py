"""pick_test의 근접 촬영 결과에 잔차 정책을 한 번 적용한다."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import TYPE_CHECKING

from .camera_scan import Measurement
from .dsr_safe import SafetyError, SafetyLimits, check_task
from .grasp_geometry import GraspConfig, pick_close_dir_deg, tip_offset_mm
from .motion_steps import MotionConfig
from .pose_trials import policy_product_id, pose_task
from .task import ItemSpec, PickPlaceTask
from .transforms import wrist_deg_of
from .vision_refine import RefineResult

if TYPE_CHECKING:
    from cobot2_sim.real_advisor import Advice

MAX_MATCHING_HEIGHT_MM = 33.0  # 시뮬 20 mm와 실물 30 mm 깊이 상한이 갈리는 구간


def residual_task(task: PickPlaceTask, item: ItemSpec, initial: Measurement | None,
                  near: RefineResult, model_path: str, cfg: dict, log, *,
                  rule_base: PickPlaceTask | None = None) -> PickPlaceTask:
    """첫 측정과 근접 측정으로 추론하고, 통과한 규칙 계획 위에 보정한다.

    rule_base: 자세 시험에서 pose_task 를 거치기 전 계획. 자세 시험 보정은 이것부터 다시 계산한다
               (task 는 무게중심 이동이 이미 들어간 계획이라, 그 위에 다시 계산하면 이동이 두 번 들어감).
    """
    x, y, z = task.poses['grasp'][:3]
    log(f'   [잔차 RL off] 파지 BASE ({x:.2f}, {y:.2f}, {z:.2f}) mm · '
        f'힘 {task.grip_force_n:.2f} N · 안전·도달 가능 검사 통과')
    product_id = policy_product_id(cfg, item.product_id)
    if initial is None or not model_path or not product_id:
        log('   [잔차 RL] 규칙 사용: 첫 측정·모델 경로·상품 ID를 확인하세요.')
        return task

    try:
        from cobot2_sim.real_advisor import advise
    except (ImportError, OSError) as error:
        log(f'   [잔차 RL] 규칙 사용: advisor import 실패 ({error})')
        return task

    measurement = Measurement(near.center_mm, near.yaw_deg, near.size_mm, near.top_z_mm, near.points)
    kwargs = {'expected_pose': item.grasp_pose} if item.grasp_pose else {}
    advice = advise(product_id, measurement, model_path, initial_measurement=initial, **kwargs)
    if not advice.enabled:
        log(f'   [잔차 RL] {product_id} 규칙 사용: {advice.reason}')
        return task

    log(f'   [잔차 RL] {product_id} 모델 {advice.model_path} · 원본 {advice.offsets_raw} · '
        f'제한 후 {advice.offsets} · 닫힘 BASE yaw {advice.closing_yaw_deg:.2f}°')
    log(f'   [잔차 RL] 관찰 37칸: {advice.observation.tolist()}')
    corrected = apply_advice(task, item, near, advice, cfg, rule_base=rule_base)
    if item.grasp_pose:
        profile = cfg['items'][item.kind]['pose_profiles'][item.grasp_pose]
        log(f'   자세 {item.grasp_pose} · 보정 후 접촉 폭 {corrected.grip_width_mm:.1f} mm · '
            f'벌림 {corrected.open_width_mm:.1f} mm')
        if profile['tilt_deg']:
            log(f'   기울기 {corrected.tool_tilt_deg:.0f}° · ON/OFF에 같은 기울기 적용')
    x2, y2, z2 = corrected.poses['grasp'][:3]
    log(f'   [잔차 RL on] 파지 BASE ({x2:.2f}, {y2:.2f}, {z2:.2f}) mm · '
        f'ΔXYZ ({x2 - x:+.2f}, {y2 - y:+.2f}, {z2 - z:+.2f}) mm · '
        f'힘 {corrected.grip_force_n:.2f} N · 안전 검사 통과')
    return corrected


def apply_advice(task: PickPlaceTask, item: ItemSpec, near: RefineResult, advice: Advice,
                 cfg: dict, *, rule_base: PickPlaceTask | None = None) -> PickPlaceTask:
    """실물 닫힘 축과 손끝 높이를 기준으로 집기·놓기 자세를 다시 계산한다."""
    from cobot2_sim.real_advisor import (
        REAL_MAX_FORCE_CHANGE, REAL_MAX_GRASP_DEPTH_MM, REAL_MIN_TIP_CLEARANCE_MM,
    )
    from cobot2_sim.rg2_sim import RG2Params

    grasp_cfg = GraspConfig.from_config(cfg)
    limits = SafetyLimits.from_config(cfg)
    offsets = advice.offsets
    grasp = task.poses['grasp']
    close_deg = pick_close_dir_deg(item)
    close = math.radians(close_deg)
    # 정책의 부호 있는 BASE 벡터를 실제 파지의 물건 좌표 축(길이 또는 폭)에 투영한다.
    side = offsets.side_mm * math.cos(math.radians(advice.closing_yaw_deg - close_deg))
    dx, dy = side * math.cos(close), side * math.sin(close)

    rg2 = RG2Params()
    base_force = task.grip_force_n
    item_force_max = float(cfg['items'].get(item.kind, {}).get('grip_force_max_n', rg2.max_force_n))
    force_max = min(rg2.max_force_n, item_force_max)
    low = max(rg2.min_force_n, base_force * (1.0 - REAL_MAX_FORCE_CHANGE))
    high = min(force_max, base_force * (1.0 + REAL_MAX_FORCE_CHANGE))
    if not rg2.min_force_n <= base_force <= force_max:
        raise SafetyError('UNSAFE_POSE', 'grasp', f'기준 힘 {base_force:.2f} N이 파지 힘 한도를 벗어납니다.')
    force = min(max(base_force + offsets.force_delta_n, low), high)
    if item.grasp_pose:
        # 12-04 실물: OFF 계획(task) 위에 다시 계산하면 near.grasp_shift_xy(무게중심 25 mm)가 두 번 더해졌다
        return pose_task(rule_base or task, item, near, cfg,
                         depth_delta_mm=advice.offsets_raw.depth_m * 1000.0,
                         side_xy=(dx, dy), force_n=force)

    height = max(item.height_mm, near.top_z_mm - grasp_cfg.table_z_mm)
    depth = offsets.depth_mm if height <= MAX_MATCHING_HEIGHT_MM else 0.0
    tip_floor = max(limits.min_tcp_z_mm, grasp_cfg.table_z_mm + REAL_MIN_TIP_CLEARANCE_MM)
    grip_target = task.grip_width_mm - MotionConfig.from_config(cfg).squeeze_for(item.product_id)
    closed_tip_offset = tip_offset_mm(grip_target, grasp_cfg)
    open_tip_offset = tip_offset_mm(task.open_width_mm, grasp_cfg)
    pick_tip_offset = max(open_tip_offset, closed_tip_offset)
    grasp_tip = grasp[2] - pick_tip_offset
    max_depth = min(REAL_MAX_GRASP_DEPTH_MM, grasp_cfg.grasp_depth_max_mm)
    depth_headroom = grasp_tip - max(tip_floor, near.top_z_mm - max_depth)
    depth = min(depth, depth_headroom)
    if grasp[2] - depth - task.tip_offset_mm >= near.top_z_mm:
        raise SafetyError('UNSAFE_POSE', 'grasp', '손끝 여유를 확보하면 물건 옆면까지 닿지 않습니다.')

    # 물건을 쥔 TCP가 달라져도 내려놓을 물건의 위치와 바닥 여유를 유지한다.
    turn = math.radians(wrist_deg_of(task.poses['place']) - wrist_deg_of(grasp))
    place_dx = dx * math.cos(turn) - dy * math.sin(turn)
    place_dy = dx * math.sin(turn) + dy * math.cos(turn)
    place_dz = (task.tip_offset_for('grasp') - task.tip_offset_mm
                + grasp_cfg.grasp_raise_for(item.product_id) - depth)
    poses = {}
    for stage, (x, y, z, *angles) in task.ordered_poses():
        if stage in ('pre_grasp', 'grasp', 'lift'):
            z_shift = -depth if stage == 'grasp' else max(0.0, -depth)
            poses[stage] = [x + dx, y + dy, z + z_shift, *angles]
        else:
            z_shift = place_dz if stage == 'place' else max(0.0, place_dz)
            poses[stage] = [x + place_dx, y + place_dy, z + z_shift, *angles]
    corrected = replace(task, poses=poses, grip_force_n=force)
    place_tip_offset = max(closed_tip_offset, tip_offset_mm(task.place_open_mm, grasp_cfg))
    check_task(replace(corrected, pick_tip_offset_mm=pick_tip_offset, tip_offset_mm=place_tip_offset),
               replace(limits, min_tcp_z_mm=tip_floor))
    return corrected
