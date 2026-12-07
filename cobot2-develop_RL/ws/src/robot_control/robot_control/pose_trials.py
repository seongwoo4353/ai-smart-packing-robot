"""손목 카메라로 검증하는 품목별 자세와 작업대 파지 계획."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .dsr_safe import SafetyError, SafetyLimits, check_task
from .grasp_geometry import GraspConfig, tip_offset_mm
from .motion_steps import MotionConfig
from .task import ItemSpec, PickPlaceTask
from .transforms import wrist_deg_of
from .vision_refine import RefineResult, VisionError

# 눕힌 원뿔대의 두 끝 윗면 높이 차이가 이보다 작으면 넓은 쪽을 정하지 않는다 (초코픽 지름 65 · 39 → 약 26 mm).
WIDE_END_MIN_STEP_MM = 8.0
# 물건 점으로 보는 최소 높이 (작업대 위)
OBJECT_MIN_HEIGHT_MM = 5.0


def policy_product_id(cfg: dict, name: str) -> str:
    aliases = cfg.get('perception', {}).get('product_aliases', {})
    return next((key for key, value in aliases.items()
                 if key.startswith('P') and key[1:].isdigit() and value == name), name)


def configure_pose_trial(cfg: dict, kind: str, requested: str, *, live: bool,
                         use_residual: bool = True) -> None:
    """시뮬 물성표의 안정 자세를 이번 카메라 집기 시험에 연결한다."""
    from cobot2_sim.approach_config import ITEM_LIMITS, MIN_FORCE_N
    from cobot2_sim.approach_rule import FORCE_RATIO
    from cobot2_sim.grasp_items import load_items
    from cobot2_sim.grasp_plan import grasp_tilt_rad, pose_heights, top_view_size_m

    entry = cfg['items'].get(kind) or cfg['residual'].get('preview_items', {}).get(kind)
    models = load_items()
    product = models.get(policy_product_id(cfg, entry['product_id'])) if entry else None
    if product is None:
        raise VisionError('UNKNOWN_PRODUCT', '자세 시험에는 학습 품목 하나를 item으로 지정하세요.')
    if requested != 'auto' and requested not in product.poses:
        choices = ', '.join(product.poses)
        raise VisionError('VISION_MISMATCH', f'{product.name}의 pose는 auto 또는 {choices}입니다.')

    profiles = {}
    default_pose = next(iter(product.poses))
    live_holds = cfg['residual'].get('live_pose_holds', {}).get(product.product_id, {})
    for pose, height_m in pose_heights(product).items():
        nominal = tuple(round(side * 1000.0, 3)
                        for side in (*top_view_size_m(product, pose), height_m))
        size = tuple(entry['size_mm']) if pose == default_pose else nominal
        symmetry = 180.0
        if pose == 'standing':
            symmetry = 60.0 if product.shape == 'hex' else 0.0
        elif product.shape == 'box' and abs(size[0] - size[1]) <= 1.0:
            symmetry = 90.0
        tilt_deg = math.degrees(grasp_tilt_rad(product, pose))
        guarded_lying = pose == 'lying' and product.product_id in ('P004', 'P006')
        live_block_reason = live_holds.get(pose, '')
        if tilt_deg and not guarded_lying:
            live_block_reason = '이 자세에는 검증할 기울임 경로가 없습니다.'
        profiles[pose] = {'size_mm': size, 'yaw_symmetry_deg': symmetry,
                          'tilt_deg': tilt_deg, 'live_block_reason': live_block_reason,
                          'guarded_lying': guarded_lying}

    requested_block = profiles.get(requested, {}).get('live_block_reason')
    if live and requested_block:
        raise VisionError('UNSAFE_POSE', requested_block)
    cap = ITEM_LIMITS[product.product_id].max_force_n
    # pose_grip_force_n: 자세 시험에만 쓰는 힘. grip_force_n 은 pick_test 실물 시험 허용 표시도 겸해서 따로 둔다
    force = float(entry.get('pose_grip_force_n') or entry.get('grip_force_n')
                  or (MIN_FORCE_N + FORCE_RATIO * (cap - MIN_FORCE_N)))
    cfg['items'][kind] = {**entry, 'pose_profiles': profiles, 'requested_pose': requested,
                         'grip_force_n': force, 'grip_force_max_n': max(force, cap),
                         'residual_trial': live, 'require_residual_model': use_residual}


def measured_pose(entry: dict, outline_mm: tuple[float, float], height_mm: float, size_tol: float,
                  height_tol: float) -> str:
    """윗면 높이와 윤곽을 모두 만족하는 안정 자세 가운데 오차가 가장 작은 것을 찾는다."""
    scores = []
    for pose, profile in entry['pose_profiles'].items():
        length, width, height = profile['size_mm']
        errors = (abs(outline_mm[0] - length), abs(outline_mm[1] - width), abs(height_mm - height))
        if max(errors[:2]) <= size_tol and errors[2] <= height_tol:
            score = sum((error / limit) ** 2 for error, limit in
                        zip(errors, (size_tol, size_tol, height_tol)))
            scores.append((score, pose))
    scores.sort()
    if not scores or (len(scores) > 1 and math.isclose(scores[0][0], scores[1][0])):
        raise VisionError('VISION_MISMATCH', f'{entry["product_id"]}: 높이·윤곽으로 자세를 확정하지 못했습니다.')
    pose = scores[0][1]
    if entry['requested_pose'] not in ('auto', pose):
        raise VisionError('VISION_MISMATCH', f'{entry["product_id"]}: 요청 {entry["requested_pose"]}, 측정 {pose}')
    return pose


def wide_end_direction(points: np.ndarray, near: RefineResult,
                       table_z_mm: float) -> tuple[tuple[float, float] | None, float]:
    """눕힌 원뿔대의 넓은 쪽(윗면이 높은 끝)을 가리키는 BASE 단위 벡터와 두 끝 높이 차이 (mm).

    두 끝 높이 차이가 WIDE_END_MIN_STEP_MM 보다 작거나 한쪽 끝에 점이 없으면 방향은 None.
    """
    yaw = math.radians(near.yaw_deg)
    axis = np.array([math.cos(yaw), math.sin(yaw)])
    offset = points[:, :2] - np.asarray(near.center_mm)
    along = offset @ axis
    across = offset @ np.array([-axis[1], axis[0]])
    half_length, half_width = near.size_mm[0] / 2.0, near.size_mm[1] / 2.0
    above_table = points[:, 2] > table_z_mm + OBJECT_MIN_HEIGHT_MM
    inside = (np.abs(along) <= half_length) & (np.abs(across) <= half_width) & above_table
    end_tops = []
    for sign in (1.0, -1.0):
        end = points[inside & (sign * along > half_length / 2.0), 2]
        if len(end) == 0:
            return None, 0.0
        end_tops.append(float(np.percentile(end, 90)))
    step = end_tops[0] - end_tops[1]
    if abs(step) < WIDE_END_MIN_STEP_MM:
        return None, step
    toward = axis if step > 0 else -axis
    return (float(toward[0]), float(toward[1])), step


def with_com_shift(entry: dict, pose: str, points: np.ndarray, near: RefineResult,
                   table_z_mm: float, log) -> RefineResult:
    """robot.yaml lying_com_shift_mm 이 있는 눕힌 물건은 넓은 쪽(무게중심 쪽)으로 옮겨 잡는다."""
    shift_mm = float(entry.get('lying_com_shift_mm', 0.0))
    if pose != 'lying' or not shift_mm:
        return near
    direction, step = wide_end_direction(points, near, table_z_mm)
    if direction is None:
        log(f'   무게중심: 넓은 쪽 판단 불가 (두 끝 높이 차 {step:.1f} mm) → 중심을 잡음')
        return near
    log(f'   무게중심: 넓은 쪽으로 {shift_mm:.0f} mm 옮겨 잡음 (두 끝 높이 차 {step:.1f} mm)')
    return replace(near, grasp_shift_xy=(direction[0] * shift_mm, direction[1] * shift_mm))


def lying_frustum_width_mm(product, depth_mm: float, shift_mm: float) -> float:
    """눕힌 원뿔대를 넓은 쪽으로 shift_mm 옮긴 자리 단면 원에서, 윗면 depth_mm 아래 현의 길이."""
    from cobot2_sim.grasp_plan import FRUSTUM_BOTTOM_RATIO

    wide_d = product.size_m[0] * 1000.0
    narrow_d = wide_d * FRUSTUM_BOTTOM_RATIO
    length = product.size_m[2] * 1000.0
    radius = ((wide_d + narrow_d) / 2.0 + (wide_d - narrow_d) * shift_mm / length) / 2.0
    depth = min(depth_mm, radius)
    return 2.0 * math.sqrt(radius ** 2 - (radius - depth) ** 2)


def grasps_lying_section_center(product, pose: str) -> bool:
    """눕힌 원통 · 원뿔대와 기울여 잡는 눕힌 육각은 단면 중심(높이의 절반)을 잡는다."""
    from cobot2_sim.grasp_plan import LYING_ROUND_SHAPES, grasp_tilt_rad

    return pose == 'lying' and (product.shape in LYING_ROUND_SHAPES or bool(grasp_tilt_rad(product, pose)))


def depth_limit_mm(cfg: dict, product, pose: str) -> float:
    """윗면에서 손끝이 내려갈 깊이 최대값. 단면 중심을 잡는 눕힌 물건은 중심 아래까지 따로 둔다."""
    gripper = cfg['gripper']
    if grasps_lying_section_center(product, pose):
        return float(gripper['lying_depth_max_mm'])
    return float(gripper['grasp_depth_max_mm'])


def lying_depth_setting_mm(entry: dict, pose: str) -> float | None:
    """robot.yaml 품목별 눕힘 깊이(lying_depth_mm). 있으면 규칙 깊이와 상한 대신 쓰는 실물 보정값."""
    if pose != 'lying' or 'lying_depth_mm' not in entry:
        return None
    return float(entry['lying_depth_mm'])


def deepest_safe_plan(plan, depth_mm: float, min_depth_mm: float, log=None) -> PickPlaceTask:
    """depth_mm 부터 1 mm 씩 얕게 계획해 안전 검사(손끝 · 작업대 여유)를 처음 통과하는 계획을 쓴다.

    손끝 길이 오차(TIP_LENGTH_ALLOWANCE_MM)를 실측으로 줄이면 자동으로 더 깊이(중심 쪽) 잡는다.
    """
    trial = depth_mm
    while True:
        try:
            planned = plan(trial)
        except SafetyError:
            if trial - 1.0 < min_depth_mm:
                raise
            trial -= 1.0
            continue
        if log is not None and trial < depth_mm:
            log(f'   깊이: 목표 {depth_mm:.1f} mm → 안전 검사 통과 {trial:.1f} mm (작업대 여유)')
        return planned


def pose_task(task: PickPlaceTask, item: ItemSpec, near: RefineResult, cfg: dict, *,
              depth_delta_mm: float = 0.0, side_xy: tuple[float, float] = (0.0, 0.0),
              force_n: float | None = None, log=None) -> PickPlaceTask:
    """파지 깊이에서의 접촉 폭으로 실물 손끝과 내려놓는 높이를 함께 계산한다."""
    from cobot2_sim.approach_config import StartPose
    from cobot2_sim.grasp_items import load_items
    from cobot2_sim.grasp_plan import grasp_depth_m, grip_width_at_m

    entry = cfg['items'][item.kind]
    profile = entry['pose_profiles'][item.grasp_pose]
    product = load_items()[policy_product_id(cfg, item.product_id)]
    grasp = GraspConfig.from_config(cfg)
    motion = MotionConfig.from_config(cfg)
    limits = SafetyLimits.from_config(cfg)
    start = StartPose()
    measured_height = near.top_z_mm - grasp.table_z_mm
    rule_depth = grasp_depth_m(product, item.grasp_pose, item.height_mm / 1000,
                               start.grasp_depth_max_m, start.grasp_depth_ratio) * 1000
    # 기울여 잡는 눕힌 육각: 시뮬 규칙(윗면 20 mm)은 공구 축에서 중심을 22 mm 벗어나 면 모서리를 잡는다.
    base_depth = measured_height / 2.0 if profile['tilt_deg'] else rule_depth
    depth_cap = depth_limit_mm(cfg, product, item.grasp_pose)
    fixed_depth = lying_depth_setting_mm(entry, item.grasp_pose)
    if fixed_depth is not None:
        base_depth = depth_cap = fixed_depth
        if log is not None:
            log(f'   깊이: 품목 설정 lying_depth_mm {fixed_depth:.0f} mm (보정은 이보다 얕게만)')
    max_depth = min(depth_cap, near.top_z_mm - limits.min_tcp_z_mm)
    depth = min(max(base_depth + depth_delta_mm, 0.0), max_depth)
    if depth <= 0.0:
        raise SafetyError('UNSAFE_POSE', 'grasp', f'{item.name}: 작업대 위 파지 여유가 없습니다.')
    width = grip_width_at_m(product, item.grasp_pose, measured_height / 1000, depth / 1000,
                            bool(profile['tilt_deg'])) * 1000
    if entry['residual_trial'] or profile['guarded_lying']:
        opening_needed = max(near.size_mm[1], item.width_mm) + 2 * math.hypot(*side_xy)
        if opening_needed >= task.open_width_mm:
            raise SafetyError('GRIP_WIDTH_EXCEEDED', 'grasp',
                              f'{item.name}: 잰 윤곽과 옆 보정에 벌림 폭이 부족합니다.')
    com_shift_mm = math.hypot(*near.grasp_shift_xy)
    if com_shift_mm:
        # 긴 축 방향 이동이라 벌림 검사(닫는 방향 이동)에는 넣지 않고, 그 자리 단면 폭으로 다시 잰다.
        if product.shape == 'frustum':
            width = lying_frustum_width_mm(product, depth, com_shift_mm)
        side_xy = (side_xy[0] + near.grasp_shift_xy[0], side_xy[1] + near.grasp_shift_xy[1])
    squeeze = motion.squeeze_for(item.product_id)
    target_width = width - squeeze
    if target_width < grasp.min_grip_mm or width >= task.open_width_mm:
        raise SafetyError('GRIP_WIDTH_EXCEEDED', 'grasp', f'{item.name}: 접촉 폭 {width:.1f} mm')

    if profile['guarded_lying']:
        from .lying_table_trial import plan_lying_table_trial

        def plan(trial_depth: float) -> PickPlaceTask:
            return plan_lying_table_trial(task, item, near, cfg, profile['tilt_deg'],
                                          trial_depth, width, side_xy, force_n)

        if not profile['tilt_deg'] and fixed_depth is None:
            return plan(depth)
        return deepest_safe_plan(plan, depth, min(depth, rule_depth), log)

    closed_tip = tip_offset_mm(target_width, grasp)
    pick_tip = max(closed_tip, tip_offset_mm(task.open_width_mm, grasp))
    place_tip = max(closed_tip, tip_offset_mm(task.place_open_mm, grasp))
    grasp_z = near.top_z_mm - depth + pick_tip
    if grasp_z - tip_offset_mm(width, grasp) >= near.top_z_mm:
        raise SafetyError('UNSAFE_POSE', 'grasp', f'{item.name}: 손끝이 옆면까지 닿지 않습니다.')
    # 작업대 제자리 놓기. 실제로 쥔 TCP 위치에 놓기 여유를 더한다.
    place_z = grasp_z + grasp.release_gap_mm
    dx, dy = side_xy
    turn = math.radians(wrist_deg_of(task.poses['place']) - wrist_deg_of(task.poses['grasp']))
    place_dx = dx * math.cos(turn) - dy * math.sin(turn)
    place_dy = dx * math.sin(turn) + dy * math.cos(turn)
    poses = {}
    for stage, (x, y, z, *angles) in task.ordered_poses():
        if stage in ('pre_grasp', 'grasp', 'lift'):
            z = grasp_z if stage == 'grasp' else max(z, grasp_z + motion.slow_zone_mm)
            poses[stage] = [x + dx, y + dy, z, *angles]
        else:
            z = place_z if stage == 'place' else max(z, place_z + motion.lift_slow_mm,
                                                     place_z + motion.place_start_above_mm)
            poses[stage] = [x + place_dx, y + place_dy, z, *angles]
    planned = replace(task, poses=poses, grip_width_mm=width, tip_offset_mm=place_tip,
                      pick_tip_offset_mm=pick_tip,
                      grip_force_n=task.grip_force_n if force_n is None else force_n)
    check_task(planned, limits)
    return planned
