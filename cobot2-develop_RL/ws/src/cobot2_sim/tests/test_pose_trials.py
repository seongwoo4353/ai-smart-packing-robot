"""시뮬 안정 자세와 실물 촬영 비교 경로의 연결 시험."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from robot_control import camera_scan, pick_residual, pick_test
from robot_control.camera_scan import Detection, Measurement
from robot_control.config import load_config
from robot_control.dsr_safe import SafetyError, SafetyLimits, check_task
from robot_control.grasp_geometry import GraspConfig, tip_offset_mm
from robot_control.lying_table_trial import RELEASE_GAP_MM
from robot_control.motion_steps import GRASP, GRIPPER_GRIP, GRIPPER_OPEN, MOVE_LINE, PLACE
from robot_control.pick_test import plan_picks, replan_with_item
from robot_control.pose_trials import (configure_pose_trial, depth_limit_mm, measured_pose, pose_task,
                                       wide_end_direction, with_com_shift)
from robot_control.task import ItemSpec
from robot_control.transforms import is_tool_down, posx_to_matrix
from robot_control.vision_refine import RefineResult, VisionError


@pytest.mark.parametrize(('kind', 'poses'), [
    ('pepero', ('flat', 'side', 'end')),
    ('oreo', ('flat', 'end')),
    ('mychew', ('flat', 'side')),
    ('diget', ('standing', 'lying')),
    ('chocoss', ('flat', 'side', 'end')),
    ('chocob', ('standing', 'lying')),
    ('chocopick', ('standing', 'lying')),
])
def test_profiles_select_stable_pose_and_build_table_grasp(kind, poses):
    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, kind, 'auto', live=False)
    entry = cfg['items'][kind]
    assert tuple(entry['pose_profiles']) == poses
    for pose, profile in entry['pose_profiles'].items():
        size = profile['size_mm']
        assert measured_pose(entry, size[:2], size[2], 30., 20.) == pose
        item = ItemSpec(kind, entry['product_id'], size, (560., -150.), kind=kind, grasp_pose=pose)
        (pick,), rejected = plan_picks(cfg, [item], [item])
        assert not rejected and pick.look is not None
        near = RefineResult(item.center_mm, item.yaw_deg, size[:2], cfg['table']['z_mm'] + size[2],
                            500, 0., 0.)
        baseline = replan_with_item(pick, item, cfg)
        task = pose_task(baseline.task, item, near, cfg)
        if task.tool_tilt_deg:
            move = np.subtract(task.poses['grasp'][:3], task.poses['pre_grasp'][:3])
            axis = posx_to_matrix(task.poses['grasp'])[:3, 2]
            assert np.cross(move, axis) == pytest.approx(np.zeros(3))
        else:
            assert task.poses['grasp'][:2] == task.poses['pre_grasp'][:2]
        assert task.grip_width_mm <= task.open_width_mm
        if kind == 'chocopick':
            assert task.grip_width_mm < item.width_mm


def test_explicit_pose_cannot_override_the_measured_pose():
    cfg = load_config()
    configure_pose_trial(cfg, 'chocoss', 'end', live=False)
    entry = cfg['items']['chocoss']
    with pytest.raises(VisionError, match='요청 end, 측정 flat'):
        measured_pose(entry, (123., 86.), 35., 30., 20.)


def test_camera_scan_carries_the_measured_pose_into_the_pick_plan(monkeypatch):
    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, 'chocoss', 'auto', live=False)
    top = cfg['table']['z_mm'] + 123.0
    measurement = Measurement((560., -150.), 0., (86., 35.), top, 500)
    monkeypatch.setattr(camera_scan, 'measure_detection', lambda *args: measurement)
    monkeypatch.setattr(camera_scan, 'measure_table', lambda *args: (cfg['table']['z_mm'], None))
    detection = Detection('chocoss', 0.97, None, (10., 10., 90., 90.))

    scan = camera_scan.scan_items([detection], None, None, None, cfg)
    assert not scan.rejected
    (item,) = scan.items
    assert item.grasp_pose == 'end'
    assert item.size_mm == (86., 35., 123.)
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected and pick.task.grip_width_mm == 35.0


@pytest.mark.parametrize(('kind', 'tilt_deg'), [('diget', 0.0), ('chocob', 30.0)])
@pytest.mark.parametrize('use_residual', [False, True])
def test_lying_table_trials_verify_and_release_above_grasp(monkeypatch, kind, tilt_deg, use_residual):
    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, kind, 'lying' if use_residual else 'auto', live=True,
                         use_residual=use_residual)
    raw = cfg['items'][kind]
    item = ItemSpec(kind, raw['product_id'], raw['pose_profiles']['lying']['size_mm'],
                    (560., -150.), grip_force_n=raw['grip_force_n'], kind=kind, grasp_pose='lying')
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected and pick.supervised_trial and pick.requires_residual is use_residual
    near = RefineResult(item.center_mm, item.yaw_deg, item.size_mm[:2],
                        cfg['table']['z_mm'] + item.height_mm, 500, 0., 0.)
    checked = []
    sent = []
    prompts = []
    limits = SafetyLimits.from_config(cfg)

    def check_ik(posx, _):
        checked.append(posx)
        return True

    robot = SimpleNamespace(check_reachable=lambda task: check_task(task, limits),
                            ik_ok_for_solution=check_ik,
                            current_solution_space=lambda: 0, current_posx=lambda: pick.look)
    camera = SimpleNamespace(capture=lambda *_: (np.zeros((1, 1)), None))
    monkeypatch.setattr(pick_test, 'refine_item', lambda *args, **kwargs: near)
    monkeypatch.setattr(pick_test, 'depth_to_base_points', lambda *_: None)
    monkeypatch.setattr('builtins.input', lambda prompt: prompts.append(prompt) or '')

    def residual(task, item, _, near, model, cfg, log, **__):
        assert use_residual and model == 'model.zip'
        return pose_task(task, item, near, cfg, depth_delta_mm=-2., side_xy=(0., 1.))

    def execute(steps, robot, gripper, grip_tol, log, hook):
        for step in steps:
            if hook is not None:
                hook(step)
            sent.append(step)

    monkeypatch.setattr(pick_residual, 'residual_task', residual)
    monkeypatch.setattr(pick_test, 'execute_steps', execute)
    fixed = pick_test.execute_pick(pick, robot, None, camera, cfg, print,
                                   residual_model='model.zip' if use_residual else None)
    task = fixed.task
    assert task.tool_tilt_deg == pytest.approx(tilt_deg)
    assert is_tool_down(pick.look, 0.1)
    assert task.poses['place'][2] - task.poses['grasp'][2] == pytest.approx(RELEASE_GAP_MM)
    assert prompts and len(prompts) == 3 and len(checked) >= 4
    assert all(step.kind in (MOVE_LINE, GRIPPER_GRIP, GRIPPER_OPEN) for step in fixed.steps)
    assert next(step for step in fixed.steps if step.stage == GRASP).kind == MOVE_LINE
    assert [step.kind for step in fixed.steps if step.stage == PLACE] == [MOVE_LINE, GRIPPER_OPEN]
    assert any(step.kind == GRIPPER_GRIP for step in sent)
    if tilt_deg:
        with pytest.raises(SafetyError, match='그리퍼가 아래를 보지 않음'):
            check_task(replace(task, tool_tilt_deg=0.0), limits)
        assert is_tool_down(fixed.steps[-1].posx, 0.1)


def test_lying_table_trial_keeps_explicit_hold_config():
    cfg = load_config()
    cfg['residual']['live_pose_holds'] = {'P004': {'lying': '외력 정지'}}
    with pytest.raises(VisionError, match='외력 정지'):
        configure_pose_trial(cfg, 'diget', 'lying', live=True)
    configure_pose_trial(cfg, 'diget', 'lying', live=False)


@pytest.mark.parametrize('preview', [False, True])
def test_rule_pose_trial_replans_without_loading_policy(monkeypatch, preview):
    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, 'chocob', 'standing', live=not preview, use_residual=False)
    entry = cfg['items']['chocob']
    size = entry['pose_profiles']['standing']['size_mm']
    item = ItemSpec('chocob_1', entry['product_id'], size, (560., -150.), kind='chocob',
                    grasp_pose='standing')
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected and pick.supervised_trial is not preview and not pick.requires_residual

    near = RefineResult(item.center_mm, 0., size[:2], cfg['table']['z_mm'] + size[2], 500, 0., 0.)
    executed = []
    logs = []

    def unexpected_model_call(*args, **kwargs):
        pytest.fail('규칙 시험에서 PPO를 호출했습니다.')

    monkeypatch.setattr(pick_residual, 'residual_task', unexpected_model_call)
    monkeypatch.setattr(pick_test, 'refine_item', lambda *args, **kwargs: near)
    monkeypatch.setattr(pick_test, 'depth_to_base_points', lambda *_: None)
    monkeypatch.setattr(pick_test, 'execute_steps', lambda steps, *_: executed.append(steps))
    robot = SimpleNamespace(check_reachable=lambda _: None, ik_ok_for_solution=lambda *_: True,
                            current_solution_space=lambda: 0, current_posx=lambda: pick.look)
    camera = SimpleNamespace(capture=lambda *_: (np.zeros((1, 1)), None))
    fixed = pick_test.execute_pick(pick, robot, None, camera, cfg, logs.append, preview=preview)

    assert len(executed) == (1 if preview else 2)
    if not preview:
        assert executed[-1] == fixed.steps
    assert any('[잔차 RL off]' in message for message in logs)


def _lying_diget_tip_depth(cfg, depth_delta_mm):
    configure_pose_trial(cfg, 'diget', 'auto', live=False)
    size = cfg['items']['diget']['pose_profiles']['lying']['size_mm']
    item = ItemSpec('diget', cfg['items']['diget']['product_id'], size, (560., -150.),
                    kind='diget', grasp_pose='lying')
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected
    top = cfg['table']['z_mm'] + size[2]
    near = RefineResult(item.center_mm, item.yaw_deg, size[:2], top, 500, 0., 0.)
    task = pose_task(replan_with_item(pick, item, cfg).task, item, near, cfg,
                     depth_delta_mm=depth_delta_mm)
    tip_z = task.poses['grasp'][2] - tip_offset_mm(task.grip_width_mm, GraspConfig.from_config(cfg))
    return top - tip_z


def test_lying_diget_uses_item_depth_setting():
    cfg = load_config()
    cfg['vision']['enabled'] = True
    cfg['residual']['preview_items']['diget']['lying_depth_mm'] = 50.0
    # 손끝 길이 오차 14 + 작업대 5 를 보면 47 mm 까지만 안전 → 가장 깊은 안전 깊이
    cfg['gripper']['tip_length_allowance_mm'] = 14.0
    assert _lying_diget_tip_depth(cfg, 0.0) == pytest.approx(47.0)
    assert _lying_diget_tip_depth(cfg, -5.0) == pytest.approx(45.0)
    cfg['gripper']['tip_length_allowance_mm'] = 0.0
    assert _lying_diget_tip_depth(cfg, 0.0) == pytest.approx(50.0)
    assert _lying_diget_tip_depth(cfg, 10.3) == pytest.approx(50.0)   # 설정값이 상한


def test_lying_round_items_use_their_own_depth_limit():
    cfg = load_config()
    cfg['vision']['enabled'] = True
    cfg['residual']['preview_items']['diget'].pop('lying_depth_mm', None)
    cfg['gripper']['lying_depth_max_mm'] = 40.0
    assert _lying_diget_tip_depth(cfg, 0.0) == pytest.approx(35.0)    # 시뮬 규칙: 중심 (70 / 2)
    assert _lying_diget_tip_depth(cfg, 10.3) == pytest.approx(40.0)   # 12-04 실물 잔차 +10.3 → 상한 40
    product = SimpleNamespace(shape='cylinder')
    assert depth_limit_mm(cfg, product, 'standing') == cfg['gripper']['grasp_depth_max_mm']


def _lying_frustum_points(table_z, wide_sign):
    xs, ys = np.meshgrid(np.arange(-60., 61., 2.), np.arange(-24., 25., 2.))
    tops = table_z + 39. + 26. * (wide_sign * xs + 60.) / 120.
    return np.column_stack([560. + xs.ravel(), -150. + ys.ravel(), tops.ravel()])


@pytest.mark.parametrize('wide_sign', [1.0, -1.0])
def test_wide_end_direction_points_to_the_taller_end(wide_sign):
    near = RefineResult((560., -150.), 0., (121., 53.), 100., 500, 0., 0.)
    direction, step = wide_end_direction(_lying_frustum_points(34.5, wide_sign), near, 34.5)
    assert direction == pytest.approx((wide_sign, 0.))
    assert abs(step) > 15.


def test_wide_end_direction_gives_up_on_a_flat_top():
    near = RefineResult((560., -150.), 0., (121., 53.), 100., 500, 0., 0.)
    points = _lying_frustum_points(34.5, 1.0)
    points[:, 2] = 34.5 + 52.
    assert wide_end_direction(points, near, 34.5)[0] is None


def test_lying_chocopick_grasps_and_places_toward_the_wide_end():
    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, 'chocopick', 'auto', live=False)
    entry = cfg['items']['chocopick']
    assert entry['lying_com_shift_mm'] == 25.0
    size = entry['pose_profiles']['lying']['size_mm']
    item = ItemSpec('chocopick', entry['product_id'], size, (560., -150.), kind='chocopick',
                    grasp_pose='lying')
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected
    near = RefineResult(item.center_mm, item.yaw_deg, size[:2], cfg['table']['z_mm'] + size[2],
                        500, 0., 0.)
    base = replan_with_item(pick, item, cfg).task
    logs = []
    shifted_near = with_com_shift(entry, 'lying', _lying_frustum_points(cfg['table']['z_mm'], 1.0),
                                  near, cfg['table']['z_mm'], logs.append)
    assert shifted_near.grasp_shift_xy == pytest.approx((25., 0.)) and '넓은 쪽으로 25 mm' in logs[0]
    center = pose_task(base, item, near, cfg)
    shifted = pose_task(base, item, shifted_near, cfg)
    for stage in ('grasp', 'place'):
        moved = np.subtract(shifted.poses[stage][:2], center.poses[stage][:2])
        assert np.hypot(*moved) == pytest.approx(25.)
    assert shifted.grip_width_mm == pytest.approx(52. + 26. * 25. / 121., abs=0.1)
    assert center.grip_width_mm == pytest.approx(52., abs=0.1)


def test_tilted_lying_chocob_closes_near_the_hex_center():
    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, 'chocob', 'auto', live=False)
    entry = cfg['items']['chocob']
    size = entry['pose_profiles']['lying']['size_mm']
    item = ItemSpec('chocob', entry['product_id'], size, (560., -150.), kind='chocob', grasp_pose='lying')
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected
    table_z = cfg['table']['z_mm']
    near = RefineResult(item.center_mm, item.yaw_deg, size[:2], table_z + size[2], 500, 0., 0.)
    task = pose_task(replan_with_item(pick, item, cfg).task, item, near, cfg)
    assert task.tool_tilt_deg == pytest.approx(30.)
    grasp = np.array(task.poses['grasp'][:3])
    axis = posx_to_matrix(task.poses['grasp'])[:3, 2]
    section_center = np.array([*item.center_mm, table_z + size[2] / 2.])
    assert np.linalg.norm(np.cross(section_center - grasp, axis)) == pytest.approx(0., abs=1e-6)
    # 두 손끝 가운데: 시뮬 규칙(깊이 20)은 중심에서 22.3 mm, 손끝 여유 14 일 때 31 mm 깊이는 9.2 mm 얕음.
    # 12-04: 여유 5 · 목표 50 → 안전 검사를 통과하는 가장 깊은 값이 중심을 1.2 mm 넘음 (작업대 쪽)
    contact = grasp + axis * tip_offset_mm(task.grip_width_mm, GraspConfig.from_config(cfg))
    assert np.linalg.norm(contact - section_center) == pytest.approx(1.2, abs=0.6)
    assert contact[2] < section_center[2]


def test_residual_on_applies_com_shift_once():
    """12-04 실물 버그: ON 이 무게중심 25 mm 이동을 두 번 더함 (정책 옆 출력 −0.7 mm 인데 +25 mm)."""
    from cobot2_sim.real_advisor import Advice

    cfg = load_config()
    cfg['vision']['enabled'] = True
    configure_pose_trial(cfg, 'chocopick', 'auto', live=False)
    entry = cfg['items']['chocopick']
    size = entry['pose_profiles']['lying']['size_mm']
    item = ItemSpec('chocopick', entry['product_id'], size, (600., -130.), grip_force_n=entry['grip_force_n'],
                    kind='chocopick', grasp_pose='lying')
    (pick,), rejected = plan_picks(cfg, [item], [item])
    assert not rejected
    base = replan_with_item(pick, item, cfg).task
    near = replace(RefineResult(item.center_mm, item.yaw_deg, size[:2], cfg['table']['z_mm'] + size[2],
                                500, 0., 0.), grasp_shift_xy=(25., 0.))
    off = pose_task(base, item, near, cfg)
    no_offset = Advice('model.zip', enabled=True, closing_yaw_deg=90.)

    on = pick_residual.apply_advice(off, item, near, no_offset, cfg, rule_base=base)
    assert on.poses['grasp'][:2] == pytest.approx(off.poses['grasp'][:2])
    twice = pick_residual.apply_advice(off, item, near, no_offset, cfg)          # 고치기 전 경로
    assert twice.poses['grasp'][0] - off.poses['grasp'][0] == pytest.approx(25.)
