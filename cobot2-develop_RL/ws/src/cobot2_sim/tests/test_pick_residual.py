"""실물 pick_test 진입 경로에서 잔차 파지 계획과 검사를 확인한다."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from cobot2_sim import real_advisor
from robot_control import pick_test, scan_runner
from robot_control.camera_scan import Measurement, ScanObject, ScanResult
from robot_control.config import load_config
from robot_control.dsr_safe import SafetyError
from robot_control.grasp_geometry import GraspConfig, tip_offset_mm
from robot_control.motion_steps import GRIPPER_GRIP, MotionConfig
from robot_control.task import items_from_config
from robot_control.vision_refine import RefineResult, VisionError


def camera_pick(monkeypatch, kind):
    cfg = load_config()
    cfg['vision']['enabled'] = True
    items = items_from_config(cfg)
    item = items[kind]
    initial = Measurement(item.center_mm, item.yaw_deg, item.size_mm[:2],
                          cfg['table']['z_mm'] + item.height_mm, 400)
    other = items['oreo' if kind == 'mychew' else 'mychew']
    other_measurement = replace(initial, center_mm=other.center_mm)
    scan = ScanResult(items=[other, item], objects=[
        ScanObject('제외', (0, 0, 0, 0), None, False, '깊이 점 부족'),
        ScanObject(other.kind, (0, 0, 0, 0), other_measurement, True, ''),
        ScanObject(kind, (0, 0, 0, 0), initial, True, ''),
    ])
    monkeypatch.setattr(scan_runner, 'scan_with_camera', lambda *args: scan)
    (pick,), rejected = pick_test.plan_from_camera(cfg, None, None, kind, 'table', print, False)
    assert rejected == []
    assert pick.initial_measurement is initial
    near = RefineResult((initial.center_mm[0] + 1, initial.center_mm[1]), initial.yaw_deg,
                        initial.size_mm, initial.top_z_mm, 500, 1.0, 0.0)
    return cfg, pick, initial, near


@pytest.mark.parametrize('preview', [False, True])
def test_pick_checks_same_measurement_plans_before_grasp(monkeypatch, preview):
    cfg, pick, initial, near = camera_pick(monkeypatch, 'mychew')
    events = []

    def advise(product_id, measurement, model_path, *, initial_measurement):
        assert product_id == 'P003' and model_path == 'model.zip'
        assert initial_measurement is initial and measurement.center_mm == near.center_mm
        assert (measurement.top_z_mm, measurement.points) == (near.top_z_mm, near.points)
        events.append('추론')
        return real_advisor.Advice(model_path, enabled=True, observation=np.zeros(37),
                                   closing_yaw_deg=-90.0,
                                   offsets=real_advisor.RealOffsets(depth_mm=6, side_mm=2,
                                                                   force_delta_n=10))

    monkeypatch.setattr(real_advisor, 'advise', advise)
    monkeypatch.setattr(pick_test, 'refine_item', lambda *args, **kwargs: near)
    monkeypatch.setattr(pick_test, 'depth_to_base_points', lambda *_: None)
    monkeypatch.setattr(pick_test, 'execute_steps', lambda steps, *_: events.append(steps))
    robot = SimpleNamespace(check_reachable=lambda task: events.append(task),
                            ik_ok_for_solution=lambda *_: True, current_solution_space=lambda: 0,
                            current_posx=lambda: pick.look)
    camera = SimpleNamespace(capture=lambda *_: (np.zeros((1, 1)), None))
    fixed = pick_test.execute_pick(pick, robot, None, camera, cfg, print,
                                   residual_model='model.zip', preview=preview)

    baseline = events[2]
    assert events[0] is pick.task and events[3:5] == ['추론', fixed.task]
    x, y = baseline.poses['grasp'][:2]
    target_width = baseline.grip_width_mm - MotionConfig.from_config(cfg).squeeze_for('jelly_red')
    closed_tip_offset = tip_offset_mm(target_width, GraspConfig.from_config(cfg))
    z = cfg['table']['z_mm'] + cfg['safety']['z_above_table_min_mm'] + closed_tip_offset
    assert fixed.task.poses['grasp'][:3] == pytest.approx((x, y - 2, z))
    assert fixed.task.grip_force_n == pytest.approx(10.4)
    assert all(step.kind != GRIPPER_GRIP for step in events[1])
    if preview:
        assert len(events) == 5
    else:
        assert events[5] is fixed.steps
        assert next(step for step in fixed.steps if step.kind == GRIPPER_GRIP).force_n == 10.4


def test_oreo_ignores_policy_depth_and_keeps_fingertip_limit(monkeypatch):
    from robot_control.pick_residual import apply_advice

    cfg, pick, _, near = camera_pick(monkeypatch, 'oreo')
    advice = real_advisor.Advice('model.zip', enabled=True, closing_yaw_deg=90,
                                 offsets=real_advisor.RealOffsets(depth_mm=7, side_mm=2))
    corrected = apply_advice(pick.task, pick.item, near, advice, cfg)
    assert corrected.poses['grasp'][1] == pytest.approx(pick.task.poses['grasp'][1] + 2)
    without_depth = replace(advice, offsets=replace(advice.offsets, depth_mm=0))
    assert corrected.poses['grasp'] == apply_advice(pick.task, pick.item, near, without_depth,
                                                   cfg).poses['grasp']
    assert corrected.poses['grasp'][2] > pick.task.poses['grasp'][2]


def test_missing_model_uses_rule_plan(monkeypatch):
    from robot_control.pick_residual import residual_task

    cfg, pick, initial, near = camera_pick(monkeypatch, 'pepero')
    logs = []
    assert residual_task(pick.task, pick.item, initial, near, '', cfg, logs.append) is pick.task
    assert '규칙 사용' in logs[-1]


@pytest.mark.parametrize('error', [VisionError('VISION_FAILED', '재측정 실패'),
                                   SafetyError('IK_FAILED', 'grasp', '보정 자세 거절')])
def test_preview_failure_does_not_recover_toward_item(monkeypatch, error):
    def fail(*args, **kwargs):
        raise error

    monkeypatch.setattr(pick_test, 'execute_pick', fail)
    logs = []
    pick = SimpleNamespace(name='mychew', requires_residual=False, supervised_trial=False)
    assert not pick_test.run_one_with_vision(pick, None, None, None,
                                             {}, logs.append, preview=True)
    assert str(error) in logs[-1]


def test_trial_aborts_before_lowering_when_advice_is_unavailable(monkeypatch):
    from robot_control import pick_residual

    cfg, pick, _, near = camera_pick(monkeypatch, 'mychew')
    pick.requires_residual = True
    pick.supervised_trial = True
    motion = []
    monkeypatch.setattr(pick_test, 'refine_item', lambda *args, **kwargs: near)
    monkeypatch.setattr(pick_test, 'depth_to_base_points', lambda *_: None)
    monkeypatch.setattr(pick_test, 'execute_steps', lambda steps, *_: motion.append(steps))
    monkeypatch.setattr(pick_residual, 'residual_task', lambda task, *_, **__: task)
    robot = SimpleNamespace(check_reachable=lambda _: None, ik_ok_for_solution=lambda *_: True,
                            current_solution_space=lambda: 0, current_posx=lambda: pick.look)
    camera = SimpleNamespace(capture=lambda *_: (np.zeros((1, 1)), None))

    with pytest.raises(VisionError, match='RESIDUAL_REQUIRED'):
        pick_test.run_one_with_vision(pick, robot, None, camera, cfg, print,
                                      residual_model='model.zip')
    assert len(motion) == 1
    assert all(step.kind != GRIPPER_GRIP for step in motion[0])
