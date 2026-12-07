"""grip_measure: 힘 순서 · 마찰 계산 · 흔들기 경로 · 시험 흐름 (가짜 그리퍼 · 로봇, ROS 없음)."""
import csv

import pytest

from robot_control.grip_measure import (MeasureLog, MeasureSession, MeasureSettings, ShakeMotion,
                                        force_schedule, friction_range, scale_to_newton,
                                        shake_waypoints)
from robot_control.rg2_reader import NoReader, Reading

START = [400.0, -300.0, 120.0, 0.0, 180.0, 0.0]


def settings(test='crush', **changes):
    values = dict(test=test, item='oreo', width_mm=52.0, mass_g=100.0, force_start=3.0, force_step=1.0,
                  force_max=6.0, force_min=2.0, squeeze_mm=15.0, open_margin_mm=20.0, hold_s=0.0,
                  lift_mm=30.0, vel_mm_s=50.0, shake=ShakeMotion())
    values.update(changes)
    return MeasureSettings(**values)


class FakeGripper:
    def __init__(self):
        self.calls = []

    def open(self, width_mm):
        self.calls.append(('open', width_mm))

    def grip(self, width_mm, force_n):
        self.calls.append(('grip', width_mm, force_n))


class FakeRobot:
    def __init__(self):
        self.moves = []

    def current_posx(self):
        return list(START)

    def move_line_to(self, target, vel_mm_s, stage):
        self.moves.append((list(target), vel_mm_s))

    def tool_force(self):
        return [0.0, 0.0, -1.0, 0.0, 0.0, 0.0]


class FixedReader(NoReader):
    def read(self, function='FC3'):
        return Reading(function, width_raw=500, status_raw=0b10)


def answers(*replies):
    queue = list(replies)
    return lambda _prompt: queue.pop(0)


def session(test_settings, replies, tmp_path, robot=None, reader=None, safe=True):
    return MeasureSession(test_settings, FakeGripper(), reader or NoReader(), MeasureLog(tmp_path),
                          lambda _msg: None, robot=robot,
                          check_pose=lambda _pose: [] if safe else [('UNSAFE_POSE', '작업대 아래')],
                          ask=answers(*replies), sleep=lambda _s: None)


def rows(log: MeasureLog):
    with log.path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def test_force_schedule_goes_up_and_down_including_end():
    assert force_schedule(3, 1, 6) == [3, 4, 5, 6]
    assert force_schedule(6, 0.5, 4.5) == [6, 5.5, 5, 4.5]
    assert force_schedule(3, 2, 6) == [3, 5, 6]


def test_settings_reject_force_above_rg2_limit_and_unknown_test():
    with pytest.raises(ValueError):
        settings(force_max=50.0)
    with pytest.raises(ValueError):
        settings(test='squeeze')


def test_target_width_squeezes_below_item_so_force_limit_stops_gripper():
    assert settings().target_width_mm == 37.0
    assert settings().open_width_mm == 72.0


def test_friction_range_from_held_and_dropped_force():
    text = friction_range(100.0, held_force_n=3.0, dropped_force_n=2.0)
    assert 'μ < 0.25' in text and 'μ ≥ 0.16' in text


def test_scale_reading_in_grams_or_newton():
    assert scale_to_newton('510g') == pytest.approx(5.003, abs=1e-3)
    assert scale_to_newton('5.0N') == 5.0
    assert scale_to_newton('abc') is None


def test_shake_path_matches_sim_and_returns_to_start():
    path = shake_waypoints(START, ShakeMotion())
    poses = {name: pose for name, pose, _ in path}
    assert poses['들기'][2] == 170.0
    assert poses['옆으로 + 회전'][1] == -200.0 and poses['옆으로 + 회전'][5] == 30.0
    assert poses['흔들기 1 위'][2] == 215.0 and poses['흔들기 1 아래'][2] == 185.0
    assert sum(fast for _, _, fast in path) == 7
    assert path[-1][1] == START


def test_crush_stops_at_first_crushed_force_and_logs_each_grip(tmp_path):
    run = session(settings(), ['', 'n', '', 'n', '', 'y 모서리 눌림'], tmp_path, reader=FixedReader())
    run.run()
    logged = rows(run.file)
    assert [row['force_set_n'] for row in logged] == ['3.0', '4.0', '5.0']
    assert [row['result'] for row in logged] == ['ok', 'ok', 'crushed']
    assert logged[0]['width_read_mm'] == '50.0' and logged[0]['gripped_bit'] == '1'
    assert ('grip', 37.0, 5.0) in run.gripper.calls


def test_quit_before_grip_writes_nothing(tmp_path):
    run = session(settings(), ['q'], tmp_path)
    run.run()
    assert not run.file.path.exists()


def test_hold_lowers_force_until_drop_and_returns_arm_each_time(tmp_path):
    robot = FakeRobot()
    run = session(settings('hold', force_start=4.0, force_min=2.0), ['', '', 'y', '', 'n'], tmp_path, robot)
    run.run()
    assert [row['result'] for row in rows(run.file)] == ['held', 'dropped']
    assert [pose[2] for pose, _ in robot.moves] == [150.0, 120.0, 150.0, 120.0]


def test_shake_refuses_unsafe_path_before_gripping(tmp_path):
    run = session(settings('shake'), [''], tmp_path, FakeRobot(), safe=False)
    with pytest.raises(ValueError):
        run.run()
    assert run.gripper.calls == []


def test_shake_runs_full_path_and_records_slip(tmp_path):
    robot = FakeRobot()
    run = session(settings('shake', force_start=5.0), ['', '', '', '4 아래로'], tmp_path, robot)
    run.run()
    assert len(robot.moves) == len(shake_waypoints(START, ShakeMotion()))
    assert rows(run.file)[0]['result'] == 'slip_mm=4'
