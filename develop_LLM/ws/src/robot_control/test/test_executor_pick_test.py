"""executor.py · pick_test.py 시험: 가짜 로봇 · 그리퍼로 실행 순서와 실패 처리를 확인."""
import pytest

from robot_control.config import load_config
from robot_control.executor import execute_steps, grip_and_check
from robot_control.pick_test import apply_overrides, plan_pick_tests, run_one, selected_names
from robot_control.robot import MotionError


class FakeRobot:
    def __init__(self):
        self.calls = []

    def check_reachable(self, task):
        self.calls.append(('ik', task.item_id))

    def move_joints_to(self, posj, stage):
        self.calls.append(('movej', tuple(posj)))

    def move_joint_to(self, posx, stage):
        self.calls.append(('movejx', round(posx[2], 1)))

    def move_line_to(self, posx, vel, stage):
        self.calls.append(('movel', round(posx[2], 1), vel))

    def lower_until_contact(self, posx, vel, stage):
        self.calls.append(('contact', round(posx[2], 1)))
        return posx[2] - 20.0


class FakeGripper:
    def __init__(self, measured=None):
        self.calls, self.measured = [], measured

    def open(self, width):
        self.calls.append(('open', width))

    def grip(self, width, force):
        self.calls.append(('grip', width, force))
        return self.measured


def oreo_pick(cfg=None):
    planned, _ = plan_pick_tests(cfg or load_config(), ['oreo'])
    return planned[0]


def test_all_plans_three_snacks_and_rejects_monshell():
    cfg = load_config()
    planned, rejected = plan_pick_tests(cfg, ['oreo', 'pepero', 'mychew', 'monshell'])
    assert [p.name for p in planned] == ['oreo', 'pepero', 'mychew']
    assert len(rejected) == 1 and 'GRIP_WIDTH_EXCEEDED' in rejected[0]


def test_selected_names():
    cfg = load_config()
    assert selected_names(cfg, 'all') == ['oreo', 'pepero', 'mychew']
    with pytest.raises(ValueError):
        selected_names(cfg, 'banana')


def oreo_grip():
    """robot.yaml 오레오 쥐는 폭(짧은 변) · 힘."""
    raw = load_config()['items']['oreo']
    return float(raw['size_mm'][1]), float(raw['grip_force_n'])


def z_of(pick, stage):
    return round(pick.task.poses[stage][2], 1)


def test_execute_runs_every_step_in_order():
    pick, robot, gripper = oreo_pick(), FakeRobot(), FakeGripper(measured=None)
    execute_steps(pick.steps, robot, gripper, 8.0, log=lambda m: None)
    grasp_z = z_of(pick, 'grasp')
    home = tuple(load_config()['waypoints']['table_hub'])
    assert robot.calls[:4] == [('movej', home),                             # 집는 거점
                               ('movejx', z_of(pick, 'pre_grasp')),         # 물건 위 접근점
                               ('movel', round(grasp_z + 30.0, 1), 50.0),   # 감속점
                               ('movel', grasp_z, 20.0)]                    # 잡는 높이, 천천히
    assert robot.calls[-1] == ('movej', home)                               # 놓는 거점
    # 집으러 갈 때 폭 + 30, 놓을 때 폭 + 20, 쥘 때 폭 − 2 (robot.yaml items.oreo 에서 계산)
    w, force = oreo_grip()
    assert gripper.calls == [('open', w + 30.0), ('grip', w - 2.0, force), ('open', w + 20.0)]


def test_grasp_failed_when_fingers_close_too_far():
    pick, robot, gripper = oreo_pick(), FakeRobot(), FakeGripper(measured=3.0)
    with pytest.raises(MotionError) as err:
        execute_steps(pick.steps, robot, gripper, 8.0, log=lambda m: None)
    assert err.value.code == 'GRASP_FAILED'


def test_run_one_recovers_after_failure():
    """잡기 실패 → 그리퍼 열고 물건 위(pre_grasp)로 올라간다."""
    pick, robot, gripper = oreo_pick(), FakeRobot(), FakeGripper(measured=3.0)
    run_one(pick, robot, gripper, 8.0, log=lambda m: None)
    assert gripper.calls[-1] == ('open', oreo_grip()[0] + 30.0)   # 실패 후 집을 때 벌림으로 열기
    assert robot.calls[-1] == ('movel', z_of(pick, 'pre_grasp'), 20.0)


def test_overrides_do_not_change_original():
    cfg = load_config()
    changed = apply_overrides(cfg, 'modbus', 'true')
    assert changed['gripper']['mode'] == 'modbus' and changed['place_force']['enabled'] is True
    assert cfg['gripper']['mode'] == 'virtual'


def test_tcp_none_override_skips_tcp():
    cfg = load_config()
    assert apply_overrides(cfg, '', '', 'none')['robot']['tcp'] == ''
    assert apply_overrides(cfg, '', '', '')['robot']['tcp'] == 'GripperDA_v1'


def test_switch_parameters_accept_bool_and_text():
    from robot_control.pick_test import as_switch
    base = load_config()
    assert as_switch('') is None and as_switch(True) is True and as_switch('off') is False
    on = apply_overrides(base, '', True, vision='on')          # -p place_force:=true 는 BOOL 로 옴
    assert on['place_force']['enabled'] is True and on['vision']['enabled'] is True
    off = apply_overrides(base, '', 'false', vision=False)
    assert off['place_force']['enabled'] is False and off['vision']['enabled'] is False


# ---------------------------------------------------------------- 2026-11-30 빈손 확인 (잡힘 감지 비트)
class DetectGripper(FakeGripper):
    def __init__(self, measured, detected, mode='strict', strict_width=True):
        super().__init__(measured)
        self.detected, self.detect_mode, self.check_strict = detected, mode, strict_width

    def grip_detected(self):
        return self.detected


def grip_step():
    return next(s for s in oreo_pick().steps if s.kind == 'grip')


def test_empty_hand_fails_even_if_width_looks_right():
    """빈손이면 목표 폭(물건 폭 − 2)에서 멈춰 폭 확인은 통과 → 잡힘 비트로 실패."""
    step = grip_step()
    with pytest.raises(MotionError) as e:
        grip_and_check(step, DetectGripper(step.width_mm, False), 8.0, lambda m: None)
    assert e.value.code == 'GRASP_FAILED' and '빈손' in str(e.value)


def test_empty_hand_with_unreadable_width_still_fails():
    """11-30 20:12 실물과 같은 상황: 폭 0.0(→ 못 읽음) + warn → 예전엔 통과. 이제 잡힘 비트로 실패."""
    with pytest.raises(MotionError):
        grip_and_check(grip_step(), DetectGripper(None, False, strict_width=False), 8.0, lambda m: None)


def test_empty_hand_warn_and_off_modes_continue():
    logs = []
    grip_and_check(grip_step(), DetectGripper(None, False, mode='warn'), 8.0, logs.append)
    assert any('warn' in m for m in logs)
    g = DetectGripper(None, False, mode='off')
    grip_and_check(grip_step(), g, 8.0, lambda m: None)


def test_grip_detected_passes():
    step = grip_step()
    grip_and_check(step, DetectGripper(step.expect_mm, True), 8.0, lambda m: None)


def test_unreadable_status_falls_back_to_width_check():
    step = grip_step()
    with pytest.raises(MotionError):
        grip_and_check(step, DetectGripper(3.0, None), 8.0, lambda m: None)
