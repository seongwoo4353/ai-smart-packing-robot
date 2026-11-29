"""grip_probe.py 시험: 쥐는 동안 팔 힘(get_tool_force)을 읽어 로그로 남기는지 (가짜 로봇 · 그리퍼 · 시계)."""
from robot_control.executor import execute_steps
from robot_control.grip_probe import GripForceProbe
from robot_control.motion_steps import GRIPPER_GRIP, GRIPPER_OPEN, MOVE_LINE, Step
from robot_control.pick_test import combine_hooks


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeRobot:
    """닫는 동안 손끝이 작업대에 닿아 Fz 가 오르는 상황 (기준 −2 → 쥔 뒤 +4)."""

    def __init__(self, clock, fz_after=4.0):
        self.clock, self.fz_after, self.gripping = clock, fz_after, False
        self.moves = []

    def tool_force(self):
        fz = self.fz_after if self.gripping else -2.0
        return [0.1, 0.2, fz, 0.0, 0.0, 0.0]

    def move_line_to(self, posx, vel, stage):
        self.moves.append(stage)


class FakeGripper:
    def __init__(self, robot, clock):
        self.robot, self.settle_s = robot, 0.2
        self.sleep = clock.sleep

    def open(self, width):
        self.sleep(self.settle_s)

    def grip(self, width, force):
        self.robot.gripping = True
        self.sleep(self.settle_s)
        return None


def steps():
    return [Step('벌리기', GRIPPER_OPEN, width_mm=110.0),
            Step('③ 잡는 높이', MOVE_LINE, (0, 0, 5.8, 180, 180, 0), 20.0),
            Step('잡기', GRIPPER_GRIP, width_mm=79.0, force_n=8.0, expect_mm=85.0),
            Step('④ 천천히 들기', MOVE_LINE, (0, 0, 25.8, 180, 180, 0), 20.0),
            Step('④ 접근점까지', MOVE_LINE, (0, 0, 35.8, 180, 180, 0), 50.0),
            Step('⑤ 다음', MOVE_LINE, (0, 0, 99.0, 180, 180, 0), 50.0)]


def run(fz_after=4.0):
    clock = FakeClock()
    robot = FakeRobot(clock, fz_after)
    gripper = FakeGripper(robot, clock)
    logs = []
    probe = GripForceProbe(robot, gripper, logs.append, period_s=0.05, clock=clock,
                           sleep=clock.sleep)
    execute_steps(steps(), robot, gripper, 8.0, log=lambda _: None, on_step=probe)
    return logs, gripper, clock


def test_probe_reports_force_change_while_closing_and_after():
    logs, _, _ = run(fz_after=4.0)
    text = '\n'.join(logs)
    assert '기준 F[0.1, 0.2, -2.0] N' in text
    assert '닫는 동안 ΔFz' in text and '+6.0' in text            # −2 → +4
    assert '가장 큰 ΔFz +6.0 N' in text
    assert '쥔 뒤: ΔFz +6.0 N' in text and '처음 든 뒤: ΔFz +6.0 N' in text


def test_probe_restores_gripper_sleep_and_keeps_motion():
    _, gripper, clock = run()
    assert gripper.sleep == clock.sleep                    # 쥐기 뒤 원래 기다리기로 돌아옴
    assert clock.now >= 0.4                                # 벌리기 0.2 + 쥐기 0.2 (닫는 시간 그대로)


def test_probe_survives_force_read_failure():
    class Broken(FakeRobot):
        def tool_force(self):
            raise RuntimeError('service down')
    clock = FakeClock()
    robot = Broken(clock)
    gripper = FakeGripper(robot, clock)
    logs = []
    probe = GripForceProbe(robot, gripper, logs.append, clock=clock, sleep=clock.sleep)
    execute_steps(steps(), robot, gripper, 8.0, log=lambda _: None, on_step=probe)
    assert robot.moves[-1] == '⑤ 다음'                     # 힘을 못 읽어도 동작은 끝까지
    assert any('힘 읽기 실패' in line for line in logs)


def test_combine_hooks_runs_all_and_none_when_empty():
    calls = []
    hook = combine_hooks(None, lambda s: calls.append('a'), lambda s: calls.append('b'))
    hook(Step('x', MOVE_LINE))
    assert calls == ['a', 'b']
    assert combine_hooks(None, None) is None
