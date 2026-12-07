"""push.py · motion_steps 밀기 단계 · robot.push_until_contact 시험 (가짜 로봇 · 가짜 DSR, ROS 없음)."""
import pytest

from robot_control.config import load_config
from robot_control.executor import execute_steps
from robot_control.grasp_geometry import GraspConfig, GraspError, tip_offset_mm
from robot_control.motion_steps import (GRIPPER_OPEN, MOVE_JOINT, MOVE_LINE, PUSH_BY_CONTACT,
                                        MotionConfig, push_place_steps, push_steps)
from robot_control.pick_test import plan_pick_tests
from robot_control.push import (PushConfig, PushDirection, PushMove, build_push_task,
                                item_push_force_n, judge_push)
from robot_control.robot import DoosanRobot, MotionError, RobotSettings
from robot_control.task import ItemSpec

PLUS_Y = PushDirection('y', 1)
MINUS_X = PushDirection('x', -1)


@pytest.fixture(scope='module')
def cfg():
    return load_config()


@pytest.fixture(scope='module')
def pcfg(cfg):
    return PushConfig.from_config(cfg)


def pepero(cfg, x=500.0, y=0.0, yaw=0.0):
    raw = cfg['items']['pepero']
    return ItemSpec('pepero_1', raw['product_id'], tuple(raw['size_mm']), (x, y), yaw, 0.0,
                    'pepero')


# ---------------------------------------------------------------- 방향 · 힘
def test_direction_sets_force_only_on_push_axis():
    move = PushMove(MINUS_X, 4.0, 10.0)
    assert move.force_vector() == [-4.0, 0, 0, 0, 0, 0]
    assert move.selection() == [1, 0, 0, 0, 0, 0]
    assert PushMove(PLUS_Y, 3.0, 10.0).force_vector() == [0, 3.0, 0, 0, 0, 0]
    assert move.moved_mm([500, 0, 0], [492, 0, 0]) == pytest.approx(8.0)   # −x 로 8 mm
    with pytest.raises(ValueError):
        PushDirection('z', 1)


def test_force_is_per_item_and_never_above_max(cfg, pcfg):
    assert item_push_force_n(cfg, 'pepero', pcfg) == cfg['items']['pepero']['push_force_n']
    assert item_push_force_n(cfg, 'unknown', pcfg) == pcfg.default_force_n
    strong = {'items': {'heavy': {'push_force_n': 99.0}}}
    assert item_push_force_n(strong, 'heavy', pcfg) == pcfg.max_force_n
    move = PushMove(PLUS_Y, 3.0, 10.0)
    assert pcfg.contact_force_n(move) == pytest.approx(3.0 * pcfg.contact_ratio)


# ---------------------------------------------------------------- 판정: 힘 + 거리
def test_judge_push_uses_force_and_distance(pcfg):
    move = PushMove(PLUS_Y, 3.0, 10.0)
    assert judge_push(9.0, True, move, pcfg) is None                              # 벽에 닿음
    assert judge_push(2.0, True, move, pcfg)[0] == 'PUSH_BLOCKED'                  # 마찰 · 옆 물건
    too_far = pcfg.max_travel_mm(move) + 1
    assert judge_push(too_far, False, move, pcfg)[0] == 'PUSH_NO_WALL'           # 벽이 없음


# ---------------------------------------------------------------- 빈손 밀기 자세 · 단계
def test_push_task_starts_behind_item_side_at_push_depth(cfg, pcfg):
    item, floor = pepero(cfg), 40.0
    task = build_push_task(item, floor, PushMove(PLUS_Y, 3.0, 10.0), pcfg,
                           GraspConfig.from_config(cfg))
    behind = item.width_mm / 2 + pcfg.pusher_half_mm + pcfg.finger_clearance_mm   # yaw 0 → y 는 짧은 변
    tip = tip_offset_mm(0.0, GraspConfig.from_config(cfg))
    assert task.start_posx[:2] == pytest.approx([500.0, -behind])
    assert task.start_posx[2] == pytest.approx(floor + item.height_mm - pcfg.push_depth_mm + tip)
    assert task.above_posx[:2] == task.start_posx[:2] and task.above_posx[2] > task.start_posx[2]


def test_push_task_rejects_depth_deeper_than_item(cfg, pcfg):
    thin = ItemSpec('thin', 'x', (100.0, 50.0, 8.0), (500.0, 0.0), 0.0, 0.0, 'thin')
    with pytest.raises(GraspError):
        build_push_task(thin, 40.0, PushMove(PLUS_Y, 3.0, 10.0), pcfg,
                        GraspConfig.from_config(cfg))


def test_push_steps_order(cfg, pcfg):
    task = build_push_task(pepero(cfg), 40.0, PushMove(PLUS_Y, 3.0, 10.0), pcfg,
                           GraspConfig.from_config(cfg))
    steps = push_steps(task, MotionConfig.from_config(cfg))
    assert [s.kind for s in steps] == [GRIPPER_OPEN, MOVE_JOINT, MOVE_LINE, PUSH_BY_CONTACT,
                                       MOVE_LINE]
    assert steps[0].width_mm == 0.0                       # 오므림
    assert steps[3].push == task.move and steps[3].force_n == 3.0


# ---------------------------------------------------------------- 잡고 밀기 단계
def test_push_place_goes_down_before_wall_then_pushes_then_opens(cfg):
    task = plan_pick_tests(cfg, ['pepero'])[0][0].task
    move = PushMove(MINUS_X, 3.0, 10.0)
    steps = push_place_steps(task, move, MotionConfig.from_config(cfg))
    kinds = [s.kind for s in steps]
    push_i = kinds.index(PUSH_BY_CONTACT)
    assert kinds[push_i + 1] == GRIPPER_OPEN              # 다 민 뒤에 연다
    place = task.poses['place']
    release = steps[push_i - 1].posx                      # ⑦ 놓는 높이 (벽 앞)
    assert release[0] == pytest.approx(place[0] + 10.0)   # −x 로 밀 거라 +x 쪽 10 mm 앞
    assert release[1:3] == pytest.approx(place[1:3])
    assert steps[push_i].posx == release


# ---------------------------------------------------------------- executor 연결
class FakeRobot:
    def __init__(self):
        self.calls = []

    def move_joint_to(self, posx, stage):
        self.calls.append('movejx')

    def move_line_to(self, posx, vel, stage):
        self.calls.append('movel')

    def push_until_contact(self, posx, move, vel, stage):
        self.calls.append(('push', move.direction.axis, move.direction.sign, move.force_n))
        return move.expect_mm


class FakeGripper:
    def open(self, width):
        pass


def test_executor_sends_push_step_to_robot(cfg, pcfg):
    task = build_push_task(pepero(cfg), 40.0, PushMove(PLUS_Y, 3.0, 10.0), pcfg,
                           GraspConfig.from_config(cfg))
    robot = FakeRobot()
    execute_steps(push_steps(task, MotionConfig.from_config(cfg)), robot, FakeGripper(), 8.0,
                  log=lambda _: None)
    assert ('push', 'y', 1, 3.0) in robot.calls


# ---------------------------------------------------- DoosanRobot.push_until_contact (가짜 DSR)
class FakeDsr:
    """y 로 1 mm 씩 움직이다 contact_at_mm 에서 반력이 생기는 DSR_ROBOT2 흉내.

    check_force_condition: ROS 2 는 만족 = 0, 불만족 = −1 (DRL 과 반대).
    """
    DR_BASE, DR_AXIS_X, DR_AXIS_Y, DR_FC_MOD_REL = 0, 0, 1, 1

    def __init__(self, contact_at_mm=None):
        self.y, self.contact_at, self.calls = 0.0, contact_at_mm, []

    def movel(self, *a, **k):
        return 0

    def set_ref_coord(self, ref):
        return 0

    def task_compliance_ctrl(self, stiffness):
        self.calls.append('compliance')
        return 0

    def set_desired_force(self, fd, sel, mod):
        self.calls.append(('force', tuple(fd), tuple(sel)))
        return 0

    def check_force_condition(self, axis, min, ref):
        self.calls.append(('check', axis, min))
        touched = self.contact_at is not None and self.y >= self.contact_at
        if not touched:
            self.y += 1.0
        return 0 if touched else -1

    def get_current_posx(self, ref):
        return [500.0, self.y, 50.0, 180.0, 180.0, 0.0], 2

    def release_force(self):
        self.calls.append('release_force')

    def release_compliance_ctrl(self):
        self.calls.append('release_compliance')


def fake_robot(cfg, dsr):
    robot = DoosanRobot.__new__(DoosanRobot)          # DSR_ROBOT2 import 없이 만듦
    robot._dsr, robot._posx, robot._posj = dsr, list, list
    robot._settings, robot._log = RobotSettings.from_config(cfg), lambda _: None
    return robot


@pytest.fixture
def no_sleep(monkeypatch):
    monkeypatch.setattr('robot_control.robot.time.sleep', lambda _: None)


def test_robot_push_stops_at_wall_and_releases_force(cfg, pcfg, no_sleep):
    dsr = FakeDsr(contact_at_mm=10.0)
    move = PushMove(PLUS_Y, 3.0, 10.0)
    start = [500.0, 0.0, 50.0, 180, 180, 0]
    moved = fake_robot(cfg, dsr).push_until_contact(start, move, 10.0, 't')
    assert moved == pytest.approx(10.0)
    assert ('force', (0, 3.0, 0, 0, 0, 0), (0, 1, 0, 0, 0, 0)) in dsr.calls
    assert ('check', FakeDsr.DR_AXIS_Y, pytest.approx(3.0 * pcfg.contact_ratio)) in dsr.calls
    assert dsr.calls[-2:] == ['release_force', 'release_compliance']


def test_robot_push_blocked_early_raises_after_release(cfg, no_sleep):
    dsr = FakeDsr(contact_at_mm=2.0)
    with pytest.raises(MotionError) as e:
        fake_robot(cfg, dsr).push_until_contact([500.0, 0.0, 50.0, 180, 180, 0],
                                                PushMove(PLUS_Y, 3.0, 10.0), 10.0, 't')
    assert e.value.code == 'PUSH_BLOCKED'
    assert dsr.calls[-2:] == ['release_force', 'release_compliance']


def test_robot_push_without_wall_fails(cfg, no_sleep):
    dsr = FakeDsr(contact_at_mm=None)
    with pytest.raises(MotionError) as e:
        fake_robot(cfg, dsr).push_until_contact([500.0, 0.0, 50.0, 180, 180, 0],
                                                PushMove(PLUS_Y, 3.0, 10.0), 10.0, 't')
    assert e.value.code == 'PUSH_NO_WALL'
    assert dsr.calls[-2:] == ['release_force', 'release_compliance']
