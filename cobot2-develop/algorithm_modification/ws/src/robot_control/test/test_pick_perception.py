"""pick_test 의 인지 결과 · 손목 카메라 보정 흐름 시험 (가짜 로봇 · 카메라, ROS 없음)."""
import copy

import pytest

from robot_control.config import load_config
from robot_control.motion_steps import MOVE_JOINT, MOVE_LINE
from robot_control.pick_test import (TARGET_BOX, apply_overrides, plan_picks, run_one_with_vision,
                                     select_scene_items)
from robot_control.task import ItemSpec
from robot_control.vision_refine import VisionConfig
from test_vision_refine import INTR, render_depth


def scene_item(kind, x, y, yaw=0.0, name=None, cfg=None):
    raw = (cfg or load_config())['items'][kind]
    return ItemSpec(name or f'{kind}_1', raw['product_id'], tuple(raw['size_mm']), (x, y), yaw,
                    raw.get('grip_force_n', 0.0), kind)


@pytest.fixture
def cfg():
    c = apply_overrides(load_config(), '', '', vision='on')
    c['vision']['z_correction_mm'] = 0.0      # 합성 영상은 높이 오차가 없음 (실물 보정값은 끔)
    return c


class FakeRobot:
    def __init__(self):
        self.calls, self.pose = [], None

    def check_reachable(self, task):
        self.calls.append(('ik', task.item_id))

    def current_solution_space(self):
        return 2

    def ik_ok_for_solution(self, posx, sol):
        return True

    def current_posx(self):
        return list(self.pose)

    def move_joints_to(self, posj, stage):
        self.calls.append(('movej', stage))

    def move_joint_to(self, posx, stage):
        self.pose = list(posx)
        self.calls.append(('movejx', stage))

    def move_line_to(self, posx, vel, stage):
        self.pose = list(posx)
        self.calls.append(('movel', stage, tuple(round(v, 1) for v in posx[:2])))

    def lower_until_contact(self, posx, vel, stage):
        self.pose = list(posx)
        return posx[2] - 20.0


class FakeGripper:
    def __init__(self):
        self.calls = []

    def open(self, width):
        self.calls.append(('open', width))

    def grip(self, width, force):
        self.calls.append(('grip', width, force))
        return None


class FakeCamera:
    """capture() 순간 로봇 자세에서 truth 물건들을 찍은 합성 깊이 영상."""

    def __init__(self, robot, truth, vcfg):
        self.robot, self.truth, self.vcfg = robot, truth, vcfg

    def capture(self, timeout_s, settle_s):
        return render_depth(self.robot.current_posx(), self.vcfg, self.truth), INTR


def test_select_scene_items_box_order_is_big_first(cfg):
    scene = [scene_item('mychew', 600, -270), scene_item('oreo', 650, -100),
             scene_item('pepero', 640, -185), scene_item('monshell', 390, -170)]
    picked = select_scene_items(cfg, scene, 'all', TARGET_BOX)
    assert [it.kind for it in picked] == ['oreo', 'pepero', 'mychew']
    assert [it.kind for it in select_scene_items(cfg, scene, 'pepero')] == ['pepero']


def test_box_target_uses_kind_and_rejects_second_of_same_kind(cfg):
    cfg = apply_overrides(cfg, '', '', vision='off')
    first = scene_item('oreo', 650, -100, name='inst_a')
    second = scene_item('oreo', 560, -40, name='inst_b')
    planned, rejected = plan_picks(cfg, [first, second], [first, second], TARGET_BOX)
    assert [p.name for p in planned] == ['inst_a']
    assert len(rejected) == 1 and '이미 씀' in rejected[0]


def test_vision_plan_goes_to_look_pose_before_approach(cfg):
    item = scene_item('oreo', 560, -150)
    planned, rejected = plan_picks(cfg, [item], [item])
    assert rejected == []
    pick = planned[0]
    assert pick.look is not None and pick.look[2] > pick.task.poses['pre_grasp'][2]
    kinds = [(s.kind, s.label) for s in pick.steps[:4]]
    assert kinds[2][0] == MOVE_JOINT and '촬영' in kinds[2][1]
    assert kinds[3][0] == MOVE_LINE and '보정된 접근점' in kinds[3][1]


def test_run_with_vision_grasps_at_measured_position(cfg):
    believed = scene_item('oreo', 560, -150)
    truth = scene_item('oreo', 570, -144, yaw=6.0)
    planned, _ = plan_picks(cfg, [believed], [believed])
    robot, gripper = FakeRobot(), FakeGripper()
    camera = FakeCamera(robot, [truth], VisionConfig.from_config(cfg))
    logs = []
    run_one_with_vision(planned[0], robot, gripper, camera, cfg, logs.append)
    assert any('성공' in line for line in logs), logs
    grasp_moves = [c for c in robot.calls if c[0] == 'movel' and 'grasp' in c[1]]
    assert grasp_moves and grasp_moves[0][2] == pytest.approx((570.0, -144.0), abs=3.0)


def test_run_with_vision_mismatch_does_not_grip_and_recovers(cfg):
    believed = scene_item('oreo', 560, -150)
    truth = scene_item('oreo', 560, -95)                  # 55 mm 차이 → 집지 않음
    planned, _ = plan_picks(cfg, [believed], [believed])
    robot, gripper = FakeRobot(), FakeGripper()
    camera = FakeCamera(robot, [truth], VisionConfig.from_config(cfg))
    logs = []
    run_one_with_vision(planned[0], robot, gripper, camera, cfg, logs.append)
    assert any('VISION_MISMATCH' in line for line in logs)
    assert not any(c[0] == 'grip' for c in gripper.calls)
    assert robot.calls[-1][1] == '실패 후 상승'


def test_vision_off_keeps_original_steps(cfg):
    off = apply_overrides(copy.deepcopy(cfg), '', '', vision='off')
    item = scene_item('oreo', 560, -150)
    planned, _ = plan_picks(off, [item], [item], vision=False)
    assert planned[0].look is None
    assert '물건 위 접근점' in planned[0].steps[2].label


def test_far_item_uses_flipped_camera_side_and_grasps(cfg):
    """실제 배치의 오레오 (x 684): 손목 0° 로는 카메라를 맞추면 손끝이 도달 범위 밖 → 180° 로 돌려 촬영."""
    believed = scene_item('oreo', 684.3, -101.0)
    truth = scene_item('oreo', 690.0, -96.0, yaw=4.0)
    planned, rejected = plan_picks(cfg, [believed], [believed])
    assert rejected == []
    assert planned[0].look[3] == pytest.approx(180.0)          # 그리퍼용처럼 0° 로 접지 않음
    robot, gripper = FakeRobot(), FakeGripper()
    camera = FakeCamera(robot, [truth], VisionConfig.from_config(cfg))
    logs = []
    run_one_with_vision(planned[0], robot, gripper, camera, cfg, logs.append)
    assert any('성공' in line for line in logs), logs
    grasp = [c for c in robot.calls if c[0] == 'movel' and '(grasp)' in c[1]][0]
    assert grasp[2] == pytest.approx((690.0, -96.0), abs=3.0)
