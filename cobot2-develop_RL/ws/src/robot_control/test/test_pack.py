"""/pack 시험: goal 변환 · 미리 검사 (pack_plan) · 실행 · 결과 (pack_server.GoalRunner, pack_result).

PackingPlan 메시지는 SimpleNamespace 로 흉내 낸다 (ROS 없이).
"""
import math
import os
import sys
from types import SimpleNamespace as NS

import pytest

from robot_control.config import load_config
from robot_control.pack_plan import plan_goal
from robot_control.pack_result import PackFailure, make_result, to_reason
from robot_control.pack_server import GoalRunner
from robot_control.robot import MotionError


# ---------------------------------------------------------------- 가짜 goal
def quat_z(deg):
    half = math.radians(deg) / 2
    return NS(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


def packing_item(seq, iid, product_id, pick_xy_m, place_center_mm, placed_size_mm,
                 grip_axis_on_object='width', grip_axis_in_box='x', yaw_deg=0.0, tipped=False,
                 grip_width=50.0, open_width=None, release_width=None, place_method='',
                 grip_point_pick_m=None, grip_point_place_mm=None):
    pose = NS(position=NS(x=pick_xy_m[0], y=pick_xy_m[1], z=0.06), orientation=quat_z(yaw_deg))
    gp = grip_point_pick_m or (0.0, 0.0)
    gq = grip_point_place_mm or (0.0, 0.0)
    return NS(sequence=seq, instance_id=iid, product_id=product_id, is_icepack=False,
              pick_pose=NS(pose=pose),
              place_center_mm=NS(x=place_center_mm[0], y=place_center_mm[1], z=place_center_mm[2]),
              placed_size_mm=NS(x=placed_size_mm[0], y=placed_size_mm[1], z=placed_size_mm[2]),
              yaw_in_box_deg=90.0 if grip_axis_in_box == 'x' else 0.0,
              grip_axis_on_object=grip_axis_on_object, grip_axis_in_box=grip_axis_in_box,
              gripper_open_width_mm=open_width or grip_width + 20.0,
              gripper_release_width_mm=release_width or 0.0,
              gripper_grip_width_mm=grip_width,
              weight_g=0.0, tipped=tipped, tip_axis='', place_method=place_method,
              use_grip_point=grip_point_pick_m is not None,
              grip_point_pick_m=NS(x=gp[0], y=gp[1], z=0.06),
              grip_point_place_mm=NS(x=gq[0], y=gq[1], z=0.0))


def oreo_item(seq=1, iid='oreo_1', **kw):
    # 상자 안 오레오 자리 (11-28 robot.yaml 배치, 시험용 goal 값): 최소 모서리 (225, 12.5), 세로 50 × 220
    return packing_item(seq, iid, 'OREO_original', (0.6843, -0.101), (250.0, 122.5, 0.0),
                        (50.0, 220.0, 50.0), **kw)


PEPERO_WIDTH = float(load_config()['items']['pepero']['size_mm'][1])


def pepero_item(seq=2, iid='pepero_1', **kw):
    kw.setdefault('grip_width', PEPERO_WIDTH)   # robot.yaml 폭과 같게 (경고 없음)
    return packing_item(seq, iid, 'pepero_almond', (0.6534, -0.1846), (100.0, 72.5, 55.0),
                        (160.0, PEPERO_WIDTH, 20.0), grip_axis_in_box='y', **kw)


def plan_msg(items, box_xy_m=(0.33365, 0.07422), box_z_m=0.0355, inner=(340.0, 245.0, 100.0)):
    return NS(order_id='T-1', box_id='B003', replan_count=0,
              box_inner_mm=NS(x=inner[0], y=inner[1], z=inner[2]),
              box_pose=NS(position=NS(x=box_xy_m[0], y=box_xy_m[1], z=box_z_m),
                          orientation=quat_z(0.0)),
              items=items)


@pytest.fixture
def cfg():
    return load_config()


@pytest.fixture
def config_cfg(cfg):
    """상자 위치를 robot.yaml 실측값으로 쓰는 모드 (pack.box_frame: config, 11-29 전 기본)."""
    cfg['pack']['box_frame'] = 'config'
    return cfg


# ---------------------------------------------------------------- 변환 · 미리 검사
def test_goal_to_tasks_follows_plan_axes(cfg):
    goal = plan_goal(plan_msg([oreo_item(), pepero_item()]), cfg)
    assert goal.failure is None and goal.warnings == []
    oreo, pepero = goal.picks
    assert oreo.item.kind == 'oreo' and oreo.item.grip_axis == 'width'
    # 집기: 짧은 변 → 손가락이 BASE Y 로 닫힘 (손목 90), 놓기: 상자 x 축으로 닫힘 (손목 0)
    assert oreo.task.poses['grasp'][3] == pytest.approx(90.0)
    assert oreo.task.poses['place'][3] == pytest.approx(0.0)
    assert oreo.task.poses['place'][:2] == pytest.approx([333.65 + 250.0, 74.22 + 122.5])
    assert pepero.task.poses['place'][3] == pytest.approx(90.0)        # 상자 y 축으로 닫힘
    assert pepero.place.floor_z_mm == pytest.approx(35.5 + 55.0)        # 시험 goal 이 준 바닥 z 55
    assert oreo.task.place_hub == 'box_hub' and oreo.task.pick_hub == 'table_hub'


def test_tipped_item_stops_there_but_runs_items_before(cfg):
    goal = plan_goal(plan_msg([oreo_item(), pepero_item(tipped=True)]), cfg)
    assert [p.name for p in goal.picks] == ['oreo_1']
    assert goal.failure.instance_id == 'pepero_1'
    assert goal.failure.reason_code == 'ABORTED' and 'UNSUPPORTED' in goal.failure.message


def test_grip_length_too_wide_is_reported(cfg):
    goal = plan_goal(plan_msg([oreo_item(grip_axis_on_object='length', grip_width=220.0)]), cfg)
    assert goal.picks == []
    assert goal.failure.reason_code == 'ABORTED' and 'GRIP_WIDTH_EXCEEDED' in goal.failure.message


def test_unknown_product_and_duplicate_ids(cfg):
    goal = plan_goal(plan_msg([packing_item(1, 'x', 'cola', (0.6, -0.1), (50, 50, 0),
                                            (50, 50, 50))]), cfg)
    assert goal.failure.reason_code == 'ABORTED' and 'UNKNOWN_PRODUCT' in goal.failure.message
    goal = plan_goal(plan_msg([oreo_item(1, 'a'), oreo_item(2, 'a')]), cfg)
    assert goal.failure is not None and '중복' in goal.failure.message


def test_box_pose_mismatch_warns_and_uses_config(config_cfg):
    goal = plan_goal(plan_msg([oreo_item()], box_xy_m=(0.45, -0.30), box_z_m=0.0), config_cfg)
    assert any('상자 모서리' in w for w in goal.warnings)
    assert goal.box_frame.source.startswith('config')
    assert goal.picks[0].place.floor_z_mm == pytest.approx(35.5)


def test_plan_width_mismatch_is_warning_only(cfg):
    plan_width = cfg['items']['pepero']['size_mm'][1] + 10.0          # 계획 폭이 10 mm 다름
    goal = plan_goal(plan_msg([pepero_item(grip_width=plan_width)]), cfg)
    assert goal.failure is None
    assert any(f'쥐는 폭 {plan_width:.0f}' in w for w in goal.warnings)


# ---------------------------------------------------------------- 실행 (가짜 로봇)
class FakeRobot:
    def __init__(self, fail_on=None):
        self.calls, self.fail_on, self.pose = [], fail_on, [0.0] * 6

    def _move(self, kind, target, stage):
        self.calls.append((kind, stage))
        if self.fail_on and self.fail_on in stage:
            raise MotionError('ABORTED', stage, f'{kind} 실패 (시험)')
        if kind != 'movej':
            self.pose = list(target)

    def check_reachable(self, task):
        self.calls.append(('ik', task.item_id))

    def current_solution_space(self):
        return 2

    def ik_ok_for_solution(self, posx, sol):
        return True

    def current_posx(self):
        return list(self.pose)

    def move_joints_to(self, posj, stage):
        self._move('movej', posj, stage)

    def move_joint_to(self, posx, stage):
        self._move('movejx', posx, stage)

    def move_line_to(self, posx, vel, stage):
        self._move('movel', posx, stage)

    def lower_until_contact(self, posx, vel, stage):
        self._move('contact', posx, stage)
        return posx[2]

    def move_home(self):
        self.calls.append(('home', ''))


class FakeGripper:
    def __init__(self, measured=None):
        self.calls, self.measured = [], measured

    def open(self, width):
        self.calls.append(('open', width))

    def grip(self, width, force):
        self.calls.append(('grip', width, force))
        return self.measured


def run(cfg, items, robot=None, gripper=None, cancel_after=None, now=None):
    """goal 을 GoalRunner 로 실행. cancel_after=n 이면 n 개째 물건이 끝난 뒤 취소 요청."""
    goal = plan_goal(plan_msg(items), cfg)
    feedback = []

    def is_canceled():
        started = {iid for iid, _, _ in feedback}
        return cancel_after is not None and len(started) > cancel_after

    def on_feedback(iid, done, stage):
        feedback.append((iid, done, stage))

    extra = {'now': now} if now else {}
    runner = GoalRunner(cfg, robot, gripper, None, log=lambda m: None, **extra)
    return runner.run(goal, is_canceled, on_feedback), feedback


def stage_changes(feedback, iid):
    """그 물건의 feedback 단계 이름을 바뀔 때만 모은다."""
    out = []
    for fid, _, stage in feedback:
        if fid == iid and (not out or out[-1] != stage):
            out.append(stage)
    return out


def test_dry_run_succeeds_and_reports_stages(cfg):
    outcome, feedback = run(cfg, [oreo_item(), pepero_item()])
    result = outcome.result
    assert result['success'] and result['completed_instance_ids'] == ['oreo_1', 'pepero_1']
    assert stage_changes(feedback, 'oreo_1') == ['pre_grasp', 'grasp', 'lift', 'pre_place',
                                                 'place', 'retreat']
    assert [done for iid, done, _ in feedback if iid == 'pepero_1'][0] == 1


def test_robot_run_success(cfg):
    robot, gripper = FakeRobot(), FakeGripper()
    outcome, _ = run(cfg, [oreo_item(), pepero_item()], robot, gripper)
    assert outcome.result['success'] and not outcome.canceled
    oreo_force = cfg['items']['oreo']['grip_force_n']
    assert [c for c in gripper.calls if c[0] == 'grip'][0][2] == oreo_force   # robot.yaml 오레오 힘


def test_goal_grip_uses_item_squeeze(cfg):
    """계획 goal 로 실행해도 robot.yaml 물건별 덜 닫기 양을 쓴다 (빼빼로 88 − 4)."""
    goal = plan_goal(plan_msg([pepero_item()]), cfg)
    grip = [s for s in goal.picks[0].steps if s.kind == 'grip'][0]
    raw = cfg['items']['pepero']
    assert grip.width_mm == pytest.approx(raw['size_mm'][1] - raw['grip_squeeze_mm'])


def test_grip_check_failure_is_grasp_failed_not_holding(cfg):
    robot, gripper = FakeRobot(), FakeGripper(measured=0.0)            # 빈손으로 닫힘
    outcome, _ = run(cfg, [oreo_item(), pepero_item()], robot, gripper)
    r = outcome.result
    assert not r['success'] and r['completed_count'] == 0
    assert (r['failed_item_id'], r['failed_stage'], r['reason_code']) == ('oreo_1', 'grasp',
                                                                          'GRASP_FAILED')
    assert r['holding_item'] is False


def test_failure_while_holding_puts_item_back(cfg):
    robot, gripper = FakeRobot(fail_on='pre_place'), FakeGripper()
    outcome, _ = run(cfg, [oreo_item()], robot, gripper)
    r = outcome.result
    assert (r['failed_stage'], r['reason_code']) == ('pre_place', 'ABORTED')
    assert r['holding_item'] is False and '내려놓음' in r['message']
    assert gripper.calls[-1][0] == 'open'                               # 작업대에서 열었음
    assert ('movel', '↩ 내려놓는 높이') in robot.calls


def test_cancel_after_first_item(cfg):
    robot, gripper = FakeRobot(), FakeGripper()
    outcome, _ = run(cfg, [oreo_item(), pepero_item()], robot, gripper, cancel_after=1)
    r = outcome.result
    assert outcome.canceled and r['completed_instance_ids'] == ['oreo_1']
    assert (r['failed_item_id'], r['reason_code']) == ('pepero_1', 'ABORTED')


def test_timeout_reports_timeout(cfg):
    clock = {'t': 0.0}

    def now():
        clock['t'] += 50.0                                  # 단계마다 50 초씩 흐른다고 침
        return clock['t']

    outcome, _ = run(cfg, [oreo_item()], FakeRobot(), FakeGripper(), now=now)
    assert outcome.result['reason_code'] == 'TIMEOUT'


def test_prechecked_failure_comes_after_executed_items(cfg):
    outcome, _ = run(cfg, [oreo_item(), pepero_item(tipped=True)], FakeRobot(), FakeGripper())
    r = outcome.result
    assert r['completed_instance_ids'] == ['oreo_1'] and r['failed_item_id'] == 'pepero_1'


# ---------------------------------------------------------------- 결과 규칙
def test_reason_mapping():
    assert to_reason('UNSAFE_POSE') == 'IK_FAILED'
    assert to_reason('VISION_MISMATCH') == 'GRASP_FAILED'
    assert to_reason('PLACE_OFFSET') == 'GRASP_FAILED'        # 실제 위치를 못 재므로
    assert to_reason('IK_FAILED') == 'IK_FAILED'
    assert to_reason('???') == 'ABORTED'


def test_make_result_rejects_bad_order():
    with pytest.raises(ValueError):
        make_result(['a', 'b'], ['b'])
    with pytest.raises(ValueError):
        make_result(['a', 'b'], ['a'], PackFailure('a', 'grasp', 'GRASP_FAILED', ''))


def _planner_motion_tasks():
    root = os.path.join(os.path.dirname(__file__), '..', '..', 'packing_planner')
    if not os.path.isdir(root):
        return None
    sys.path.insert(0, os.path.abspath(root))
    try:
        from packing_planner import motion_tasks
    except Exception:
        return None
    return motion_tasks


def test_same_as_planner_make_result_and_interpretable():
    mt = _planner_motion_tasks()
    if mt is None:
        pytest.skip('packing_planner 소스가 없음')
    ids = ['a', 'b', 'c']
    ours = make_result(ids, ['a'], PackFailure('b', 'pre_place', 'IK_FAILED', 'm', True),
                       message='m')
    theirs = mt.make_result(ids, ['a'], 'b', 'pre_place', 'IK_FAILED', True, message='m')
    assert ours == theirs
    assert make_result(ids, ids) == mt.make_result(ids, ids)
    outcome = mt.interpret_result(ours, ids)
    assert (outcome.action, outcome.failed_item_id, outcome.warnings) == ('REPLAN', 'b',
                                                                          outcome.warnings)
    assert all('다름' not in w for w in outcome.warnings)


# ---------------------------------------------------------------- 계획 11-27 ~ 11-28 변경 대응
def test_db_product_ids_are_accepted(cfg):
    item = packing_item(1, 'a', 'P002', (0.6843, -0.101), (250.0, 122.5, 0.0), (50.0, 220.0, 50.0))
    goal = plan_goal(plan_msg([item]), cfg)
    assert goal.failure is None and goal.picks[0].item.kind == 'oreo'


def test_place_method_is_not_executed_yet(cfg):
    pushed = oreo_item(2, 'oreo_2', place_method='tool_push')
    goal = plan_goal(plan_msg([pepero_item(1, 'pepero_1'), pushed]), cfg)
    assert [p.name for p in goal.picks] == ['pepero_1']
    assert goal.failure.instance_id == 'oreo_2' and goal.failure.reason_code == 'ABORTED'
    assert 'UNSUPPORTED' in goal.failure.message and 'tool_push' in goal.failure.message


def test_open_max_to_pick_and_release_width_to_place(cfg):
    goal = plan_goal(plan_msg([oreo_item(open_width=110.0, release_width=70.0)]), cfg)
    task = goal.picks[0].task
    assert (task.open_width_mm, task.release_width_mm) == (110.0, 70.0)
    opens = [s.width_mm for s in goal.picks[0].steps if s.kind == 'open']
    assert opens == [110.0, 70.0]                       # 집으러 갈 때 110, 상자에서 놓을 때 70


def test_open_max_narrowed_when_finger_hits_neighbor_on_table(cfg):
    # 실제 배치: 빼빼로 (653, −185) 옆 16 mm 에 오레오 (684, −101, 높이 50).
    # 빼빼로를 110 으로 벌리면 손가락이 물건 옆 12.5 + 두께 10 = 22.5 mm 까지 → 오레오 옆면에 닿음
    goal = plan_goal(plan_msg([pepero_item(1, 'pepero_1', open_width=110.0),
                               oreo_item(2, 'oreo_1', open_width=110.0)]), cfg)
    pepero_width = cfg['items']['pepero']['size_mm'][1]
    assert goal.picks[0].task.open_width_mm == pytest.approx(pepero_width + 20.0)   # 쥐는 폭 + 20
    assert any('oreo_1 에 닿음' in w for w in goal.warnings)


def test_open_max_kept_when_neighbor_is_lower_than_finger_tips(cfg):
    # 오레오를 쥘 때 손가락 끝은 작업대 위 20 mm (50 − 파지 깊이 30) → 높이 20 이하인 옆 물건 위로 지나감
    cfg['items']['pepero']['size_mm'][2] = 20.0
    goal = plan_goal(plan_msg([oreo_item(open_width=110.0), pepero_item(open_width=110.0)]), cfg)
    assert goal.picks[0].task.open_width_mm == 110.0


def test_open_max_narrowed_when_neighbor_taller_than_finger_tips(cfg):
    # 빼빼로 높이 25 (11-28) > 오레오 손끝 20 → 16 mm 옆 빼빼로 옆면에 닿음 → 쥐는 폭 + 20 으로 줄임
    goal = plan_goal(plan_msg([oreo_item(open_width=110.0), pepero_item(open_width=110.0)]), cfg)
    oreo_width = cfg['items']['oreo']['size_mm'][1]
    assert goal.picks[0].task.open_width_mm == pytest.approx(oreo_width + 20.0)


def test_grip_point_offsets_pick_and_place(cfg):
    item = oreo_item(grip_point_pick_m=(0.7043, -0.101), grip_point_place_mm=(250.0, 142.5))
    goal = plan_goal(plan_msg([item]), cfg)
    pick = goal.picks[0]
    assert pick.item.grip_offset_mm == pytest.approx((20.0, 0.0))     # 긴 변 방향 20 mm
    assert pick.task.poses['grasp'][:2] == pytest.approx([704.3, -101.0])
    assert pick.task.poses['place'][:2] == pytest.approx([333.65 + 250.0, 74.22 + 142.5])


def test_unknown_box_is_not_executed(config_cfg):
    # robot.yaml 에 없는 크기 (11-29 통합으로 1호 B001 이 들어와 1호는 이제 아는 상자)
    goal = plan_goal(plan_msg([oreo_item(), pepero_item()], inner=(150.0, 150.0, 150.0)),
                     config_cfg)
    assert goal.picks == [] and goal.failure.instance_id == 'oreo_1'
    assert '상자 불일치' in goal.failure.message


def test_box_2_uses_its_measured_corner(config_cfg):
    # 계획이 2호(B002, 260 × 170 × 150)를 고름 → robot.yaml other_boxes.B002 실측 위치에 놓음
    item = packing_item(1, 'mychew_1', 'P003', (0.6359, -0.2721), (80.0, 60.0, 0.0),
                        (125.0, 30.0, 10.0), grip_axis_in_box='y', grip_width=30.0)
    msg = plan_msg([item], inner=(260.0, 170.0, 150.0))
    msg.box_id = 'B002'
    goal = plan_goal(msg, config_cfg)
    assert goal.failure is None and '2호' in goal.box_frame.source
    place = goal.picks[0].task.poses['place']
    assert place[0] == pytest.approx(412.83 + 80.0, abs=0.5)       # yaw 0.18° 라 거의 그대로
    assert place[1] == pytest.approx(144.68 + 60.0, abs=0.5)
    assert goal.picks[0].place.floor_z_mm == pytest.approx(36.0)


# -------------------------------------------- 상자 = 계획 값 (box_frame: plan, 11-29 기본)
def test_plan_box_uses_goal_pose_and_warns_against_measured(cfg):
    """계획 box_pose 로 놓고, robot.yaml 실측 2-1호와 모서리 · yaw 가 다르면 경고만."""
    msg = plan_msg([oreo_item()], box_xy_m=(0.3507, 0.0771))      # 실측보다 x +17 mm
    msg.box_pose.orientation = quat_z(-0.89)                        # 11-29 계획 DB corners 값
    goal = plan_goal(msg, cfg)
    assert goal.failure is None and goal.box_frame.source == 'plan'
    assert goal.box_frame.corner_mm == pytest.approx((350.7, 77.1))
    assert any('상자 모서리' in w for w in goal.warnings)
    assert any('상자 yaw' in w for w in goal.warnings)


def test_plan_box_runs_box_missing_from_robot_yaml(cfg):
    """사용자가 고른 상자가 robot.yaml 에 없어도 계획 값으로 실행 (config 모드면 상자 불일치)."""
    msg = plan_msg([oreo_item()], inner=(300.0, 245.0, 120.0))
    msg.box_id = 'B009'
    goal = plan_goal(msg, cfg)
    assert goal.failure is None and goal.box_frame.source == 'plan'
    assert any('실측 없음' in w for w in goal.warnings)
    margin = cfg['pack']['plan_wall_top_margin_mm']
    assert goal.box_frame.wall_top_z_mm == pytest.approx(35.5 + 120.0 + margin)


def test_plan_box_wall_top_keeps_higher_measured_value(cfg):
    """계획 벽 윗면(바닥 + 내부 높이 + 여유) 보다 실측이 높으면 실측 (바닥 두께를 계획이 모름)."""
    cfg['box']['wall_top_z_mm'] = 160.0
    goal = plan_goal(plan_msg([oreo_item()]), cfg)
    assert goal.box_frame.wall_top_z_mm == pytest.approx(160.0)


def test_plan_box_with_empty_size_is_not_executed(cfg):
    goal = plan_goal(plan_msg([oreo_item()], inner=(0.0, 0.0, 0.0)), cfg)
    assert goal.picks == [] and '비어 있음' in goal.failure.message
