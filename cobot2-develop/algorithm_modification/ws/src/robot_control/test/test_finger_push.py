"""2026-11-29 개선 4: 계획 tool_push → 내려놓을 자리에 놓고 손가락을 오므려 밀어 넣기 (finger_push.py).

robot.yaml 은 그대로, cfg['finger_push'] 는 pack_server 파라미터처럼 메모리에서만 넣는다.
"""
import copy
import os
import sys
from types import SimpleNamespace as NS

import pytest

from robot_control.config import load_config
from robot_control.finger_push import (FingerPushError, base_direction, need_behind_mm,
                                       wall_gap_behind_mm)
from robot_control.motion_steps import GRIPPER_OPEN, MOVE_HUB, PUSH_BY_CONTACT
from robot_control.pack_plan import plan_goal
from robot_control.push import PushConfig

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_pack import FakeGripper, FakeRobot, oreo_item, plan_msg, run  # noqa: E402

FINAL_X, RELEASE_X, DIST = 25.0, 60.0, 35.0    # 오레오(상자 x 폭 50)를 x = 0 벽에 붙임, 35 mm 떨어진 곳에 먼저 놓음


def tool_push_oreo(release_x=RELEASE_X, axis='x', sign=-1, dist=DIST):
    it = oreo_item(place_method='tool_push')
    it.place_center_mm = NS(x=FINAL_X, y=122.5, z=0.0)
    it.release_center_mm = NS(x=release_x, y=122.5, z=0.0)
    it.push_axis_in_box, it.push_dir, it.push_distance_mm = axis, sign, dist
    return it


def with_mode(cfg, mode, short_mm=2.0):
    cfg = copy.deepcopy(cfg)
    cfg['finger_push'] = {'mode': mode, 'short_mm': short_mm}
    return cfg


@pytest.fixture
def cfg():
    return load_config()


def test_off_keeps_unsupported(cfg):
    goal = plan_goal(plan_msg([tool_push_oreo()]), cfg)                 # 기본 = off (예전 그대로)
    assert goal.picks == [] and 'UNSUPPORTED' in goal.failure.message
    goal = plan_goal(plan_msg([tool_push_oreo()]), with_mode(cfg, 'off'))
    assert goal.picks == [] and 'UNSUPPORTED' in goal.failure.message


def test_line_places_at_release_then_pushes_with_closed_fingers(cfg):
    goal = plan_goal(plan_msg([tool_push_oreo()]), with_mode(cfg, 'line'))
    assert goal.failure is None, goal.failure
    pick = goal.picks[0]
    box_x = 333.65                                                       # robot.yaml B003 모서리 (test_pack 과 같음)
    assert pick.task.poses['place'][0] == pytest.approx(box_x + RELEASE_X)   # 먼저 내려놓을 자리
    labels = [s.label for s in pick.steps]
    i_open = labels.index('⑧ 그리퍼 열기')
    i_close = labels.index('⑩ 그리퍼 오므리기 (손가락으로 밀기)')
    assert i_open < i_close and pick.steps[i_close].kind == GRIPPER_OPEN and pick.steps[i_close].width_mm == 0
    push = next(s for s in pick.steps if s.label.startswith('⑪'))
    start = pick.steps[i_close + 2].posx
    pcfg = PushConfig.from_config(cfg)
    assert push.posx[0] - start[0] == pytest.approx(-(DIST + pcfg.finger_clearance_mm - 2.0))   # − x 로, 2 mm 덜
    assert push.posx[1:] == pytest.approx(start[1:])                      # 미는 축만 움직임
    # 시작점: 물건 뒤(+x 쪽) — 물건 면 + 손가락 두께 반 + 띄움
    half = pick.item.width_mm / 2                                         # robot.yaml 오레오 짧은 변 (계획 50 과 조금 다름)
    assert start[0] == pytest.approx(box_x + RELEASE_X + half + pcfg.pusher_half_mm + pcfg.finger_clearance_mm)
    up = pick.steps[i_close + 1]
    assert up.posx[2] == pytest.approx(pick.task.poses['retreat'][2])      # 상자 벽 위 높이에서 옮겨 감
    assert pick.steps[-1].kind == MOVE_HUB                                # 밀고 나서 놓는 거점
    assert any('손가락 밀기 (line)' in w for w in goal.warnings)


def test_force_mode_uses_contact_push(cfg):
    goal = plan_goal(plan_msg([tool_push_oreo()]), with_mode(cfg, 'force'))
    assert goal.failure is None
    kinds = [s.kind for s in goal.picks[0].steps]
    assert PUSH_BY_CONTACT in kinds


def test_no_room_behind_or_vision_on_is_unsupported(cfg):
    # +x 쪽으로 밀면 뒤(−x)가 벽: 내려놓을 자리 최소 모서리 x = 10 < 오므린 손가락 자리
    goal = plan_goal(plan_msg([tool_push_oreo(release_x=35.0, sign=+1, dist=10.0)]), with_mode(cfg, 'line'))
    assert goal.picks == [] and '오므린 손가락 자리' in goal.failure.message
    on = with_mode(cfg, 'line')
    on['vision']['enabled'] = True
    goal = plan_goal(plan_msg([tool_push_oreo()]), on)
    assert goal.picks == [] and 'vision' in goal.failure.message


def test_normal_items_unchanged_when_on(cfg):
    plain = plan_goal(plan_msg([oreo_item()]), cfg).picks[0].steps
    on = plan_goal(plan_msg([oreo_item()]), with_mode(cfg, 'line')).picks[0].steps
    assert [s.label for s in plain] == [s.label for s in on]


def test_dry_robot_run_executes_push_steps(cfg):
    robot, gripper = FakeRobot(), FakeGripper(measured=50.0)
    result, _ = run(with_mode(cfg, 'line'), [tool_push_oreo()], robot, gripper)
    assert result.result['success'], result.result
    assert ('open', 0.0) in gripper.calls                                 # 손가락 오므림
    assert any('⑪ 손가락으로 밀기' in stage for _, stage in robot.calls)


def test_helpers():
    assert base_direction(-0.57, 'x', -1, 5.0).axis == 'x' and base_direction(-0.57, 'x', -1, 5.0).sign == -1
    assert base_direction(0.0, 'y', 1, 5.0).axis == 'y'
    assert base_direction(90.0, 'x', 1, 5.0).axis == 'y'                 # 상자가 90° 돌아가 있으면 BASE y
    with pytest.raises(FingerPushError):
        base_direction(20.0, 'x', 1, 5.0)
    assert wall_gap_behind_mm((60, 0, 0), (50, 220, 50), (340, 245, 100), 'x', -1) == 255
    assert wall_gap_behind_mm((60, 0, 0), (50, 220, 50), (340, 245, 100), 'x', +1) == 35
    assert need_behind_mm(PushConfig.from_config(load_config())) == 25.0
