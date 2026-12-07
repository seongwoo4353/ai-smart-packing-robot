"""dsr_safe.py 시험: 위험한 자세를 움직이기 전에 거절하는지, DSR 반환값 해석이 맞는지."""
import pytest

from packing_looping.hw.config import load_config
from packing_looping.hw.dsr_safe import (SafetyError, SafetyLimits, check_task, check_task_ik,
                                    force_condition_met, ik_round_trip_ok, pose_problems,
                                    posx_from_current)
from packing_looping.hw.grasp_geometry import (GraspConfig, build_pick_place_task,
                                          local_obstacle_top_mm, put_back_target)
from packing_looping.hw.task import POSE_STAGES, PickPlaceTask, items_from_config
from packing_looping.hw.transforms import tool_down_posx


@pytest.fixture
def cfg():
    return load_config()


@pytest.fixture
def limits(cfg):
    return SafetyLimits.from_config(cfg)


def codes(problems):
    return [code for code, _ in problems]


def test_safe_pose_passes(limits):
    assert pose_problems(tool_down_posx(500.0, -100.0, 150.0, 0.0), limits) == []


def test_planner_demo_grasp_z_30_is_rejected(limits):
    """계획 데모의 grasp [200, −450, 30] — 작업면(34.5)보다 낮고, y 도 작업대 밖."""
    problems = pose_problems([200.0, -450.0, 30.0, 0.0, 180.0, 180.0], limits)
    assert 'UNSAFE_POSE' in codes(problems)
    assert 'OUT_OF_REACH' in codes(problems)


def test_far_corner_of_box_is_out_of_reach(limits):
    """상자 먼 구석 쪽 (700, 322): 수평 거리 약 770 > 730."""
    far_corner = tool_down_posx(700.0, 322.0, 200.0, 0.0)
    assert 'OUT_OF_REACH' in codes(pose_problems(far_corner, limits))


def test_tool_not_pointing_down_is_rejected(limits):
    assert 'UNSAFE_POSE' in codes(pose_problems([500.0, -100.0, 150.0, 0.0, 90.0, 0.0], limits))


def test_all_graspable_snacks_in_photo_layout_pass(cfg, limits):
    grasp_cfg = GraspConfig.from_config(cfg)
    items = items_from_config(cfg)
    gap = float(cfg['approach']['neighbor_gap_mm'])
    for name in ('oreo', 'pepero', 'mychew'):
        item = items[name]
        place = put_back_target(item, grasp_cfg)
        top = local_obstacle_top_mm(item, list(items.values()), grasp_cfg, gap)
        task = build_pick_place_task(item, place, top, top, grasp_cfg)
        check_task(task, limits)  # SafetyError 가 나지 않아야 함


def test_far_high_pose_is_out_of_reach_by_arm_height(limits):
    """11-27 에뮬레이터: 오레오 (684, −101) 에서 Z 194.5 는 해 공간 8개 모두 불가, Z 64.5 는 가능."""
    assert 'OUT_OF_REACH' in codes(pose_problems(tool_down_posx(684.3, -101.0, 194.5, 90.0),
                                                 limits))
    assert pose_problems(tool_down_posx(684.3, -101.0, 64.5, 90.0), limits) == []


def test_check_task_reports_stage(limits):
    good = tool_down_posx(500.0, -100.0, 150.0, 0.0)
    bad = tool_down_posx(500.0, -100.0, 10.0, 0.0)
    poses = {stage: good for stage in POSE_STAGES}
    poses['place'] = bad
    task = PickPlaceTask('test', 'x', poses, open_width_mm=70.0, grip_width_mm=50.0)
    with pytest.raises(SafetyError) as err:
        check_task(task, limits)
    assert (err.value.code, err.value.stage) == ('UNSAFE_POSE', 'place')


# ---------------------------------------------------------------- 역기구학 (가짜 두산 함수)
def test_ik_round_trip_with_fake_dsr():
    target = tool_down_posx(500.0, -100.0, 150.0, 20.0)
    fake_posj = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]

    assert ik_round_trip_ok(target, lambda p: fake_posj, lambda j: list(target))
    assert not ik_round_trip_ok(target, lambda p: -1, lambda j: list(target))
    shifted = list(target)
    shifted[0] += 5.0
    assert not ik_round_trip_ok(target, lambda p: fake_posj, lambda j: shifted)


def test_check_task_ik_raises_ik_failed():
    posx = tool_down_posx(500.0, -100.0, 150.0, 0.0)
    task = PickPlaceTask('test', 'x', {stage: posx for stage in POSE_STAGES})
    with pytest.raises(SafetyError) as err:
        check_task_ik(task, lambda p: -1, lambda j: posx)
    assert err.value.code == 'IK_FAILED'


# ---------------------------------------------------------------- DSR_ROBOT2 반환값 함정
def test_force_condition_zero_means_met():
    assert force_condition_met(0)
    assert not force_condition_met(-1)


def test_current_posx_failure_returns_zero():
    posx = [1.0, 2.0, 3.0, 0.0, 180.0, 0.0]
    assert posx_from_current((posx, 2)) == posx
    with pytest.raises(RuntimeError):
        posx_from_current(0)
