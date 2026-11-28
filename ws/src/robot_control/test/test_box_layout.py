"""box_layout.py · pick_test(target=box) 시험: 상자 안 자리 → BASE 좌표, 넣기 계획."""
import copy

import pytest

from robot_control.box_layout import (BoxPlacement, BoxSpec, place_target_in_box,
                                      placements_from_config)
from robot_control.config import load_config
from robot_control.grasp_geometry import GraspConfig, build_pick_place_task
from robot_control.pick_test import TARGET_BOX, plan_pick_tests, selected_names
from robot_control.task import items_from_config
from robot_control.transforms import wrist_deg_of


@pytest.fixture
def cfg():
    # 기본 기하 계산 시험 → RG2 손끝 길이 보정은 끄고 본다 (보정은 test_fingertip.py)
    c = load_config()
    c['gripper']['finger_length_closed_mm'] = 0.0
    return c


def target_of(cfg, name):
    items = items_from_config(cfg)
    layout = {p.name: p for p in placements_from_config(cfg)}
    return place_target_in_box(items[name], layout[name], BoxSpec.from_config(cfg))


def test_place_targets_from_box_corner(cfg):
    """BASE 중심 = 상자 내부 모서리 + min_corner + 놓인 크기 ÷ 2."""
    corner_x, corner_y = BoxSpec.from_config(cfg).inner_corner_mm
    oreo = target_of(cfg, 'oreo')          # 세로(90°): 상자 안 50 × 220, 바닥
    assert oreo.center_mm == pytest.approx((corner_x + 225 + 25, corner_y + 12.5 + 110))
    floor = BoxSpec.from_config(cfg).floor_z_mm
    assert oreo.floor_z_mm == pytest.approx(floor)
    assert oreo.yaw_deg == pytest.approx(90.0)

    pepero = target_of(cfg, 'pepero')      # 몽쉘(55) 위
    assert pepero.center_mm == pytest.approx((corner_x + 20 + 80, corner_y + 30 + 42.5))
    assert pepero.floor_z_mm == pytest.approx(floor + 55.0)


def test_placement_outside_box_is_rejected(cfg):
    items = items_from_config(cfg)
    too_far = BoxPlacement('oreo', (300.0, 0.0), 0.0, 0.0)   # 300 + 220 > 340
    with pytest.raises(ValueError):
        place_target_in_box(items['oreo'], too_far, BoxSpec.from_config(cfg))


def test_box_order_is_big_first(cfg):
    assert selected_names(cfg, 'all', TARGET_BOX) == ['oreo', 'pepero', 'mychew']


def test_box_plan_with_measured_box_position(cfg):
    """실측 상자 위치(꼭짓점 A (333.65, 74.22))에서 3종 모두 통과. 큰 것 먼저 순서 유지."""
    planned, rejected = plan_pick_tests(cfg, ['oreo', 'pepero', 'mychew'], TARGET_BOX)
    assert rejected == []
    assert [p.name for p in planned] == ['oreo', 'pepero', 'mychew']
    box = BoxSpec.from_config(cfg)
    clearance = float(cfg['approach']['clearance_mm'])
    oreo, pepero = planned[0].task, planned[1].task
    # 놓는 쪽 접근점 = 벽 윗면 + (쥔 물건 높이 − 파지 깊이) + 여유
    above_floor = 50.0 - min(cfg['gripper']['grasp_depth_max_mm'], 0.6 * 50.0)   # 높이 − 파지 깊이
    assert oreo.poses['pre_place'][2] == pytest.approx(box.wall_top_z_mm + above_floor + clearance)
    ph = cfg['items']['pepero']['size_mm'][2]
    pepero_above = ph - min(cfg['gripper']['grasp_depth_max_mm'], 0.6 * ph)     # 높이 − 파지 깊이
    expected = box.wall_top_z_mm + pepero_above + clearance
    assert pepero.poses['pre_place'][2] == pytest.approx(expected)
    # 놓기 높이 = 놓일 바닥 + (h − gd) + 2. 빼빼로는 몽쉘(55) 위
    assert oreo.poses['place'][2] == pytest.approx(box.floor_z_mm + above_floor + 2.0)
    assert pepero.poses['place'][2] == pytest.approx(box.floor_z_mm + 55.0 + pepero_above + 2.0)
    assert pepero.place_hub == 'box_hub'


def test_far_spot_in_box_is_rejected_by_arm_height(cfg):
    """상자를 먼 곳(내부 모서리 X 429)에 두면 상자 안 오레오 자리(r 약 686)는 팔 높이 한도로 거절."""
    far = copy.deepcopy(cfg)
    far['box']['inner_corner_mm'] = [429.1, -23.8]
    _, rejected = plan_pick_tests(far, ['oreo'], TARGET_BOX)
    assert len(rejected) == 1 and 'OUT_OF_REACH' in rejected[0] and 'pre_place' in rejected[0]


def test_oreo_wrist_turns_for_vertical_place(cfg):
    """집을 때 긴 변 X → 손목 90°, 상자에 세로(90°)로 놓을 때 → 손목 0°."""
    grasp_cfg = GraspConfig.from_config(cfg)
    oreo = items_from_config(cfg)['oreo']
    task = build_pick_place_task(oreo, target_of(cfg, 'oreo'), 54.5, 134.5, grasp_cfg)
    assert wrist_deg_of(task.poses['grasp']) == pytest.approx(90.0)
    assert wrist_deg_of(task.poses['place']) == pytest.approx(0.0)


def test_items_without_box_place_are_rejected(cfg):
    _, rejected = plan_pick_tests(cfg, ['monshell'], TARGET_BOX)
    assert len(rejected) == 1
