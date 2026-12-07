"""motion_steps.py 시험: 움직임 순서 · 높이 · 속도가 계획대로인지 (오레오, 사진 배치)."""
import copy

import pytest

from robot_control.config import load_config as _load_config

from robot_control.grasp_geometry import (GraspConfig, build_pick_place_task, put_back_target,
                                          table_obstacle_top_mm)
from robot_control.motion_steps import (GRIPPER_GRIP, GRIPPER_OPEN, MOVE_HUB, MOVE_JOINT,
                                        MOVE_LINE, PLACE_BY_CONTACT, MotionConfig,
                                        pick_place_steps)
from robot_control.task import items_from_config


def load_config():
    """기본 기하 계산 시험 → RG2 손끝 길이 보정은 끄고 본다 (보정은 test_fingertip.py)."""
    c = _load_config()
    c['gripper']['finger_length_closed_mm'] = 0.0
    return c


def oreo_steps(cfg):
    grasp_cfg = GraspConfig.from_config(cfg)
    items = items_from_config(cfg)
    oreo = items['oreo']
    obstacle = table_obstacle_top_mm(list(items.values()), grasp_cfg)
    task = build_pick_place_task(oreo, put_back_target(oreo, grasp_cfg), obstacle, obstacle,
                                 grasp_cfg)
    return pick_place_steps(task, MotionConfig.from_config(cfg))


def test_order_of_kinds_without_force():
    """거점(movej) → 접근점(movejx) → 수직(movel). 집는 · 놓는 거점이 같으면 거점 이동(ⓑ)은 없음."""
    steps = oreo_steps(load_config())
    assert [s.kind for s in steps] == [
        GRIPPER_OPEN, MOVE_HUB, MOVE_JOINT, MOVE_LINE, MOVE_LINE, GRIPPER_GRIP, MOVE_LINE,
        MOVE_LINE, MOVE_JOINT, MOVE_LINE, MOVE_LINE, GRIPPER_OPEN, MOVE_LINE, MOVE_LINE,
        MOVE_HUB,
    ]


def test_different_hubs_add_transfer():
    """놓는 거점이 다르면 들어 올린 뒤 집는 거점 → 놓는 거점 movej 가 들어감."""
    cfg = load_config()
    grasp_cfg = GraspConfig.from_config(cfg)
    oreo = items_from_config(cfg)['oreo']
    task = build_pick_place_task(oreo, put_back_target(oreo, grasp_cfg), 54.5, 54.5, grasp_cfg,
                                 pick_hub='table_hub', place_hub='box_hub')
    hubs = [s.label for s in pick_place_steps(task, MotionConfig.from_config(cfg))
            if s.kind == MOVE_HUB]
    assert hubs == ['ⓐ 집는 거점 (table_hub)', 'ⓑ 집는 거점으로 (table_hub)',
                    'ⓑ 놓는 거점으로 (box_hub)', 'ⓒ 놓는 거점 (box_hub)']


def test_heights_and_speeds_for_oreo():
    """잡는 높이 54.5 (작업대 34.5 + 50 − 파지 깊이 30), 감속점 +30 = 84.5, 들기 처음 +20 = 74.5."""
    steps = oreo_steps(load_config())
    slow_down, grasp, lift_slow = steps[3], steps[4], steps[6]
    assert slow_down.posx[2] == pytest.approx(84.5)
    assert slow_down.vel_mm_s == pytest.approx(50.0)
    assert grasp.posx[2] == pytest.approx(54.5)
    assert grasp.vel_mm_s == pytest.approx(20.0)
    assert lift_slow.posx[2] == pytest.approx(74.5)
    assert lift_slow.vel_mm_s == pytest.approx(20.0)


def test_grip_step_uses_item_force_and_squeeze():
    cfg = load_config()
    raw = cfg['items']['oreo']
    width, squeeze = float(raw['size_mm'][1]), float(cfg['gripper']['grip_squeeze_mm'])
    grip = oreo_steps(cfg)[5]
    assert grip.force_n == pytest.approx(raw['grip_force_n'])    # items.oreo.grip_force_n
    assert grip.width_mm == pytest.approx(width - squeeze)       # 목표 폭을 조금 좁게, 힘으로 멈춤
    assert grip.expect_mm == pytest.approx(width)


def test_item_squeeze_overrides_common_value():
    """11-29: 빼빼로만 4 mm 더 닫음 (items.pepero.grip_squeeze_mm), 오레오는 공통 2 mm."""
    cfg = load_config()
    motion = MotionConfig.from_config(cfg)
    pepero, oreo = cfg['items']['pepero'], cfg['items']['oreo']
    assert motion.squeeze_for(pepero['product_id']) == pytest.approx(pepero['grip_squeeze_mm'])
    assert motion.squeeze_for(oreo['product_id']) == pytest.approx(
        cfg['gripper']['grip_squeeze_mm'])
    assert motion.squeeze_for('unknown') == pytest.approx(cfg['gripper']['grip_squeeze_mm'])


def test_force_place_replaces_position_place():
    cfg = copy.deepcopy(load_config())
    cfg['place_force']['enabled'] = True
    steps = oreo_steps(cfg)
    contact = [s for s in steps if s.kind == PLACE_BY_CONTACT]
    assert len(contact) == 1
    # 놓는 높이(작업면 34.5 + 30 + 2 = 66.5) + 20 에서 힘 제어 시작
    assert contact[0].posx[2] == pytest.approx(76.5)
