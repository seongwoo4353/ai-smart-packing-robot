"""RG2 손끝 길이 보정 시험: 벌림 폭에 따라 손끝이 올라가는 만큼 집기 · 놓기 높이를 보정."""
import pytest

from packing_looping.hw.config import load_config
from packing_looping.hw.dsr_safe import SafetyLimits, check_task
from packing_looping.hw.grasp_geometry import (GraspConfig, build_pick_place_task, fingertip_length_mm,
                                          put_back_target, tip_offset_mm)
from packing_looping.hw.task import items_from_config


@pytest.fixture
def cfg():
    c = load_config()
    c['gripper']['finger_length_closed_mm'] = 215.0   # 매뉴얼 도면 수치 확인용 (실제 설정값과 별개)
    c['gripper']['pick_compensation'] = 'grip'
    c['items']['pepero']['size_mm'][2] = 20.0
    c['items']['pepero'].pop('grasp_raise_mm', None)   # 식만 본다 (물건별 올림은 마지막 시험)
    return c


def test_fingertip_length_matches_manual_drawing(cfg):
    g = GraspConfig.from_config(cfg)
    assert fingertip_length_mm(0.0, g) == pytest.approx(215.0)
    assert fingertip_length_mm(110.0, g) == pytest.approx(215.0 - 39.2, abs=0.2)   # 매뉴얼 39.2
    assert fingertip_length_mm(80.0, g) == pytest.approx(200.1, abs=0.2)
    assert fingertip_length_mm(85.0, g) == pytest.approx(197.6, abs=0.2)


def test_pepero_goes_lower_and_oreo_higher(cfg):
    """11-28: 빼빼로를 공중에서 쥠 · 오레오는 위쪽을 쥠 → 쥐는 폭 기준으로 TCP 를 옮김."""
    g = GraspConfig.from_config(cfg)
    assert tip_offset_mm(85.0, g) == pytest.approx(-8.4, abs=0.2)
    assert tip_offset_mm(50.0, g) == pytest.approx(4.1, abs=0.2)


def test_real_fingertip_ends_where_planned_and_safety_uses_it(cfg):
    g = GraspConfig.from_config(cfg)
    items = items_from_config(cfg)
    pepero = items['pepero']
    task = build_pick_place_task(pepero, put_back_target(pepero, g), 54.5, 54.5, g)
    planned_tip = cfg['table']['z_mm'] + 20.0 - min(30.0, 0.6 * 20.0)      # 작업대 위 8 mm
    real_tip = task.poses['grasp'][2] + g.tcp_length_mm - fingertip_length_mm(pepero.width_mm, g)
    assert real_tip == pytest.approx(planned_tip, abs=0.1)
    assert task.poses['grasp'][2] < cfg['table']['z_mm'] + 3.0     # TCP 명령은 작업대 가까이지만
    check_task(task, SafetyLimits.from_config(cfg))                 # 실제 손끝은 8 mm 위 → 통과


def test_off_when_not_configured(cfg):
    cfg['gripper']['finger_length_closed_mm'] = 0.0
    assert tip_offset_mm(85.0, GraspConfig.from_config(cfg)) == 0.0


def test_closed_length_equal_to_tcp_always_goes_lower(cfg):
    """11-28 설정: 오므린 길이 = TCP 206 → 보정 = h(폭) − h(0), 넓게 쥘수록 더 내려감."""
    cfg['gripper']['finger_length_closed_mm'] = 206.0
    g = GraspConfig.from_config(cfg)
    assert tip_offset_mm(85.0, g) == pytest.approx(-17.4, abs=0.2)   # 빼빼로
    assert tip_offset_mm(50.0, g) == pytest.approx(-4.9, abs=0.2)    # 오레오
    assert tip_offset_mm(0.0, g) == pytest.approx(0.0)


def test_open_mode_puts_tip_at_grasp_height_before_closing(cfg):
    """11-28 사용자 결정: 집는 쪽은 벌린 폭 기준 → 벌린 상태에서 손끝이 이미 잡을 높이."""
    cfg['gripper']['finger_length_closed_mm'] = 206.0
    cfg['gripper']['pick_compensation'] = 'open'
    cfg['items']['pepero']['size_mm'][2] = 25.0
    g = GraspConfig.from_config(cfg)
    pepero = items_from_config(cfg)['pepero']
    task = build_pick_place_task(pepero, put_back_target(pepero, g), 54.5, 54.5, g)
    assert task.open_width_mm == 110.0
    tip_when_open = task.poses['grasp'][2] + g.tcp_length_mm - fingertip_length_mm(110.0, g)
    assert tip_when_open - cfg['table']['z_mm'] == pytest.approx(10.0, abs=0.1)   # 25 − 15
    # 놓는 쪽은 쥔 폭 기준 그대로 → 놓는 높이에서 쥔 물건 바닥이 2 mm 위
    held_tip = task.poses['place'][2] + g.tcp_length_mm - fingertip_length_mm(pepero.width_mm, g)
    assert held_tip == pytest.approx(cfg['table']['z_mm'] + 10.0 + 2.0, abs=0.1)
    check_task(task, SafetyLimits.from_config(cfg))


def test_item_grasp_raise_moves_only_grasp_height(cfg):
    """11-29: 빼빼로만 잡는 높이를 items.pepero.grasp_raise_mm 만큼 올림. 접근점 · 놓는 높이는 그대로."""
    pepero = items_from_config(cfg)['pepero']
    plain = GraspConfig.from_config(cfg)
    cfg['items']['pepero']['grasp_raise_mm'] = 0.5
    raised = GraspConfig.from_config(cfg)
    a = build_pick_place_task(pepero, put_back_target(pepero, raised), 54.5, 54.5, raised)
    b = build_pick_place_task(pepero, put_back_target(pepero, plain), 54.5, 54.5, plain)
    assert a.poses['grasp'][2] - b.poses['grasp'][2] == pytest.approx(0.5)
    for stage in ('pre_grasp', 'lift', 'place'):
        assert a.poses[stage][2] == pytest.approx(b.poses[stage][2]), stage
