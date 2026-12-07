"""grasp_geometry.py 시험: 계획 파트 문서 예시와 같은 값이 나오는지, 과자별 자세가 맞는지."""
import pytest

from packing_looping.hw.config import load_config
from packing_looping.hw.grasp_geometry import (GraspConfig, GraspError, build_pick_place_task,
                                          grasp_depth_mm, put_back_target, table_obstacle_top_mm,
                                          wrist_deg_for_item)
from packing_looping.hw.task import ItemSpec, PlaceTarget, items_from_config
from packing_looping.hw.transforms import wrist_deg_of


@pytest.fixture
def cfg():
    # 기본 기하 계산 시험 → RG2 손끝 길이 보정은 끄고 본다 (보정은 test_fingertip.py)
    c = load_config()
    c['gripper']['finger_length_closed_mm'] = 0.0
    for raw in c['items'].values():        # 물건별 잡는 높이 올림도 끔 (계획 문서 예시와 같은 식)
        raw.pop('grasp_raise_mm', None)
    return c


@pytest.fixture
def grasp_cfg(cfg):
    return GraspConfig.from_config(cfg)


def planner_example_cfg(grasp_cfg: GraspConfig) -> GraspConfig:
    """계획 파트 문서 4-6장 예시의 가정: 작업면 높이 0, 이동 여유 80 (계획 코드 값)."""
    values = dict(grasp_cfg.__dict__)
    values['table_z_mm'] = 0.0
    values['approach_clearance_mm'] = 80.0
    return GraspConfig(**values)


def test_same_numbers_as_planner_document_example(grasp_cfg):
    """`계획-제어_역할분담_TCP제어담당안` 4-6장 빼빼로 예시.

    빼빼로 160×90×20, 작업대 (320, −450) mm, 2호 상자 box_pose (450, −300, 0) · 높이 150,
    상자 안 최소 모서리 (6, 16, 0) → 놓을 중심 (6 + 80, 16 + 45) = (86, 61).
    기대값: 파지 깊이 12, 집기 z 8, 이동 z 238, 놓기 (536, −239, 10).
    """
    cfg = planner_example_cfg(grasp_cfg)
    pepero = ItemSpec('pepero', 'pepero_almond', (160.0, 90.0, 20.0), (320.0, -450.0), 0.0)
    place = PlaceTarget(center_mm=(450.0 + 86.0, -300.0 + 61.0), floor_z_mm=0.0, yaw_deg=0.0)
    box_wall_top = 150.0

    task = build_pick_place_task(pepero, place, box_wall_top, box_wall_top, cfg)

    assert grasp_depth_mm(20.0, cfg) == pytest.approx(12.0)
    assert task.poses['grasp'][2] == pytest.approx(8.0)
    assert task.poses['pre_grasp'][2] == pytest.approx(238.0)
    assert task.poses['place'][:3] == pytest.approx([536.0, -239.0, 10.0])
    assert task.open_width_mm == pytest.approx(110.0)
    assert task.grip_width_mm == pytest.approx(90.0)


def test_oreo_pick_from_photo_layout(cfg, grasp_cfg):
    items = items_from_config(cfg)
    oreo = items['oreo']
    obstacle_top = table_obstacle_top_mm(list(items.values()), grasp_cfg)

    task = build_pick_place_task(oreo, put_back_target(oreo, grasp_cfg), obstacle_top,
                                 obstacle_top, grasp_cfg)

    table_z = grasp_cfg.table_z_mm
    # 잡는 높이 = 작업면 + 높이 50 − 깊이 20
    depth = min(grasp_cfg.grasp_depth_max_mm, grasp_cfg.grasp_depth_ratio * 50.0)   # 11-28: 30
    assert task.poses['grasp'][:3] == pytest.approx([*oreo.center_mm, table_z + 50.0 - depth])
    assert task.open_width_mm == pytest.approx(oreo.width_mm + 30.0)   # 집으러 갈 때 폭 + 30
    assert task.place_open_mm == pytest.approx(oreo.width_mm + 20.0)   # 놓을 때 폭 + 20
    assert task.grip_width_mm == pytest.approx(oreo.width_mm)
    # 이동 높이 = 가장 높은 물건 윗면 + (50 − 20) + 이동 여유
    clearance = grasp_cfg.approach_clearance_mm
    assert task.poses['pre_grasp'][2] == pytest.approx(obstacle_top + 50.0 - depth + clearance)


def test_thin_mychew_uses_shallow_grasp(cfg, grasp_cfg):
    """마이쮸(높이 10)는 깊이 6 mm → 손끝 z 38.5, 작업면보다 4 mm 위."""
    mychew = items_from_config(cfg)['mychew']
    task = build_pick_place_task(mychew, put_back_target(mychew, grasp_cfg), 100.0, 100.0,
                                 grasp_cfg)
    assert task.poses['grasp'][2] == pytest.approx(34.5 + 10.0 - 6.0)


def test_monshell_lying_flat_cannot_be_gripped(cfg, grasp_cfg):
    """몽쉘 짧은 변 110 + 여유 20 > 최대 110 (계획 코드 GRIP_WIDTH_EXCEEDED 와 같은 판단)."""
    monshell = items_from_config(cfg)['monshell']
    with pytest.raises(GraspError) as err:
        build_pick_place_task(monshell, put_back_target(monshell, grasp_cfg), 100.0, 100.0,
                              grasp_cfg)
    assert err.value.code == 'GRIP_WIDTH_EXCEEDED'


@pytest.mark.parametrize('finger_dir, item_yaw, expected_wrist', [
    (0.0, 0.0, 90.0),    # 손목 0°에서 X 로 닫힘 → 긴 변이 X 인 물건(짧은 변 = Y)은 손목 90°
    (90.0, 0.0, 0.0),    # 손목 0°에서 Y 로 닫힘 → 그대로
    (0.0, 30.0, -60.0),  # 물건이 30° 돌아감 → 닫힘 120° → 손목 120° → (−90, 90] 로 접어 −60°
])
def test_wrist_follows_short_side(grasp_cfg, finger_dir, item_yaw, expected_wrist):
    values = dict(grasp_cfg.__dict__)
    values['finger_close_dir_at_wrist0_deg'] = finger_dir
    cfg = GraspConfig(**values)
    assert wrist_deg_for_item(item_yaw, cfg) == pytest.approx(expected_wrist)


def test_all_six_poses_keep_tool_down_and_wrist(cfg, grasp_cfg):
    pepero = items_from_config(cfg)['pepero']
    task = build_pick_place_task(pepero, put_back_target(pepero, grasp_cfg), 100.0, 100.0,
                                 grasp_cfg)
    wrists = {round(wrist_deg_of(posx), 6) for _, posx in task.ordered_poses()}
    assert len(wrists) == 1
    assert all(posx[4] == 180.0 for _, posx in task.ordered_poses())
