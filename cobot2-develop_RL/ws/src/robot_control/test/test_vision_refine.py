"""vision_refine.py 시험: 합성 깊이 영상(작업대 + 직사각형 물건)으로 위치 보정 확인."""
import math

import numpy as np
import pytest

from robot_control.config import load_config
from robot_control.reach import ArmModel
from robot_control.task import ItemSpec
from robot_control.transforms import posx_to_matrix
from robot_control.vision_refine import (CameraIntrinsics, VisionConfig, VisionError,
                                         depth_to_base_points, depth_to_mm, look_posx, refine_item,
                                         refined_item)

INTR = CameraIntrinsics(fx=600.0, fy=600.0, ppx=320.0, ppy=240.0)
W, H = 640, 480


@pytest.fixture(scope='module')
def cfg():
    c = load_config()
    c['vision']['z_correction_mm'] = 0.0      # 합성 영상은 높이 오차가 없음 (실물 보정값은 끔)
    return c


@pytest.fixture(scope='module')
def vcfg(cfg):
    return VisionConfig.from_config(cfg)


def oreo(x, y, yaw=0.0, name='oreo'):
    return ItemSpec(name, 'OREO_original', (220.0, 50.0, 50.0), (x, y), yaw, 10.0, 'oreo')


def render_depth(tcp_posx, vcfg, boxes):
    """카메라에서 광선을 쏴 작업대 면 · 상자 윗면까지 깊이(mm, uint16)를 만든다. boxes = [ItemSpec]."""
    base_cam = posx_to_matrix(tcp_posx) @ vcfg.tcp_to_camera
    rot, origin = base_cam[:3, :3], base_cam[:3, 3]
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    ones = np.ones_like(u, float)
    rays = np.stack([(u - INTR.ppx) / INTR.fx, (v - INTR.ppy) / INTR.fy, ones], -1)
    dirs = rays @ rot.T                               # 카메라 z = 1 인 광선 → t 가 곧 깊이
    depth = (vcfg.table_z_mm - origin[2]) / dirs[..., 2]
    for box in boxes:
        top = vcfg.table_z_mm + box.height_mm
        t = (top - origin[2]) / dirs[..., 2]
        px, py = origin[0] + t * dirs[..., 0], origin[1] + t * dirs[..., 1]
        yaw = math.radians(box.yaw_deg)
        dx, dy = px - box.center_mm[0], py - box.center_mm[1]
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        across = -dx * math.sin(yaw) + dy * math.cos(yaw)
        inside = (np.abs(along) <= box.length_mm / 2) & (np.abs(across) <= box.width_mm / 2)
        depth = np.where(inside & (t < depth), t, depth)
    return np.round(depth).astype(np.uint16)


def look_for(item, cfg, vcfg):
    return look_posx(item, 0.0, 100.0, vcfg, ArmModel.from_config(cfg))


def measure(believed, truth_boxes, cfg, vcfg):
    look = look_for(believed, cfg, vcfg)
    depth = render_depth(look, vcfg, truth_boxes)
    points = depth_to_base_points(depth_to_mm(depth, vcfg.depth_unit_mm), INTR, look, vcfg)
    return refine_item(believed, points, vcfg)


def test_camera_is_above_tcp_by_hand_eye(vcfg):
    assert vcfg.camera_above_tcp_mm == pytest.approx(176.9, abs=0.1)


@pytest.mark.parametrize(('period', 'expected'), [(0.0, 0.0), (60.0, 2.0)])
def test_refine_accepts_equivalent_yaw_for_symmetric_products(cfg, vcfg, period, expected):
    first = oreo(550.0, -150.0)
    truth = oreo(550.0, -150.0, yaw=62.0)
    pose = look_for(first, cfg, vcfg)
    depth = render_depth(pose, vcfg, [truth])
    points = depth_to_base_points(depth_to_mm(depth, vcfg.depth_unit_mm), INTR, pose, vcfg)
    near = refine_item(first, points, vcfg, yaw_symmetry_deg=period)
    assert near.yaw_deg == pytest.approx(expected, abs=2.0)
    assert near.yaw_diff_deg == pytest.approx(expected, abs=2.0)


def test_look_pose_puts_camera_over_item(cfg, vcfg):
    item = oreo(550.0, -150.0)
    look = look_for(item, cfg, vcfg)
    cam = (posx_to_matrix(look) @ vcfg.tcp_to_camera)[:3, 3]
    assert cam[0] == pytest.approx(550.0, abs=1.0) and cam[1] == pytest.approx(-150.0, abs=1.0)
    assert cam[2] == pytest.approx(vcfg.table_z_mm + vcfg.camera_above_table_mm, abs=1.0)
    assert look[4] == 180.0          # 그리퍼 아래 방향


def test_look_pose_fails_when_arm_cannot_rise_enough(cfg, vcfg):
    # 카메라가 손끝 옆(약 32, 77 mm)에 있어 손끝은 (722, 0) 근처 → 팔 높이 한도 약 70 mm
    # → 카메라 ~ 오레오 윗면 약 160 mm < 최소 180 mm
    with pytest.raises(VisionError) as e:
        look_posx(oreo(690.0, -76.7), 0.0, 60.0, vcfg, ArmModel.from_config(cfg))
    assert e.value.code == 'VISION_FAILED'


def test_refine_finds_true_center_and_yaw(cfg, vcfg):
    believed = oreo(550.0, -150.0, 0.0)
    truth = oreo(562.0, -142.0, 8.0)
    result = measure(believed, [truth], cfg, vcfg)
    assert result.center_mm == pytest.approx(truth.center_mm, abs=3.0)
    assert result.yaw_deg == pytest.approx(8.0, abs=2.0)
    assert result.size_mm[0] == pytest.approx(220.0, abs=8.0)
    assert result.size_mm[1] == pytest.approx(50.0, abs=8.0)
    assert result.top_z_mm == pytest.approx(vcfg.table_z_mm + 50.0, abs=3.0)
    fixed = refined_item(believed, result)
    assert fixed.size_mm == believed.size_mm and fixed.center_mm == result.center_mm


def test_refine_picks_the_right_one_next_to_neighbor(cfg, vcfg):
    believed = oreo(550.0, -150.0)
    neighbor = ItemSpec('pepero', 'pepero_almond', (160.0, 85.0, 20.0), (520.0, -233.5), 0.0)
    result = measure(believed, [oreo(551.0, -149.0), neighbor], cfg, vcfg)   # 사이 16 mm
    assert result.center_mm == pytest.approx((551.0, -149.0), abs=3.0)


def test_refine_rejects_far_offset(cfg, vcfg):
    with pytest.raises(VisionError) as e:
        measure(oreo(550.0, -150.0), [oreo(550.0, -100.0)], cfg, vcfg)       # 50 mm 차이
    assert e.value.code == 'VISION_MISMATCH'


def test_refine_fails_without_object(cfg, vcfg):
    with pytest.raises(VisionError) as e:
        measure(oreo(550.0, -150.0), [], cfg, vcfg)
    assert e.value.code == 'VISION_FAILED'


def test_float_depth_in_meters_is_converted():
    depth = np.array([[0.3, 0.0], [np.nan, 0.25]], dtype=np.float32)
    assert depth_to_mm(depth, 1.0).ravel().tolist() == pytest.approx([300.0, 0.0, 0.0, 250.0])
