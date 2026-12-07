"""camera_scan.py 시험: 합성 깊이 영상 + 물체 마스크(YOLO 대신)로 작업대 물건 위치 재기."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from packing_looping.hw.camera_scan import (Detection, detections_from_yolo, frame_ready,
                                       frame_signature, scan_items)
from packing_looping.hw.config import load_config
from packing_looping.hw.task import ItemSpec
from packing_looping.hw.transforms import posx_to_matrix
from packing_looping.hw.vision_refine import CameraIntrinsics, VisionConfig
import test_hw_vision_refine as test_vision_refine
from test_hw_vision_refine import render_depth

# 실제 D435i 컬러 내부값 (11-27 17:08 측정, 1280 × 720). 시야가 실물과 같아야 '다 보이는지' 시험이 의미 있음
INTR = CameraIntrinsics(fx=909.5, fy=908.8, ppx=654.0, ppy=367.8)
W, H = 1280, 720


@pytest.fixture(autouse=True)
def real_camera(monkeypatch):
    monkeypatch.setattr(test_vision_refine, 'INTR', INTR)
    monkeypatch.setattr(test_vision_refine, 'W', W)
    monkeypatch.setattr(test_vision_refine, 'H', H)


@pytest.fixture(scope='module')
def cfg():
    c = load_config()
    c['vision']['z_correction_mm'] = 0.0      # 합성 영상은 높이 오차가 없음 (실물 보정값은 끔)
    return c


def box(kind, x, y, yaw, cfg):
    raw = cfg['items'][kind]
    return ItemSpec(kind, raw['product_id'], tuple(raw['size_mm']), (x, y), yaw, 0.0, kind)


def observe_pose(cfg):
    """robot.yaml camera_scan.observe_posx (카메라가 과자 3개 가운데 위 약 430 mm)."""
    return [float(v) for v in cfg['camera_scan']['observe_posx']]


def pixel_points(depth, tcp, vcfg):
    """픽셀마다 BASE 좌표 (H × W × 3)."""
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    d = depth.astype(float)
    cam = np.stack([(u - INTR.ppx) * d / INTR.fx, (v - INTR.ppy) * d / INTR.fy, d], -1)
    base_cam = posx_to_matrix(tcp) @ vcfg.tcp_to_camera
    return cam @ base_cam[:3, :3].T + base_cam[:3, 3]


def true_mask(item, pts, vcfg):
    """그 물건 윗면 · 옆면에 해당하는 픽셀 (YOLO 마스크 대신)."""
    yaw = math.radians(item.yaw_deg)
    dx, dy = pts[..., 0] - item.center_mm[0], pts[..., 1] - item.center_mm[1]
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    across = -dx * math.sin(yaw) + dy * math.cos(yaw)
    inside = (np.abs(along) <= item.length_mm / 2 + 1) & (np.abs(across) <= item.width_mm / 2 + 1)
    return inside & (pts[..., 2] > vcfg.table_z_mm + 3)


def scene(cfg, items, labels=None):
    vcfg = VisionConfig.from_config(cfg)
    tcp = observe_pose(cfg)
    depth = render_depth(tcp, vcfg, items)
    pts = pixel_points(depth, tcp, vcfg)
    dets = []
    for k, it in enumerate(items):
        mask = true_mask(it, pts, vcfg)
        rows, cols = np.nonzero(mask)
        name = (labels or {}).get(k, it.product_id if it.product_id != 'pepero_almond'
                                  else 'peppero_almond')
        dets.append(Detection(name, 0.9, mask, (cols.min(), rows.min(), cols.max(), rows.max())))
    return dets, depth.astype(float), tcp


def real_layout(cfg):
    """사용자 배치 (robot.yaml items) 에서 조금씩 옮기고 돌린 것."""
    return [box('oreo', 690.0, -98.0, 5.0, cfg), box('pepero', 650.0, -186.0, -4.0, cfg),
            box('mychew', 632.0, -270.0, 8.0, cfg)]


def test_scan_finds_center_and_yaw_of_three_items(cfg):
    truth = real_layout(cfg)
    dets, depth, tcp = scene(cfg, truth)
    assert frame_ready(dets, (H, W), 10)                  # 세 개 모두 화면 안
    result = scan_items(dets, depth, INTR, tcp, cfg)
    assert result.rejected == []
    found = {it.kind: it for it in result.items}
    assert set(found) == {'oreo', 'pepero', 'mychew'}
    for t in truth:
        got = found[t.kind]
        assert got.center_mm == pytest.approx(t.center_mm, abs=3.0), t.kind
        assert got.yaw_deg == pytest.approx(t.yaw_deg, abs=2.0), t.kind
        assert got.size_mm == t.size_mm                      # 크기 · 높이는 robot.yaml
        assert got.name == f'{t.kind}_1'


def test_wrong_label_with_different_size_is_rejected(cfg):
    # 마이쮸 자리 마스크를 YOLO 가 오레오라고 했다고 침 → 윤곽 125 × 30 vs 오레오 220 × 50
    truth = [box('mychew', 632.0, -270.0, 0.0, cfg)]
    dets, depth, tcp = scene(cfg, truth, labels={0: 'OREO_original'})
    result = scan_items(dets, depth, INTR, tcp, cfg)
    assert result.items == [] and '크기' in result.rejected[0]


def test_unknown_class_is_rejected(cfg):
    dets, depth, tcp = scene(cfg, [box('oreo', 690.0, -98.0, 0.0, cfg)], labels={0: 'cola'})
    result = scan_items(dets, depth, INTR, tcp, cfg)
    assert result.items == [] and 'UNKNOWN_PRODUCT' in result.rejected[0]


def test_detections_from_yolo_fills_polygon_and_filters_confidence():
    def b(cls, conf, xyxy):
        return NS(cls=[cls], conf=[conf], xyxy=[xyxy])
    polys = [np.array([[10, 10], [60, 10], [60, 40], [10, 40]], float),
             np.array([[100, 100], [120, 100], [120, 120]], float)]
    result = NS(names={0: 'OREO_original', 1: 'jelly_red'},
                boxes=[b(0, 0.9, (10, 10, 60, 40)), b(1, 0.3, (100, 100, 120, 120))],
                masks=NS(xy=polys))
    dets = detections_from_yolo(result, (480, 640, 3), conf_min=0.6)
    assert [d.class_name for d in dets] == ['OREO_original']
    assert dets[0].mask.shape == (480, 640) and dets[0].mask[25, 30] and not dets[0].mask[5, 5]


def test_frame_ready_needs_every_item_away_from_edges():
    inside = Detection('a', 0.9, np.zeros((480, 640), bool), (50, 50, 200, 200))
    at_edge = Detection('b', 0.9, np.zeros((480, 640), bool), (0, 50, 100, 200))
    assert frame_ready([inside], (480, 640), 10)
    assert not frame_ready([inside, at_edge], (480, 640), 10)
    assert not frame_ready([], (480, 640), 10)
    assert frame_signature([at_edge, inside]) == ('a', 'b')


def test_table_height_is_measured_and_z_offset_shows_up(cfg):
    """Hand-Eye 높이가 28 mm 틀린 상황(11-28 실물): 작업대 높이로 바로 드러나고, 보정값으로 맞춰짐."""
    import copy
    truth = real_layout(cfg)
    dets, depth, tcp = scene(cfg, truth)
    assert scan_items(dets, depth, INTR, tcp, cfg).table_z_measured == pytest.approx(34.5, abs=1.0)
    wrong = copy.deepcopy(cfg)
    wrong['vision']['T_gripper2camera'][2][3] += 28.0   # 카메라를 28 mm 낮게 앎 (손끝 z 축 = 아래)
    result = scan_items(dets, depth, INTR, tcp, wrong)
    assert result.table_z_measured == pytest.approx(34.5 - 28.0, abs=1.5)
    assert any('z_correction_mm' in n for n in result.notes)
    assert not all(o.accepted for o in result.objects)        # 높이가 틀려 제외되는 물건이 생김
    wrong['vision']['z_correction_mm'] = 28.0
    fixed = scan_items(dets, depth, INTR, tcp, wrong)
    assert fixed.table_z_measured == pytest.approx(34.5, abs=1.5)
    assert [o.accepted for o in fixed.objects] == [True, True, True]
