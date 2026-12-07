"""S6 손목 영상 → BASE 검출 (robot_control 측정 재사용, 합성 깊이 영상)."""
import math

import numpy as np
import pytest

pytest.importorskip("robot_control")
pytest.importorskip("cv2")

from robot_control.camera_scan import Detection as RcDet, ScanConfig  # noqa: E402
from robot_control.vision_refine import CameraIntrinsics, VisionConfig  # noqa: E402

from pack_ros.observe import inventory, pack_intrinsics, scene_objects, t_base_cam, to_pack_detections  # noqa: E402

CI = CameraIntrinsics(fx=600.0, fy=600.0, ppx=320.0, ppy=240.0)
TABLE = 35.0
VC = VisionConfig(grid_mm=2.0, min_height_mm=5.0, search_margin_mm=20.0, min_points=50, max_offset_mm=30.0,
                  max_yaw_diff_deg=20.0, max_size_diff_mm=30.0, camera_above_table_mm=300.0, min_camera_to_top_mm=100.0,
                  depth_unit_mm=1.0, table_z_mm=TABLE, tcp_to_camera=np.eye(4))
SC = ScanConfig(conf_min=0.5, edge_margin_px=8, stable_frames=1, mask_erode_px=1, min_points=50, size_tol_mm=30.0,
                height_tol_mm=30.0)
POSX = [500.0, 0.0, 400.0, 0.0, 180.0, 0.0]          # 아래를 봄 (카메라 = TCP)


def render(box_xy, size, height):
    """작업대(z=35) 위 상자 하나 깊이 영상 (mm) + 마스크."""
    T = t_base_cam(POSX, VC.tcp_to_camera)
    h, w = 480, 640
    v, u = np.mgrid[0:h, 0:w]
    ray = np.stack([(u - CI.ppx) / CI.fx, (v - CI.ppy) / CI.fy, np.ones_like(u, float)], -1) @ T[:3, :3].T
    o = T[:3, 3]
    top = TABLE + height
    s_top = (top - o[2]) / ray[..., 2]
    p = o + ray * s_top[..., None]
    inside = (np.abs(p[..., 0] - box_xy[0]) <= size[0] / 2) & (np.abs(p[..., 1] - box_xy[1]) <= size[1] / 2)
    depth = np.where(inside, o[2] - top, o[2] - TABLE).astype(float)
    return depth, inside


def test_t_base_cam_is_posx_times_hand_eye():
    T = t_base_cam(POSX, VC.tcp_to_camera)
    assert np.allclose(T[:3, 3], [500.0, 0.0, 400.0])
    assert np.allclose(T[:3, 2], [0.0, 0.0, -1.0])     # 카메라 z = 아래


def test_detection_measured_in_base_with_bottom_on_table():
    depth, mask = render((520.0, -30.0), (100.0, 40.0), 50.0)
    ys, xs = np.nonzero(mask)
    det = RcDet("OREO_original", 0.9, mask, (xs.min(), ys.min(), xs.max(), ys.max()))
    dets, notes = to_pack_detections([det], depth, CI, POSX, VC, SC, dims_of=lambda n: (100.0, 40.0, 50.0))
    assert len(dets) == 1, notes
    d = dets[0]
    assert d.product == "OREO_original"
    assert d.x == pytest.approx(520.0, abs=3.0) and d.y == pytest.approx(-30.0, abs=3.0)
    assert abs(math.sin(d.yaw)) < 0.1                   # 긴 변이 x 방향
    assert d.z == pytest.approx(0.0, abs=4.0)           # 작업대 위에 놓임
    assert d.dims == (100.0, 40.0, 50.0)


def test_edge_detection_is_skipped_with_note():
    depth, mask = render((520.0, -30.0), (100.0, 40.0), 50.0)
    det = RcDet("OREO_original", 0.9, mask, (0.0, 100.0, 300.0, 200.0))   # 화면 왼쪽 끝에 걸림
    dets, notes = to_pack_detections([det], depth, CI, POSX, VC, SC)
    assert dets == [] and "가장자리" in notes[0]


def test_low_confidence_dropped_and_scene_inventory():
    depth, mask = render((520.0, -30.0), (100.0, 40.0), 50.0)
    ys, xs = np.nonzero(mask)
    box = (xs.min(), ys.min(), xs.max(), ys.max())
    dets, _ = to_pack_detections([RcDet("OREO_original", 0.9, mask, box), RcDet("pie", 0.2, mask, box)],
                                 depth, CI, POSX, VC, SC)
    assert [d.product for d in dets] == ["OREO_original"]
    objs = scene_objects(dets, TABLE)
    assert objs[0]["class_name"] == "OREO_original" and len(objs[0]["center_mm"]) == 3
    assert inventory(dets) == {"OREO_original": 1}
    pi = pack_intrinsics(CI, 640, 480)
    assert (pi.fx, pi.cx, pi.width, pi.height) == (600.0, 320.0, 640, 480)
