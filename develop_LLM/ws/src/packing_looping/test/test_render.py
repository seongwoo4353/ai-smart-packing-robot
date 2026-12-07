"""예측 깊이 렌더 (설계 4.2): 내려다보는 카메라가 작업대 · 상자형 물건의 깊이를 맞게 그리는지."""
import numpy as np

from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.scene import Obj, Scene
from packing_looping.world.render import render_depth

INTR = Intrinsics(fx=300.0, fy=300.0, cx=79.5, cy=59.5, width=160, height=120)
TABLE_Z = 0.0


def test_empty_table_depth_is_camera_height():
    cam = look_down(0.0, 0.0, 400.0)
    depth, label = render_depth(Scene(table_z=TABLE_Z, objects=[]), INTR, cam)
    center = depth[60, 80]
    assert abs(center - 400.0) < 0.5
    assert (label == -1).all()


def test_box_top_is_closer_and_labelled():
    oreo = Obj("OREO#1", dims=(66.0, 52.0, 50.0), x=0.0, y=0.0, yaw=0.0)
    cam = look_down(0.0, 0.0, 400.0)
    depth, label = render_depth(Scene(table_z=TABLE_Z, objects=[oreo]), INTR, cam)
    assert abs(depth[60, 80] - 350.0) < 0.5
    assert label[60, 80] == 0
    # 물건 밖 (이미지 구석) 은 작업대
    assert abs(depth[2, 2] - 400.0 / 1.0) < 40.0 and label[2, 2] == -1


def test_yaw_rotates_footprint():
    # 긴 변 120 mm 를 x 축 → 90° 돌리면 y 축으로. x 방향 50 mm 지점은 돌린 뒤에는 물건 밖
    stick = Obj("PEPERO#1", dims=(120.0, 20.0, 20.0), x=0.0, y=0.0, yaw=0.0)
    cam = look_down(0.0, 0.0, 400.0)
    u = int(round(INTR.cx + 50.0 * INTR.fx / 380.0))      # 윗면 높이에서 x = +50 mm 인 픽셀
    d0, _ = render_depth(Scene(TABLE_Z, [stick]), INTR, cam)
    stick_rot = Obj("PEPERO#1", dims=(120.0, 20.0, 20.0), x=0.0, y=0.0, yaw=np.pi / 2)
    d1, _ = render_depth(Scene(TABLE_Z, [stick_rot]), INTR, cam)
    assert abs(d0[60, u] - 380.0) < 0.5
    assert abs(d1[60, u] - 400.0) < 0.5


def test_render_only_selected_pixels_matches_full():
    oreo = Obj("OREO#1", dims=(66.0, 52.0, 50.0), x=10.0, y=-5.0, yaw=0.3)
    cam = look_down(0.0, 0.0, 400.0)
    full, _ = render_depth(Scene(TABLE_Z, [oreo]), INTR, cam)
    vs, us = np.array([10, 60, 90]), np.array([20, 85, 140])
    part, _ = render_depth(Scene(TABLE_Z, [oreo]), INTR, cam, pixels=(vs, us))
    assert np.allclose(part, full[vs, us])
