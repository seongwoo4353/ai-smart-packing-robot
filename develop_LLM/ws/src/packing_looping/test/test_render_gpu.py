"""GPU 렌더가 numpy 렌더와 같은 답인지 (torch · CUDA 없으면 건너뜀)."""
import numpy as np
import pytest

from packing_looping.world import render_gpu
from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.render import render_depth
from packing_looping.world.scene import Obj, Scene

pytestmark = pytest.mark.skipif(not render_gpu.available(), reason="torch CUDA 없음 (~/.venvs/yolo 로 돌리면 시험)")

INTR = Intrinsics(fx=300.0, fy=300.0, cx=79.5, cy=59.5, width=160, height=120)
SCENE = Scene(0.0, [Obj("A", (66, 52, 50), 0, 0, 0.3), Obj("B", (80, 40, 30), 70, -40, 1.1),
                    Obj("C", (60, 60, 20), -60, 30, 0.0, z=50.0)])


def test_same_as_numpy():
    cam = look_down(5.0, -3.0, 400.0, 0.2)
    d0, l0 = render_depth(SCENE, INTR, cam)
    d1, l1 = render_gpu.render_depth(SCENE, INTR, cam)
    assert np.mean(l0 == l1) > 0.995                       # 모서리 픽셀 몇 개는 float32 차이
    ok = l0 == l1
    assert np.max(np.abs(d0[ok] - d1[ok])) < 0.05


def test_batch_matches_single():
    cams = np.stack([look_down(x, 0.0, 400.0) for x in (-20.0, 0.0, 20.0)])
    d, _ = render_gpu.render_batch(SCENE, INTR, cams)
    for i, c in enumerate(cams):
        assert np.allclose(d[i], render_gpu.render_depth(SCENE, INTR, c)[0], atol=1e-3)


def test_empty_scene_is_table():
    d, l = render_gpu.render_depth(Scene(0.0, []), INTR, look_down(0, 0, 400))
    assert (l == -1).all() and np.allclose(d, 400.0, atol=1e-3)
