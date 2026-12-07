"""변위 추정 (설계 4.4): YOLO 없이 '얼마나 · 어느 쪽으로' 움직였는지."""
import numpy as np

from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.scene import Obj, Scene
from packing_looping.world.render import render_depth
from packing_looping.world.residual import DepthNoise, ResidualConfig
from packing_looping.world.displacement import estimate_blob, refine_gn, estimate

INTR = Intrinsics(fx=300.0, fy=300.0, cx=79.5, cy=59.5, width=160, height=120)
CAM = look_down(0.0, 0.0, 400.0)
NOISE = DepthNoise(subpixel=0.08, focal_px=300.0, baseline_mm=50.0, floor_mm=1.0)
CFG = ResidualConfig()
OREO = Obj("OREO#1", dims=(66.0, 52.0, 50.0), x=0.0, y=0.0, yaw=0.0)


def measured(scene, seed=0):
    d, _ = render_depth(scene, INTR, CAM)
    return d + np.random.default_rng(seed).normal(0.0, 1.0, d.shape) * NOISE.sigma(d)


def test_blob_finds_shift_and_rotation():
    belief = Scene(0.0, [OREO])
    meas = measured(Scene(0.0, [OREO.moved(dx=15.0, dy=-8.0, dyaw=0.15)]))
    d = estimate_blob(meas, belief, "OREO#1", INTR, CAM, CFG)
    assert d.ok
    assert abs(d.dx - 15.0) < 3.0 and abs(d.dy - (-8.0)) < 3.0
    assert abs(d.dyaw - 0.15) < 0.05


def test_blob_keeps_small_yaw_instead_of_flipping():
    belief = Scene(0.0, [OREO.moved(dyaw=0.05)])
    meas = measured(Scene(0.0, [OREO.moved(dyaw=-0.05)]))
    d = estimate_blob(meas, belief, "OREO#1", INTR, CAM, CFG)
    assert abs(d.dyaw - (-0.10)) < 0.05


def test_blob_reports_not_ok_when_object_gone():
    belief = Scene(0.0, [OREO])
    d = estimate_blob(measured(Scene(0.0, [])), belief, "OREO#1", INTR, CAM, CFG)
    assert not d.ok


def test_gauss_newton_does_not_make_it_worse():
    truth = OREO.moved(dx=12.0, dy=6.0, dyaw=0.08)
    belief = Scene(0.0, [OREO])
    meas = measured(Scene(0.0, [truth]), seed=3)
    init = estimate_blob(meas, belief, "OREO#1", INTR, CAM, CFG, noise=NOISE)
    ref = refine_gn(meas, belief, "OREO#1", init, INTR, CAM, NOISE, CFG)
    assert ref.cost <= init.cost + 1e-9
    err_init = np.hypot(init.dx - 12.0, init.dy - 6.0)
    err_ref = np.hypot(ref.dx - 12.0, ref.dy - 6.0)
    assert err_ref <= err_init + 0.5
    assert err_ref < 2.5


def test_estimate_default_is_blob_only():
    belief = Scene(0.0, [OREO])
    meas = measured(Scene(0.0, [OREO.moved(dx=10.0)]))
    d = estimate(meas, belief, "OREO#1", INTR, CAM, NOISE, CFG)
    assert d.method == "blob"
    d2 = estimate(meas, belief, "OREO#1", INTR, CAM, NOISE, CFG, refine=True)
    assert d2.method in ("blob+gn", "blob")
