"""잔차 · 판정 (설계 4.3): 실제 깊이와 예측 깊이를 빼서 '그대로 · 움직임 · 사라짐 · 침입'을 가린다."""
import numpy as np

from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.scene import Obj, Scene
from packing_looping.world.render import render_depth
from packing_looping.world.residual import DepthNoise, ResidualConfig, analyze

INTR = Intrinsics(fx=300.0, fy=300.0, cx=79.5, cy=59.5, width=160, height=120)
CAM = look_down(0.0, 0.0, 400.0)
OREO = Obj("OREO#1", dims=(66.0, 52.0, 50.0), x=0.0, y=0.0, yaw=0.0)
NOISE = DepthNoise(subpixel=0.08, focal_px=300.0, baseline_mm=50.0, floor_mm=1.0)
CFG = ResidualConfig()


def measured(scene, seed=0):
    d, _ = render_depth(scene, INTR, CAM)
    rng = np.random.default_rng(seed)
    return d + rng.normal(0.0, 1.0, d.shape) * NOISE.sigma(d)


def test_noise_grows_with_square_of_depth():
    s300, s600 = NOISE.sigma(np.array(300.0)), NOISE.sigma(np.array(600.0))
    assert abs((s600 - NOISE.floor_mm) / (s300 - NOISE.floor_mm) - 4.0) < 1e-9


def test_unchanged_scene_reports_ok():
    belief = Scene(0.0, [OREO])
    rep = analyze(measured(belief), belief, INTR, CAM, NOISE, CFG)
    assert rep.objects["OREO#1"].status == "ok"
    assert rep.intrusions == []


def test_removed_object_reports_gone():
    belief = Scene(0.0, [OREO])
    rep = analyze(measured(Scene(0.0, [])), belief, INTR, CAM, NOISE, CFG)
    assert rep.objects["OREO#1"].status == "gone"
    assert rep.objects["OREO#1"].gone_ratio > 0.9


def test_shifted_object_reports_moved_not_gone():
    belief = Scene(0.0, [OREO])
    truth = Scene(0.0, [OREO.moved(dx=15.0)])
    rep = analyze(measured(truth), belief, INTR, CAM, NOISE, CFG)
    assert rep.objects["OREO#1"].status == "moved"


def test_hand_entering_is_intrusion_with_base_position():
    # 손 전체가 시야 안에 들어오게 카메라를 600 mm 로 (손 높이에서 시야 반폭 ≈ 128 mm)
    cam = look_down(0.0, 0.0, 600.0)
    belief = Scene(0.0, [OREO])
    hand = Obj("hand", dims=(40.0, 40.0, 120.0), x=-80.0, y=40.0)
    d, _ = render_depth(Scene(0.0, [OREO, hand]), INTR, cam)
    meas = d + np.random.default_rng(1).normal(0.0, 1.0, d.shape) * NOISE.sigma(d)
    rep = analyze(meas, belief, INTR, cam, NOISE, CFG)
    assert rep.objects["OREO#1"].status == "ok"
    assert len(rep.intrusions) == 1
    blob = rep.intrusions[0]
    assert abs(blob.x - (-80.0)) < 8.0 and abs(blob.y - 40.0) < 8.0
    assert blob.area_mm2 > 1000.0


def test_finger_mask_pixels_are_ignored():
    belief = Scene(0.0, [OREO])
    hand = Obj("finger", dims=(40.0, 40.0, 120.0), x=-80.0, y=40.0)
    meas = measured(Scene(0.0, [OREO, hand]))
    _, lab = render_depth(Scene(0.0, [hand]), INTR, CAM)
    finger_mask = lab == 0
    rep = analyze(meas, belief, INTR, CAM, NOISE, CFG, ignore_mask=finger_mask)
    assert rep.intrusions == []


def test_object_shifted_enough_to_look_gone_is_not_an_intrusion():
    belief = Scene(0.0, [OREO])
    truth = Scene(0.0, [OREO.moved(dx=18.0, dy=-6.0)])     # 원래 자리 36 % 가 비어 '사라짐' 경계
    rep = analyze(measured(truth), belief, INTR, CAM, NOISE, CFG)
    assert rep.objects["OREO#1"].status in ("moved", "gone")
    assert rep.intrusions == []
