"""B 스위치 (설계 4.6): 원인(사람 · 로봇 접촉)이 있을 때만 폐루프를 세게."""
import numpy as np

from packing_looping.world.scene import Obj
from packing_looping.world.gate import (Gate, GateConfig, finger_footprints, human_presence, rects_overlap,
                                  sweep_hits)


def test_rects_overlap_separating_axis():
    a = Obj("a", (40, 20, 10), 0, 0).corners_xy()
    b = Obj("b", (40, 20, 10), 35, 0).corners_xy()
    c = Obj("c", (40, 20, 10), 45, 0).corners_xy()
    d = Obj("d", (40, 20, 10), 30, 30, yaw=np.pi / 4).corners_xy()
    assert rects_overlap(a, b)
    assert not rects_overlap(a, c)
    assert not rects_overlap(a, d)


def test_fingers_sit_outside_the_object_along_grip_axis():
    oreo = Obj("OREO#1", (66, 52, 50), 0, 0)
    f1, f2 = finger_footprints(oreo, open_width_mm=72.0, finger_w_mm=20.0, finger_t_mm=10.0)
    ys = sorted([f1[:, 1].mean(), f2[:, 1].mean()])
    assert abs(ys[0] - (-41.0)) < 1e-6 and abs(ys[1] - 41.0) < 1e-6


def test_sweep_hits_close_neighbour_only():
    oreo = Obj("OREO#1", (66, 52, 50), 0, 0)
    near = Obj("JELLY#1", (126, 31, 12), 0, 58)     # 손가락 자리(y 36 ~ 46)에 걸침
    far = Obj("JELLY#2", (126, 31, 12), 0, 120)
    assert sweep_hits(oreo, [near], open_width_mm=72.0, margin_mm=5.0)
    assert not sweep_hits(oreo, [far], open_width_mm=72.0, margin_mm=5.0)


def test_human_presence_ignores_robot_mask():
    bg = np.full((48, 64), 100.0)
    band = np.zeros_like(bg, bool)
    band[:6, :] = band[-6:, :] = band[:, :6] = band[:, -6:] = True
    frame = bg.copy()
    frame[0:6, 20:40] = 200.0                      # 테두리에 뭔가 들어옴
    robot = np.zeros_like(band)
    assert human_presence(frame, bg, band, robot, theta=5.0)[0]
    robot[0:6, 20:40] = True                       # 그게 로봇 팔이면
    assert not human_presence(frame, bg, band, robot, theta=5.0)[0]


def test_gate_modes_and_hold():
    g = Gate(GateConfig(enabled=True, closed_hz=15.0, fixed_hz=10.0, hold_s=2.0))
    assert g.update(0.0, human=False, contact=False, event=False).mode == "OPEN"
    assert g.update(0.1, human=True, contact=False, event=False).mode == "CLOSED"
    assert g.update(1.0, human=False, contact=False, event=False).mode == "CLOSED"   # 2 s 유지
    assert g.update(2.5, human=False, contact=False, event=False).mode == "OPEN"
    st = g.update(2.6, human=False, contact=False, event=False, in_commit=True)
    assert st.mode == "CLOSED" and st.rate_hz == 15.0


def test_gate_disabled_is_fixed_rate():
    g = Gate(GateConfig(enabled=False, fixed_hz=10.0))
    st = g.update(0.0, human=True, contact=True, event=True)
    assert st.mode == "FIXED" and st.rate_hz == 10.0


def test_human_presence_catches_narrow_arm_in_wide_band():
    # 띠 전체 평균은 작아도, 팔 하나 굵기(36 px)만 바뀌면 사람으로 본다
    bg = np.zeros((96, 128))
    band = np.zeros_like(bg, bool)
    band[:6, :] = band[-6:, :] = band[:, :6] = band[:, -6:] = True
    frame = bg.copy()
    frame[45:51, 0:6] = 80.0
    hit, frac = human_presence(frame, bg, band, np.zeros_like(band), theta=3.0)
    assert hit and frac > 0.01
