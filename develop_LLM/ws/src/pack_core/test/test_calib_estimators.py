import cv2
import numpy as np
import pytest

from pack_core.calib import estimators as E


def test_stop_model_exact():
    v = np.array([20.0, 40.0, 60.0, 80.0])
    s = v * 0.03 + v * v / (2 * 800.0)
    m = E.fit_stop_model(v, s)
    assert m.tau_s == pytest.approx(0.03) and m.accel == pytest.approx(800.0)
    vmax = E.max_speed_for_stop(m, 10.0)
    assert m.distance(vmax) == pytest.approx(10.0)


def test_onset_recovers_start_under_constant_accel():
    ts = np.arange(0.0, 0.5, 0.01)
    t_start, a = 0.163, 800.0
    x = np.where(ts > t_start, 0.5 * a * (ts - t_start) ** 2, 0.0)
    ps = np.stack([x, 0 * x, 0 * x], 1)
    assert E.onset_time(ts, ps, t_cmd=0.1) == pytest.approx(t_start, abs=0.003)


def test_z_min_sigma_l_cam():
    z = np.array([100, 110, 120, 130, 140.0])
    assert E.find_z_min(z, [0.0, 0.5, 1.0, 1.0, 1.0]) == pytest.approx(118.0)
    zz = np.linspace(120, 330, 10)
    f = E.fit_sigma(zz, 2.5e-6 * zz ** 2 + 1.0)
    assert f.k == pytest.approx(2.5e-6) and f.sigma0 == pytest.approx(1.0)
    assert f.subpixel(640, 50) == pytest.approx(0.08)
    assert E.estimate_l_cam([150, 200], [70, 120], 0.0) == pytest.approx(80.0)


def test_stamp_stats_and_observe_speed():
    ts = np.cumsum(np.full(200, 0.01))
    st = E.analyze_stamps(ts)
    assert st.rate_hz == pytest.approx(100.0)
    assert E.max_observe_speed(st, tol_mm=2.0, accel=800) > 1000     # 흔들림 0 이면 사실상 제한 없음


def test_extrinsic_pnp():
    k = np.array([[615.0, 0, 319.5], [0, 615.0, 239.5], [0, 0, 1]])
    t = np.eye(4)
    t[:3, :3] = cv2.Rodrigues(np.array([np.pi - 0.05, 0.03, 0.2]))[0]
    t[:3, 3] = (40, -30, 900)
    rng = np.random.default_rng(0)
    pts = np.c_[rng.uniform(-80, 80, (20, 2)), rng.uniform(50, 250, 20)]
    cam = (np.linalg.inv(t) @ np.c_[pts, np.ones(20)].T).T[:, :3]
    pix = (k @ (cam / cam[:, 2:]).T).T[:, :2]
    ex = E.solve_extrinsic(pts, pix, k)
    assert ex.rms_px < 1e-3
    assert np.allclose(ex.t_base_cam, t, atol=1e-3)
