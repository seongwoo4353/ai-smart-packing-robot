"""S7 실물 측정 분석 (합성 자료): speedl 지연 · 정지 거리 · 주기 흔들림 · 카메라 지연 Δt · 깊이 잡음 · z_min."""
import numpy as np
import pytest

from pack_ros.measure import camera_delay, depth_noise, interval_stats, speedl_latency, stop_distance, z_min
from pack_ros.robot_io import PoseBuffer


def ramp(t0, v, ts):
    return [max(0.0, (t - t0)) * v for t in ts]


def test_speedl_latency_first_motion_after_command():
    ts = np.arange(0, 1, 0.01)
    xs = ramp(0.38, 100.0, ts)                     # 0.3 s 에 명령, 0.38 s 부터 움직임
    assert speedl_latency(0.3, ts, [[x, 0, 0] for x in xs], move_mm=0.5) == pytest.approx(0.085, abs=0.011)


def test_stop_distance_after_stop_command():
    ts = np.arange(0, 2, 0.01)
    xs = [min(t, 1.0) * 100.0 for t in ts]          # 1.0 s 에 멈춤 명령, 그 자리에서 섬
    xs = [x + (5.0 if t > 1.05 else 0.0) for x, t in zip(xs, ts)]    # 멈추기까지 5 mm 더 감
    assert stop_distance(1.0, ts, [[x, 0, 0] for x in xs]) == pytest.approx(5.0, abs=0.6)


def test_interval_stats():
    m, sd, gap = interval_stats([0.0, 0.02, 0.04, 0.07, 0.09])
    assert m == pytest.approx(0.0225) and gap == pytest.approx(0.03) and sd > 0


def test_camera_delay_recovers_true_delay():
    pytest.importorskip("robot_control")
    from robot_control.transforms import posx_to_matrix
    poses, true_d = PoseBuffer(keep_s=10.0), 0.06
    marker = np.array([600.0, -100.0, 35.0, 1.0])
    obs = []
    for k in range(100):
        t = k * 0.02
        posx = [500.0 + 80.0 * t, -100.0, 400.0, 0.0, 180.0, 0.0]
        poses.add(t, posx)
        if t > 0.3:                                  # 영상은 true_d 전 자세에서 찍힘, t 에 받음
            T = posx_to_matrix([500.0 + 80.0 * (t - true_d), -100.0, 400.0, 0.0, 180.0, 0.0])
            obs.append((t, (np.linalg.inv(T) @ marker)[:3]))
    d = camera_delay(obs, poses, np.eye(4), delays=np.arange(0.0, 0.2, 0.005))
    assert d == pytest.approx(true_d, abs=0.006)


def test_depth_noise_and_z_min():
    rng = np.random.default_rng(0)
    frames = [400.0 + rng.normal(0, 2.0, (20, 20)) for _ in range(30)]
    frames[0][0, 0] = 0.0                            # 빈 점 하나
    mean, sigma, valid = depth_noise(frames, (0, 20, 0, 20))
    assert mean == pytest.approx(400.0, abs=0.3) and sigma == pytest.approx(2.0, abs=0.3) and valid < 1.0
    assert z_min([(90.0, 0.2), (110.0, 0.93), (100.0, 0.6), (130.0, 0.99)]) == 110.0
