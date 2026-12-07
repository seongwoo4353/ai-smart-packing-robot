"""벡터 이동 · 커밋 (설계 4.5)."""
import numpy as np

from packing_looping.motion.approach import ApproachConfig, ApproachController, commit_distance

DOWN = np.array([0.0, 0.0, -1.0])


def cfg(**kw):
    base = dict(v_max=100.0, a_max=400.0, d_stop=0.0, d_commit=40.0, k_perp=4.0, v_perp_max=40.0, eps_perp=3.0)
    base.update(kw)
    return ApproachConfig(**base)


def test_commit_distance_from_camera_min_range():
    # 카메라가 TCP 보다 접근 축으로 80 mm 뒤, 최소 측정 거리 110 mm, 여유 10 mm → 40 mm 남았을 때 커밋
    assert commit_distance(z_min_mm=110.0, l_cam_mm=80.0, margin_mm=10.0) == 40.0


def test_lateral_correction_before_commit_is_bounded():
    c = ApproachController(cfg())
    cmd = c.step(p=np.array([0.0, 0.0, 200.0]), p_g=np.array([30.0, 0.0, 50.0]), axis=DOWN)
    assert cmd.phase == "APPROACH"
    assert cmd.v[0] > 0 and abs(cmd.v[0]) <= 40.0 + 1e-9
    assert cmd.v[2] < 0 and abs(cmd.v[2]) <= 100.0 + 1e-9


def test_after_commit_target_changes_do_not_move_sideways():
    c = ApproachController(cfg())
    c.step(p=np.array([0.0, 0.0, 85.0]), p_g=np.array([1.0, 0.0, 50.0]), axis=DOWN)   # d = 35 → 커밋
    cmd = c.step(p=np.array([0.0, 0.0, 80.0]), p_g=np.array([20.0, 0.0, 50.0]), axis=DOWN)
    assert cmd.phase == "COMMIT"
    assert abs(cmd.v[0]) < 1e-9 and abs(cmd.v[1]) < 1e-9 and cmd.v[2] < 0


def test_entering_commit_with_large_side_error_holds_axis_but_keeps_correcting():
    c = ApproachController(cfg())
    cmd = c.step(p=np.array([0.0, 0.0, 85.0]), p_g=np.array([10.0, 0.0, 50.0]), axis=DOWN)
    assert cmd.phase == "HOLD"
    assert abs(cmd.v[2]) < 1e-9          # 접근 축은 멈춤
    assert cmd.v[0] > 0                  # 옆 보정은 계속 → 오차가 줄면 커밋
    assert not c.committed


def test_simulated_approach_reaches_target():
    c = ApproachController(cfg())
    p = np.array([5.0, -4.0, 200.0])
    p_g = np.array([0.0, 0.0, 50.0])
    for _ in range(2000):
        cmd = c.step(p, p_g, DOWN)
        assert np.linalg.norm(cmd.v[:2]) <= 40.0 + 1e-9 and abs(cmd.v[2]) <= 100.0 + 1e-9
        if cmd.phase == "ARRIVED":
            break
        p = p + cmd.v * 0.01
    assert cmd.phase == "ARRIVED"
    assert np.linalg.norm(p[:2] - p_g[:2]) < 1.0
    assert abs(p[2] - p_g[2]) < 1.5
