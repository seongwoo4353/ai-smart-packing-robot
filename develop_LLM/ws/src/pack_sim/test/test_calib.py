"""자가 측정 루틴이 가상 로봇에 숨긴 정답을 맞히는지 + 음성 정지 · 안전 상자."""
import numpy as np
import pytest

from pack_core.calib.routine import CalibPlan, SafetyBounds, run_all
from pack_core.workspace import ROBOT_HOME, WORKSPACE
from pack_sim.calib_world import CalibSimWorld, Truth

TABLE_Z = WORKSPACE.table_z(ROBOT_HOME[0], ROBOT_HOME[1])
HOME = (ROBOT_HOME[0], ROBOT_HOME[1], TABLE_Z + 150.0)


@pytest.mark.parametrize("tr", [Truth(), Truth(cmd_latency_s=0.12, stop_latency_s=0.05, accel=500.0, l_cam_mm=95.0,
                                                z_min_mm=130.0)])
def test_calib_recovers_hidden_truth(tr):
    w = CalibSimWorld(tr, start=HOME, table_z=TABLE_Z, seed=3)
    rep = run_all(w, HOME, k_fixed=w.k_fixed, marker_offset=tr.marker_offset)
    assert rep.aborted == ""
    assert all(it.ok for it in rep.items.values()), {k: it.checks for k, it in rep.items.items()}
    it = rep.items
    assert it["명령 지연"].value["median_s"] == pytest.approx(tr.cmd_latency_s, abs=0.01)
    assert it["정지 거리"].value["tau_s"] == pytest.approx(tr.stop_latency_s, abs=0.01)
    assert it["정지 거리"].value["accel"] == pytest.approx(tr.accel, rel=0.05)
    p = rep.params
    assert p["l_cam"] == pytest.approx(tr.l_cam_mm, abs=1.0)
    assert p["z_min"] == pytest.approx(tr.z_min_mm, abs=3.0)
    assert p["noise"].subpixel == pytest.approx(tr.noise.subpixel, rel=0.15)
    assert p["noise"].floor_mm == pytest.approx(tr.noise.floor_mm, abs=0.1)
    assert np.linalg.norm(p["fixed_t_base_cam"][:3, 3] - w.fixed_pose_true[:3, 3]) < 3.0
    # 접근 속도 상한: 측정한 정지 모델로 s(v_max) ≤ 10 mm
    v = p["v_max"]
    assert v * tr.stop_latency_s + v * v / (2 * tr.accel) <= SafetyBounds().stop_max_mm + 0.5


def test_voice_stop_aborts_within_one_tick():
    w = CalibSimWorld(Truth(), start=HOME, table_z=TABLE_Z, voice_stop_at_s=5.0)
    rep = run_all(w, HOME, k_fixed=w.k_fixed)
    assert rep.aborted == "음성 정지"
    stops = [t for t, k in w.commands if k == "stop" and t >= 5.0]
    assert stops and stops[0] - 5.0 <= 0.06                 # 0.05 s 마다 확인 → 정지 명령
    moves_after = [t for t, k in w.commands if k == "move" and t > stops[0]]
    assert not moves_after                                   # 정지 뒤 새 이동 없음


def test_unsafe_home_is_refused():
    low = (HOME[0], HOME[1], TABLE_Z + 5.0)
    w = CalibSimWorld(Truth(), start=low, table_z=TABLE_Z)
    rep = run_all(w, low, k_fixed=w.k_fixed)                 # 작업대 위 5 mm < 15 mm
    assert "높이 범위 밖" in rep.aborted
    assert not w.commands


def test_outside_workspace_is_refused():
    far = (WORKSPACE.x_max - 30.0, 0.0, TABLE_Z + 150.0)     # home ±80 mm 상자가 평면도 밖으로 나감
    w = CalibSimWorld(Truth(), start=far, table_z=TABLE_Z)
    rep = run_all(w, far, k_fixed=w.k_fixed)
    assert "작업 공간" in rep.aborted
    assert all(WORKSPACE.contains(*p[:2]) for p in [far])


def test_missing_fixed_camera_needs_human():
    w = CalibSimWorld(Truth(), start=HOME, table_z=TABLE_Z)
    rep = run_all(w, HOME, k_fixed=None, plan=CalibPlan(latency_trials=3, stop_speeds=(30.0, 60.0)))
    assert rep.items["고정 카메라"].needs_human
    assert rep.items["깊이 카메라"].ok
