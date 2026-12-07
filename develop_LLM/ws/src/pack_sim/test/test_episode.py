"""가상 세계 폐루프 집기 (설계 S2 · S3): 고장을 넣고 폐루프 · 개루프 · B 스위치를 비교한다."""
from pack_core.world.scene import Obj, Scene
from pack_sim.world import Fault, SimWorld
from pack_sim.episode import EpisodeConfig, run_pick

OREO = Obj("OREO#1", dims=(66.0, 52.0, 50.0), x=0.0, y=0.0, yaw=0.0)
JELLY = Obj("JELLY#1", dims=(126.0, 31.0, 12.0), x=0.0, y=110.0, yaw=0.0)


def world(faults=(), seed=0):
    truth = Scene(0.0, [OREO, JELLY])
    return SimWorld(truth, faults=list(faults), seed=seed), Scene(0.0, [OREO, JELLY])


def test_undisturbed_pick_succeeds_in_both_modes():
    for mode in ("open", "closed"):
        w, belief = world()
        r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode=mode))
        assert r.success, (mode, r.reason)


def test_push_during_approach_closed_loop_recovers_open_loop_misses():
    push = Fault("move", obj="OREO#1", at_height_mm=150.0, dx=18.0, dy=-6.0)
    w, belief = world([push])
    open_r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="open"))
    w, belief = world([push])
    closed_r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed"))
    assert not open_r.success and open_r.reason == "missed"
    assert closed_r.success, closed_r.reason
    assert closed_r.target_updates >= 1
    assert closed_r.yolo_calls == 0          # 작은 변위는 YOLO 없이 (L1)


def test_removed_during_approach_stops_instead_of_grabbing_air():
    gone = Fault("remove", obj="OREO#1", at_height_mm=150.0)
    w, belief = world([gone])
    r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed"))
    assert not r.success and r.reason == "target_gone"
    assert any(d["event"] == "TARGET_GONE" for d in r.decisions)


def test_hand_intrusion_waits_then_finishes():
    hand_in = Fault("hand_in", at_height_mm=170.0, hand=Obj("hand", (50.0, 50.0, 100.0), -90.0, -60.0))
    hand_out = Fault("hand_out", at_time_s=1.5)
    w, belief = world([hand_in, hand_out])
    r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed"))
    assert r.success, r.reason
    assert r.wait_s > 0.3
    assert any(d["event"] == "INTRUSION" for d in r.decisions)


def test_gate_open_mode_processes_fewer_frames_than_fixed_rate():
    w, belief = world()
    gated = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed", gate_enabled=True))
    w, belief = world()
    fixed = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed", gate_enabled=False))
    assert gated.success and fixed.success
    assert gated.frames < fixed.frames


def test_move_during_commit_is_caught_by_fixed_camera():
    late = Fault("move", obj="OREO#1", at_height_mm=55.0, dx=25.0)   # 손목 카메라가 못 보는 구간
    w, belief = world([late])
    r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed"))
    assert not r.success and r.reason == "changed_during_commit"


def test_waiting_checks_at_closed_rate_not_every_tick():
    hand_in = Fault("hand_in", at_height_mm=170.0, hand=Obj("hand", (50.0, 50.0, 100.0), -90.0, -60.0))
    w, belief = world([hand_in, Fault("hand_out", at_time_s=1.5)])
    r = run_pick(w, belief, "OREO#1", EpisodeConfig(mode="closed"))
    assert r.success
    assert r.frames <= (r.wait_s + 2.0) * 15.0 + 5      # 기다림 + 사람이 나간 뒤 유지 2 s, 15 Hz
