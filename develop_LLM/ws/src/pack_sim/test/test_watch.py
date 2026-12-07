"""S2 가상 시험: 손목 카메라로 둘러보며 추적 · 격자 (케이스 1 밀림 · A 사라짐 · 2 손 · 3 새 물건 · 5 임시 자리)."""
import numpy as np

from pack_core.world.grid import PickupGrid
from pack_core.world.scene import Obj, Scene
from pack_core.world.track import Tracker, TrackState
from pack_sim.watch import hold, sweep, watch
from pack_sim.world import Fault, SimWorld

OREO = Obj("OREO#1", (66.0, 52.0, 50.0), 0.0, 0.0, 0.2)
POCKY = Obj("POCKY#1", (150.0, 70.0, 22.0), 0.0, 180.0, 1.4)
JELLY = Obj("JELLY#1", (126.0, 31.0, 12.0), 260.0, 0.0, 0.0)
ABOVE_OREO = (0.0, 0.0, 300.0)            # 카메라 시야 ≈ 380 × 285 mm
ABOVE_JELLY = (260.0, 0.0, 300.0)
FAR = (700.0, 0.0, 300.0)                 # 아무것도 안 보이는 곳


def scanned(faults=(), objs=(OREO, POCKY, JELLY)):
    w = SimWorld(Scene(0.0, list(objs)), faults=list(faults), seed=1)
    tk = Tracker()
    # 물건 수령 촬영: 위를 훑음 (+ 보러 가기 자리)
    watch(w, tk, sweep([(0, 0, 300), (0, 180, 300), (260, 0, 300)], 1.0), 0.0, 2.0)
    tk.arm()
    return w, tk


def track_of(tk, product):
    return next(t for t in tk.tracks.values() if t.product == product and t.state != TrackState.LOST)


def test_scan_builds_one_track_per_object():
    _, tk = scanned()
    live = [t for t in tk.tracks.values() if t.state != TrackState.LOST]
    assert sorted(t.product for t in live) == ["JELLY", "OREO", "POCKY"]
    o = track_of(tk, "OREO")
    assert np.hypot(o.s[0] - OREO.x, o.s[1] - OREO.y) < 3.0
    assert o.dims == OREO.dims


def test_case1_small_push_in_view_moves_track():
    w, tk = scanned([Fault("move", obj="OREO#1", at_time_s=3.0, dx=15.0, dy=-6.0)])
    r = watch(w, tk, hold(ABOVE_OREO), 2.1, 4.5)
    o = track_of(tk, "OREO")
    assert "TARGET_MOVED" in r.kinds(o.id)
    assert np.hypot(o.s[0] - 15.0, o.s[1] + 6.0) < 3.0
    assert "TRACK_LOST" not in r.kinds()


def test_caseA_removed_in_view_is_lost():
    w, tk = scanned([Fault("remove", obj="OREO#1", at_time_s=3.0)])
    oid = track_of(tk, "OREO").id
    r = watch(w, tk, hold(ABOVE_OREO), 2.1, 5.0)
    assert r.kinds(oid) == ["TRACK_LOST"]
    assert tk.tracks[oid].state == TrackState.LOST


def test_out_of_view_is_not_lost_until_seen_empty():
    w, tk = scanned([Fault("remove", obj="OREO#1", at_time_s=3.0)])
    oid = track_of(tk, "OREO").id
    r = watch(w, tk, hold(FAR), 2.1, 6.0)                       # 안 보는 동안 사라짐
    assert tk.tracks[oid].state == TrackState.OUT_OF_VIEW and "TRACK_LOST" not in r.kinds(oid)
    r = watch(w, tk, hold(ABOVE_OREO), 6.1, 8.0)                # 돌아와서 보니 비어 있음
    assert r.kinds(oid) == ["TRACK_LOST"]


def test_case2_hand_occludes_but_does_not_kill_track():
    hand = Obj("hand", (90.0, 80.0, 80.0), 0.0, 0.0, 0.0, z=60.0)      # 오레오 위를 덮는 손
    w, tk = scanned([Fault("hand_in", at_time_s=3.0, hand=hand), Fault("hand_out", at_time_s=4.5)])
    oid = track_of(tk, "OREO").id
    r = watch(w, tk, hold(ABOVE_OREO), 2.1, 6.0)
    assert "TRACK_LOST" not in r.kinds(oid)
    assert tk.tracks[oid].state == TrackState.VISIBLE
    assert not [e for e in r.events if e.kind == "NEW_OBJECT"]         # 손은 물건으로 안 셈


def test_case3_new_object_after_arm():
    choco = Obj("CHOCO#1", (90.0, 60.0, 25.0), 120.0, -80.0, 0.5)
    w, tk = scanned([Fault("add", at_time_s=3.0, add_obj=choco)])
    r = watch(w, tk, hold(ABOVE_OREO), 2.1, 4.5)
    news = [e for e in r.events if e.kind == "NEW_OBJECT"]
    assert len(news) == 1 and news[0].data["product"] == "CHOCO"


def test_held_object_leaves_without_lost_event():
    w, tk = scanned([Fault("remove", obj="OREO#1", at_time_s=3.0)])   # 로봇이 집어 감 = 진짜 장면에서 빠짐
    oid = track_of(tk, "OREO").id
    tk.mark(oid, TrackState.HELD)
    r = watch(w, tk, hold(ABOVE_OREO), 2.1, 5.0)
    assert "TRACK_LOST" not in r.kinds(oid) and tk.tracks[oid].state == TrackState.HELD


# ---------------------------------------------------------------- 케이스 5 임시 자리
def grid_after(path, t1):
    w = SimWorld(Scene(0.0, [OREO, POCKY, JELLY]), seed=2)
    g = PickupGrid(-200.0, 400.0, -150.0, 300.0, 0.0)
    watch(w, Tracker(), path, 0.0, t1, grid=g)
    return g


def _clear_of(spot, dims, objs, margin=10.0):
    r = np.hypot(*dims[:2]) / 2
    for o in objs:
        if np.hypot(spot.x - o.x, spot.y - o.y) < r + np.hypot(*o.dims[:2]) / 2 * 0.5 + margin:
            return False
    return True


def test_case5_stash_spot_avoids_objects_and_unknown():
    g = grid_after(sweep([(0, 0, 300), (0, 180, 300), (260, 0, 300), (260, 180, 300)], 1.0), 3.0)
    assert g.unknown_ratio() < 0.6
    s = g.find_spot((66.0, 52.0, 50.0), ref_xy=(0.0, 0.0), avoid=[(OREO.x, OREO.y)])
    assert s is not None
    assert _clear_of(s, (66.0, 52.0), [OREO, POCKY, JELLY])
    iy, ix = g.cell(s.x, s.y)
    assert g.seen[int(iy), int(ix)]                                # 본 칸에만 둠


def test_case5_no_spot_when_area_unknown():
    g = PickupGrid(-200.0, 400.0, -150.0, 300.0, 0.0)               # 아무것도 안 봄
    assert g.find_spot((66.0, 52.0, 50.0), ref_xy=(0.0, 0.0)) is None


def test_mark_object_blocks_spot():
    g = grid_after(sweep([(0, 0, 300), (0, 180, 300), (260, 0, 300), (260, 180, 300)], 1.0), 3.0)
    s1 = g.find_spot((66.0, 52.0, 50.0), ref_xy=(0.0, 0.0))
    g.mark_object(s1.x, s1.y, (66.0, 52.0, 50.0))
    s2 = g.find_spot((66.0, 52.0, 50.0), ref_xy=(0.0, 0.0))
    assert s2 is not None and np.hypot(s2.x - s1.x, s2.y - s1.y) > 60.0


def test_gpu_render_gives_same_tracking():
    import pytest
    from pack_core.world import render_gpu
    if not render_gpu.available():
        pytest.skip("torch CUDA 없음")
    w, tk = scanned([Fault("remove", obj="OREO#1", at_time_s=3.0)])
    oid = track_of(tk, "OREO").id
    r = watch(w, tk, hold(ABOVE_OREO), 2.1, 5.0, render=render_gpu.best_render())
    assert r.kinds(oid) == ["TRACK_LOST"]
