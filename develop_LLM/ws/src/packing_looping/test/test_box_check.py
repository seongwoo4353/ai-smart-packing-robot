"""상자 확인 순수 판정 (docs/2026-12-02-상자확인-설계.md 1 · 2단계)."""
import math

from packing_looping.box_check import (BoxCheckConfig, BoxFrame, Expect, box_diff, held_corners, judge, measure,
                                       occluded, view_xy)
from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.track import Detection

CFG = BoxCheckConfig()
OREO = Expect("t1", "OREO", 400.0, 100.0, 0.0, 1.0, (52.0, 120.0, 40.0))
PEP = Expect("t2", "PEP", 480.0, 100.0, 0.0, 1.0, (88.0, 160.0, 30.0))
INTR = Intrinsics(909.0, 909.0, 640.0, 360.0, 1280, 720)


def det(e, dx=0.0, dy=0.0, dyaw=0.0, dz=0.0, product=None):
    return Detection(e.x + dx, e.y + dy, e.yaw + dyaw, e.z + dz, product or e.product, 0.9, e.dims)


def frames(*dets_per_frame):
    return [BoxFrame(float(k), 0.0, tuple(ds)) for k, ds in enumerate(dets_per_frame)]


def run(fr, expects=(OREO, PEP), unknown=()):
    ex = list(expects)
    return judge(ex, measure(ex, fr, CFG), set(unknown), CFG)


def test_unchanged_is_ok():
    v = run(frames([det(OREO, 3), det(PEP, -2)], [det(OREO, 4), det(PEP, -1)]))
    assert v.status == "ok" and v.items["t1"]["status"] == "ok"


def test_small_shift_and_measured_pose():
    v = run(frames([det(OREO, 25), det(PEP)], [det(OREO, 27), det(PEP)]))
    assert v.status == "shift" and v.items["t1"]["status"] == "shift"
    assert abs(v.meas["t1"][0] - 426.0) < 0.1                       # 중앙값


def test_big_shift_lifted_and_rotated_are_bad():
    assert run(frames([det(OREO, 60), det(PEP)])).status == "bad"
    assert run(frames([det(OREO, dz=30), det(PEP)])).status == "bad"               # 들림
    assert run(frames([det(OREO, dyaw=math.radians(30)), det(PEP)])).status == "bad"


def test_yaw_symmetry_flip_is_ok():
    assert run(frames([det(OREO, dyaw=math.pi), det(PEP, dyaw=-math.pi)])).status == "ok"


def test_missing_is_unseen_and_bad_wins():
    assert run(frames([det(PEP)])).status == "unseen"
    assert run(frames([det(PEP, 90)])).status == "unseen"                          # match_mm 밖 → 짝 없음
    assert run(frames([det(OREO, 60)])).status == "bad"                            # 크게 다름 > 안 보임


def test_match_two_same_products():
    a = Expect("a", "OREO", 400.0, 100.0, 0.0, 1.0, (52.0, 120.0, 40.0))
    b = Expect("b", "OREO", 460.0, 100.0, 0.0, 1.0, (52.0, 120.0, 40.0))
    v = run(frames([det(a, 5), det(b, -5)]), (a, b))
    assert v.status == "ok" and abs(v.meas["a"][0] - 405) < 0.1 and abs(v.meas["b"][0] - 455) < 0.1


def test_occluded_items_are_unknown():
    v = run(frames([det(PEP)]), unknown=("t1",))
    assert v.status == "ok" and v.items["t1"]["status"] == "unknown" and "가려짐 1개" in v.why


def test_occlusion_geometry():
    T = look_down(440.0, 100.0, 450.0)                                             # 두 물건 사이 위 400 mm
    assert not occluded(INTR, T, OREO, 0.0, None, 20)
    held = held_corners((400.0, 100.0, 200.0), 0.0, (52.0, 120.0, 40.0), 20.0)    # OREO 바로 위에 든 물건
    assert occluded(INTR, T, OREO, 0.0, held, 20)
    far = Expect("t9", "OREO", 2000.0, 100.0, 0.0, 1.0, (52.0, 120.0, 40.0))
    assert occluded(INTR, T, far, 0.0, None, 20)                                   # 화면 밖


def test_view_xy():
    x, y = view_xy(look_down(300.0, -50.0, 400.0), 0.0)
    assert abs(x - 300) < 1e-6 and abs(y + 50) < 1e-6


def test_inbox_detections_go_to_box_frames_not_tracker():
    from packing_looping.adapters import TrackerPerception
    from packing_looping.world.track import TrackState
    p = TrackerPerception((400.0, 720.0, -330.0, 0.0))
    p.box_region = lambda: (313.0, 693.0, 54.0, 339.0)
    d = lambda x, y: Detection(x, y, 0.0, 1.0, "cup", 0.9, (60.0, 50.0, 40.0))
    for k in range(5):
        p.feed(k * 0.1, [d(500, -100), d(450, 150)])
    assert [(round(t.s[0]), round(t.s[1])) for t in p.tk.tracks.values()] == [(500, -100)]
    assert len(p.box_frames) == 5 and [(x.x, x.y) for x in p.box_frames[-1].dets] == [(450, 150)]
    tid = next(iter(p.tk.tracks))
    p.tk.mark(tid, TrackState.IN_BOX, (450.0, 150.0, 0.0), 36.5)
    e = p.box_expects(35.5)[0]
    assert (e.x, e.y, e.z) == (450.0, 150.0, 1.0)                                 # z = 작업대 기준 바닥
    p.set_box_pose(tid, 470.0, 155.0, 0.2)
    tr = p.tk.tracks[tid]
    assert tr.state == TrackState.IN_BOX and abs(tr.s[0] - 470) < 1e-9 and tr.z == 36.5


def test_virtual_box_diff_catches_long_item_rotation():
    long = Expect("t5", "OREO", 400.0, 100.0, 0.0, 1.0, (220.0, 52.0, 50.0))
    d = box_diff(long, (400.0, 100.0, math.radians(8), 1.0))                       # 중심 그대로, 8° 돌아감
    assert d["dxy"] == 0 and 15 < d["corner"] < 17 and len(d["plan_box"]) == 4    # 끝이 110·sin8° ≈ 15 mm 움직임
    v = run(frames([det(long, 20, dyaw=math.radians(8))]), (long,))
    assert v.status == "shift" and 25 < v.items["t5"]["corner"] < 40           # 중심 20 mm + 회전 → 꼭짓점 ~29 mm


def test_new_order_clears_box_tracks():
    from packing_looping.adapters import TrackerPerception
    from packing_looping.world.track import TrackState
    p = TrackerPerception((400.0, 720.0, -330.0, 0.0))
    for k in range(5):
        p.feed(k * 0.1, [Detection(500.0, -100.0, 0.0, 1.0, "cup", 0.9, (60.0, 50.0, 40.0)),
                         Detection(600.0, -200.0, 0.0, 1.0, "pie", 0.9, (60.0, 50.0, 40.0))])
    a, b = list(p.tk.tracks)
    p.tk.mark(a, TrackState.IN_BOX, (450.0, 150.0, 0.0), 36.0)
    p.tk.mark(b, TrackState.STASHED)
    p.new_order()
    assert a not in p.tk.tracks and p.tk.tracks[b].state not in (TrackState.STASHED, TrackState.IN_BOX)


def test_in_box_target_uses_absolute_floor():
    from packing_looping.adapters import TrackerPerception
    from packing_looping.world.track import TrackState
    p = TrackerPerception((400.0, 720.0, -330.0, 0.0))
    for k in range(5):
        p.feed(k * 0.1, [Detection(500.0, -100.0, 0.0, 1.0, "cup", 0.9, (60.0, 50.0, 40.0))])
    tid = next(iter(p.tk.tracks))
    p.tk.mark(tid, TrackState.IN_BOX, (450.0, 150.0, 0.0), 36.0)                  # 놓을 때: BASE 절대 바닥
    tg = p.target(tid, 34.5)
    assert abs(tg[2] - 76.0) < 1e-6 and abs(tg[4] - 1.5) < 1e-6                    # 윗면 = 36 + 40 (작업대를 두 번 더하지 않음)
