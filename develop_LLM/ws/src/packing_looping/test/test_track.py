"""S2 추적 시험: 밀림 · 사라짐 · 시야 밖 · 가려짐 · 새 물건 · 손에 듦 · 속도 잡음 · 찍은 순간 자세."""
import math

import numpy as np
import pytest

from packing_looping.world.pose_at import JointSample, cam_pose_at, q_at
from packing_looping.world.track import Detection, Tracker, TrackState, Vis, fov_visibility

ALL = lambda tr: Vis.VISIBLE          # noqa: E731
OUT = lambda tr: Vis.OUT              # noqa: E731
OCC = lambda tr: Vis.OCCLUDED         # noqa: E731


def det(x, y, yaw=0.0, product="OREO"):
    return Detection(x, y, yaw, 50.0, product)


def seeded(n=3):
    tk = Tracker()
    for k in range(n):
        tk.step(0.1 * k, [det(100, 0), det(300, 50, product="POCKY")], ALL)
    tk.arm()
    return tk


def by_product(tk, p):
    return next(t for t in tk.tracks.values() if t.product == p)


def test_static_objects_become_visible_and_tighten():
    tk = seeded(5)
    assert len(tk.tracks) == 2
    o = by_product(tk, "OREO")
    assert o.state == TrackState.VISIBLE and o.p > 0.9
    assert math.sqrt(o.P[0, 0]) < 4.0
    assert abs(o.s[0] - 100) < 1e-6


def test_small_push_gives_target_moved_and_pose_follows():
    tk = seeded()
    evs = []
    for k in range(6):
        evs += tk.step(1 + 0.1 * k, [det(115, -8), det(300, 50, product="POCKY")], ALL)
    o = by_product(tk, "OREO")
    assert any(e.kind == "TARGET_MOVED" and e.track == o.id for e in evs)
    assert abs(o.s[0] - 115) < 3 and abs(o.s[1] + 8) < 3
    assert len(tk.tracks) == 2                       # 새 트랙을 만들지 않음


def test_gone_when_visible_but_missing():
    tk = seeded()
    evs = []
    for k in range(15):
        evs += tk.step(1 + 0.1 * k, [det(300, 50, product="POCKY")], ALL)
    o = by_product(tk, "OREO")
    assert o.state == TrackState.LOST
    assert [e.kind for e in evs if e.track == o.id] == ["TRACK_LOST"]


def test_out_of_view_and_occluded_keep_existence():
    tk = seeded()
    o = by_product(tk, "OREO")
    p0 = o.p
    for k in range(20):
        tk.step(1 + 0.1 * k, [], OUT)
    assert o.state == TrackState.OUT_OF_VIEW and o.p == pytest.approx(p0)
    for k in range(20):
        tk.step(3 + 0.1 * k, [], OCC)
    assert o.state == TrackState.OCCLUDED and o.p == pytest.approx(p0)
    tk.step(5, [det(100, 0)], ALL)
    assert o.state == TrackState.VISIBLE


def test_new_object_event_only_after_arm():
    tk = seeded()
    assert all(t.born_armed is False for t in tk.tracks.values())
    evs = []
    for k in range(3):
        evs += tk.step(1 + 0.1 * k, [det(100, 0), det(300, 50, product="POCKY"), det(500, -100, product="CHOCO")], ALL)
    news = [e for e in evs if e.kind == "NEW_OBJECT"]
    assert len(news) == 1 and news[0].data["product"] == "CHOCO"


def test_single_false_detection_dies_quietly():
    tk = seeded()
    evs = tk.step(1.0, [det(100, 0), det(300, 50, product="POCKY"), det(700, 0, product="X")], ALL)
    for k in range(6):
        evs += tk.step(1.1 + 0.1 * k, [det(100, 0), det(300, 50, product="POCKY")], ALL)
    assert not [e for e in evs if e.kind in ("NEW_OBJECT", "TRACK_LOST")]
    x = next(t for t in tk.tracks.values() if t.product == "X")
    assert x.state == TrackState.LOST


def test_hungarian_keeps_identity_for_two_same_products():
    tk = Tracker()
    for k in range(3):
        tk.step(0.1 * k, [det(0, 0), det(40, 0)], ALL)
    a, b = sorted(tk.tracks.values(), key=lambda t: t.s[0])
    # 둘 다 오른쪽으로 15 mm. 탐욕 짝이면 a 가 b 자리를 먹을 수 있음
    tk.step(1.0, [det(55, 0), det(15, 0)], ALL)
    assert abs(a.s[0] - 15) < abs(a.s[0] - 55) and abs(b.s[0] - 55) < abs(b.s[0] - 15)


def test_product_mismatch_not_associated():
    tk = seeded()
    tk.step(1.0, [det(101, 1, product="POCKY"), det(300, 50, product="POCKY")], ALL)
    assert len(tk.tracks) == 3


def test_fast_camera_trusts_less():
    a, b = seeded(), seeded()
    a.step(1.0, [det(110, 0), det(300, 50, product="POCKY")], ALL, cam_speed=0.0)
    b.step(1.0, [det(110, 0), det(300, 50, product="POCKY")], ALL, cam_speed=300.0)
    assert by_product(a, "OREO").s[0] - 100 > by_product(b, "OREO").s[0] - 100 > 0


def test_held_and_boxed_tracks_ignore_misses():
    tk = seeded()
    o = by_product(tk, "OREO")
    tk.mark(o.id, TrackState.HELD)
    for k in range(20):
        tk.step(1 + 0.1 * k, [det(300, 50, product="POCKY")], ALL)
    assert o.state == TrackState.HELD
    tk.mark(o.id, TrackState.IN_BOX, pose=(600.0, 200.0, 0.0), z=10.0)
    for k in range(20):
        tk.step(3 + 0.1 * k, [det(300, 50, product="POCKY")], ALL)
    assert o.state == TrackState.IN_BOX and o.s[0] == 600.0


def test_update_delta_from_displacement():
    tk = seeded()
    o = by_product(tk, "OREO")
    tk.update_delta(o.id, (12.0, 0.0, 0.0), 1.0)
    assert 5 < o.s[0] - 100 <= 12


def test_yaw_wraps_for_box_symmetry():
    tk = Tracker()
    for k in range(3):
        tk.step(0.1 * k, [det(0, 0, yaw=math.radians(89))], ALL)
    tk.step(1.0, [det(0, 0, yaw=math.radians(-89))], ALL)       # 180° 대칭이면 2° 차이
    assert len(tk.tracks) == 1


def test_fov_visibility():
    tk = seeded()
    vis = fov_visibility((100, 0), 80)
    o, p = by_product(tk, "OREO"), by_product(tk, "POCKY")
    assert vis(o) == Vis.VISIBLE and vis(p) == Vis.OUT


def test_summary_is_short_json():
    s = seeded().summary()
    assert {"id", "product", "state", "xy_mm", "p"} <= set(s[0])


# ---------------------------------------------------------------- 찍은 순간 자세
def fk_x(q):
    """시험용 FK: 관절 0 = x 직선 이동 (mm)."""
    T = np.eye(4)
    T[0, 3] = q[0]
    return T


def hist():
    return [JointSample(0.00, np.array([0.0]), np.array([100.0])),
            JointSample(0.01, np.array([1.0]), np.array([100.0])),
            JointSample(0.02, np.array([2.0]), np.array([100.0]))]


def test_q_interpolates_and_extrapolates_with_qd():
    q, _, ex = q_at(hist(), 0.015)
    assert q[0] == pytest.approx(1.5) and ex == 0
    q, _, ex = q_at(hist(), 0.03)
    assert q[0] == pytest.approx(3.0) and ex == pytest.approx(0.01)
    with pytest.raises(ValueError):
        q_at(hist(), 0.2)


def test_cam_pose_uses_clock_offset_and_speed():
    Tfc = np.eye(4)
    Tfc[2, 3] = 50.0
    p = cam_pose_at(hist(), 0.025, fk_x, Tfc, clock_offset_s=0.01)
    assert p.T[0, 3] == pytest.approx(1.5) and p.T[2, 3] == pytest.approx(50.0)
    assert p.speed_mm_s == pytest.approx(100.0)
