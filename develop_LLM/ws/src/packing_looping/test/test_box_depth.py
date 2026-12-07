"""상자 찾기용 깊이 프레임 · 상자 안 트랙 강체 이동 (docs/2026-12-03-상자찾기-계획.md Task 5)."""
import math

import numpy as np
import pytest

from packing_looping.adapters import TrackerPerception
from packing_looping.box_locate.depth import DepthFrame, depth_points
from packing_looping.box_locate.frame import BoxPose, to_base, to_box
from packing_looping.world.camera import Intrinsics, look_down
from packing_looping.world.track import Detection, Tracker, TrackState, Vis

INTR = Intrinsics(600.0, 600.0, 320.0, 240.0, 640, 480)


def test_depth_points_flat_plane():
    T = look_down(500.0, 0.0, 300.0)
    f = DepthFrame(1.0, 0.0, np.full((480, 640), 265.5), T, INTR)
    pts = depth_points(f, (450.0, 550.0, -50.0, 50.0))
    assert len(pts) > 100
    assert np.allclose(pts[:, 2], 34.5, atol=0.5)
    assert pts[:, 0].min() >= 450 and pts[:, 0].max() <= 550 and pts[:, 1].min() >= -50 and pts[:, 1].max() <= 50


def test_zero_depth_dropped():
    d = np.full((480, 640), 265.5)
    d[:, :320] = 0.0
    d[:, 320:400] = np.nan
    pts = depth_points(DepthFrame(1.0, 0.0, d, look_down(500.0, 0.0, 300.0), INTR), (0.0, 1000.0, -500.0, 500.0))
    assert len(pts) > 0 and np.isfinite(pts).all() and np.allclose(pts[:, 2], 34.5, atol=0.5)


def test_add_depth_only_when_still():
    perc = TrackerPerception((0, 1000, -500, 500), Tracker())
    T = look_down(500.0, 0.0, 300.0)
    perc.add_depth(DepthFrame(1.0, 5.0, np.zeros((4, 4)), T, INTR))
    perc.add_depth(DepthFrame(2.0, 500.0, np.zeros((4, 4)), T, INTR))
    assert [f.t for f in perc.depth_frames_since(0.0)] == [1.0]
    assert perc.depth_frames_since(1.5) == []


def test_move_in_box_moves_only_in_box_tracks():
    tk = Tracker()
    for k in range(3):
        tk.step(0.1 * k, [Detection(500.0, 0.0, 0.0, 0.0, "A", 0.9, (60.0, 50.0, 40.0)),
                          Detection(300.0, -200.0, 0.0, 0.0, "B", 0.9, (60.0, 50.0, 40.0))], lambda tr: Vis.VISIBLE)
    perc = TrackerPerception((0, 1000, -500, 500), tk)
    a, b = BoxPose(400.0, -50.0, 0.0), BoxPose(390.0, -60.0, math.radians(-2.0))
    ta = next(t for t in tk.tracks.values() if t.product == "A")
    tb = next(t for t in tk.tracks.values() if t.product == "B")
    tk.mark(ta.id, TrackState.IN_BOX, (500.0, 0.0, 0.3), 40.0)
    bx0 = (float(tb.s[0]), float(tb.s[1]))
    assert perc.move_in_box(a, b) == 1
    assert to_box(b, ta.s[0], ta.s[1]) == pytest.approx((100.0, 50.0))
    assert ta.s[2] == pytest.approx(0.3 - math.radians(2.0)) and ta.z == pytest.approx(40.0)
    assert (float(tb.s[0]), float(tb.s[1])) == bx0


def test_depth_points_apply_z_correction():
    """12-03 실물: 물건 인식은 vision.z_correction_mm (+31) 을 더하는데 상자 찾기는 안 더해 벽 윗면이 31 mm 낮게 잡힘
    → 벽 높이 기준 (윗면 − 15) 아래 → '잡힌 변: 없음'."""
    f = DepthFrame(1.0, 0.0, np.full((480, 640), 265.5), look_down(500.0, 0.0, 300.0), INTR, z_add_mm=31.0)
    pts = depth_points(f, (450.0, 550.0, -50.0, 50.0))
    assert np.allclose(pts[:, 2], 34.5 + 31.0, atol=0.5)


def test_feed_observation_carries_z_correction_to_depth_frame():
    from packing_looping.ros.observe import Observation, feed_observation

    class P:
        tk = Tracker()
        frames = []

        def feed(self, *a):
            pass

        def add_depth(self, f):
            self.frames.append(f)
    ob = Observation(t_cap=1.0, t_recv=1.0, frame_id=1, dt_cd_s=0.0, posx=[500, 0, 300, 0, 180, 0])
    ob.quality, ob.cam_v_mm_s = "good", 0.0
    ob.depth, ob.T_base_cam, ob.z_add_mm = np.full((480, 640), 265.5), look_down(500.0, 0.0, 300.0), 31.0
    p = P()
    feed_observation(p, ob, INTR, 34.5, 1.0)
    assert p.frames and p.frames[0].z_add_mm == 31.0
