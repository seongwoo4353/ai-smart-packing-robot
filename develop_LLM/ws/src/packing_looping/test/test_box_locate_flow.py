"""BOX_CHECK 일꾼이 상자를 먼저 찾음 (docs/2026-12-03-상자찾기-설계.md A · B, 계획 Task 6)."""
import math
from dataclasses import dataclass

import numpy as np
import pytest

from packing_looping.adapters import PackingPlanner, Product
from packing_looping.box_check import BoxCheckConfig, BoxFrame, Expect
from packing_looping.box_locate.frame import BoxPose, move_point, to_base
from packing_looping.box_locate.locator import BoxLocateConfig
from packing_looping.bus import InProcBus
from packing_looping.contracts import Ev, Event, Scene, Track
from packing_looping.planning.bin_packing import Box
from packing_looping.workers import BoxCheckWorker
from packing_looping.world.track import Detection
from test_box_locator import SEED, make_cloud

ORIGIN = (333.65, 74.22, 35.5)
CFG = BoxLocateConfig(enabled=True)
SAFETY = {"x_mm": [250.0, 720.0], "y_mm": [-330.0, 330.0], "reach_max_mm": 730.0, "reach_min_mm": 200.0}


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


@dataclass
class PF:                                   # 깊이 프레임 대신: 점을 바로 들고 있음
    t: float
    speed: float
    points: np.ndarray


class Perc:
    def __init__(self, cloud, expects=(), dets_shift=(0.0, 0.0)):
        self.cloud, self.expects, self.intr = cloud, list(expects), object()
        self.moved, self.set, self.shift = [], [], dets_shift
        self.truth = list(expects)              # 상자 안 검출 (시험이 바꿈)

    def depth_frames_since(self, since):
        return [PF(since + 0.1 * k, 0.0, self.cloud) for k in range(3)]

    def box_frames_since(self, since, v):
        ds = tuple(Detection(e.x, e.y, e.yaw, e.z, e.product, 0.9, e.dims) for e in self.truth)
        return [BoxFrame(since + 0.1 * k, 0.0, ds, None) for k in range(3)]

    def box_expects(self, table_z):
        return list(self.expects)

    def move_in_box(self, a, b):
        self.moved.append((a, b))
        self.expects = [Expect(e.tid, e.product, *move_point(a, b, e.x, e.y, e.yaw), e.z, e.dims) for e in self.expects]
        return len(self.expects)

    def set_box_pose(self, tid, x, y, yaw):
        self.set.append((tid, x, y, yaw))


class Mot:
    table_z = 34.5

    def __init__(self):
        self.looks = []

    def look_at(self, xy, k, done):
        self.looks.append((tuple(round(v) for v in xy), k))
        done(True, "도착")

    def cancel_look(self, why):
        pass


def planner():
    pl = PackingPlanner({"cup": Product((60.0, 50.0, 40.0), 100.0)}, [Box("B003", (340.0, 245.0, 100.0))],
                        {"B003": ORIGIN})
    scene = Scene(0.0, (Track("t1", "cup", (550.0, -150.0, 0.0), conf=1.0),
                        Track("t2", "cup", (550.0, -50.0, 0.0), conf=1.0)))
    pl.adopt(pl.plan("o1", 1, [("cup#1", "cup"), ("cup#2", "cup")], [], scene))
    return pl


def run(perc, mode="place", pl=None, remaining=("cup#2",)):
    clk, mot = Clock(), Mot()
    pl = pl or planner()
    bus, got = InProcBus(), []
    w = BoxCheckWorker(bus, perc, mot, clk, BoxCheckConfig(), locate_cfg=CFG, planner=pl, safety=SAFETY,
                       seed_boxes=SEED, points_fn=lambda f, roi: f.points)
    bus.subscribe(Ev.BOX_RESULT, lambda ev: got.append(ev.data))
    bus.subscribe(Ev.CHECK_NOTE, lambda ev: None)
    bus.publish(Ev.BOX_CHECK_REQ, Event(Ev.BOX_CHECK_REQ, 0.0, "o1", 1,
                                        {"item": "cup#1", "mode": mode, "remaining": list(remaining)}))
    for k in range(12):
        if got:
            break
        clk.t += 1.0
        w.tick()
    assert got, "응답 없음"
    return got[-1], pl, mot


def placed_cup(pose, xb=60.0, yb=40.0):
    x, y = to_base(pose, xb, yb)
    return Expect("t1", "cup", x, y, pose.yaw, 1.0, (60.0, 50.0, 40.0))


def test_start_ok_sets_pose():
    true = BoxPose(321.0, 66.0, math.radians(-1.8))
    r, pl, mot = run(Perc(make_cloud(pose=true)), mode="start")
    assert r["status"] == "ok" and r["box"]["decision"] == "follow"
    bp = pl.box_pose()
    assert math.hypot(bp.x - 321.0, bp.y - 66.0) < 2.0
    assert len(mot.looks) == 2                                     # 대각선 두 꼭짓점


def test_start_wrong_box():
    r, pl, _ = run(Perc(make_cloud(pose=BoxPose(*ORIGIN[:2], 0.0), inner=(260.0, 170.0))), mode="start")
    assert r["status"] == "box" and r["box"]["decision"] == "wrong_box" and "B002" in r["box"]["why"]
    assert pl.box_pose().x == pytest.approx(ORIGIN[0])


def test_place_follow_moves_tracks_and_items_ok():
    old = BoxPose(*ORIGIN[:2], 0.0)
    true = BoxPose(ORIGIN[0] - 14.0, ORIGIN[1], 0.0)
    cup = placed_cup(old)
    perc = Perc(make_cloud(pose=true, items=[(30.0, 90.0, 15.0, 65.0, 75.5)]), [cup])
    perc.truth = [placed_cup(true)]
    r, pl, _ = run(perc)
    assert r["box"]["decision"] == "follow" and r["status"] == "ok"
    assert perc.moved and pl.box_pose().x == pytest.approx(true.x, abs=2.0)
    assert r["items"]["t1"]["meas_in_box"][:2] == pytest.approx([60.0, 40.0], abs=3.0)


def test_place_same_under_threshold():
    old = BoxPose(*ORIGIN[:2], 0.0)
    perc = Perc(make_cloud(pose=BoxPose(ORIGIN[0] - 6.0, ORIGIN[1], 0.0)), [placed_cup(old)])
    perc.truth = [placed_cup(old)]
    r, pl, _ = run(perc)
    assert r["box"]["decision"] == "same" and not perc.moved and pl.box_pose().x == pytest.approx(ORIGIN[0])


def test_place_too_far():
    old = BoxPose(*ORIGIN[:2], 0.0)
    perc = Perc(make_cloud(pose=BoxPose(ORIGIN[0] - 75.0, ORIGIN[1], 0.0)), [placed_cup(old)])
    r, pl, _ = run(perc)
    assert r["status"] == "box" and r["box"]["decision"] in ("too_far", "not_found")


def test_place_out_of_reach():
    old = BoxPose(*ORIGIN[:2], 0.0)
    true = BoxPose(ORIGIN[0], ORIGIN[1] + 45.0, 0.0)
    perc = Perc(make_cloud(pose=true), [placed_cup(old)])
    perc.truth = [placed_cup(true)]
    pl = planner()
    far = max(pl.cur.placements, key=lambda i: pl.cur.slot_in_box(i)[1])
    pl.cur.placements[far] = pl.cur.placements[far].__class__(**{**pl.cur.placements[far].__dict__,
                                                                 "pos_mm": (200.0, 190.0, 0.0)})
    r, _, _ = run(perc, pl=pl, remaining=(far,))
    assert r["status"] == "box" and r["box"]["decision"] == "out_of_reach"


def test_disabled_is_old_behavior():
    from test_box_flow import Mot as OldMot, Perc as OldPerc, _frames
    clk, mot = Clock(), OldMot()
    bus, got = InProcBus(), []
    w = BoxCheckWorker(bus, OldPerc(_frames()), mot, clk, BoxCheckConfig(), locate_cfg=BoxLocateConfig(enabled=False),
                       planner=planner())
    bus.subscribe(Ev.BOX_RESULT, lambda ev: got.append(ev.data))
    bus.subscribe(Ev.CHECK_NOTE, lambda ev: None)
    bus.publish(Ev.BOX_CHECK_REQ, Event(Ev.BOX_CHECK_REQ, 0.0, "o1", 1, {"item": "cup#1"}))
    clk.t = 2.0
    w.tick()
    assert got[-1]["status"] == "ok" and "box" not in got[-1] and mot.looks == [((500, 40), 0)]


def test_applied_flag():
    true = BoxPose(321.0, 66.0, math.radians(-1.8))
    r, _, _ = run(Perc(make_cloud(pose=true)), mode="start")
    assert r["box"]["applied"] is True
    old = BoxPose(*ORIGIN[:2], 0.0)
    perc = Perc(make_cloud(pose=BoxPose(ORIGIN[0] - 6.0, ORIGIN[1], 0.0)), [placed_cup(old)])
    perc.truth = [placed_cup(old)]
    r, _, _ = run(perc)
    assert r["box"]["applied"] is False
