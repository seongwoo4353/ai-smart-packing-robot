"""내려놓기 직전 확인에서 상자 찾기 (든 채, 계획 Task 10)."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from packing_looping.adapters import SkillMotion
from packing_looping.box_locate.frame import BoxPose, to_base
from packing_looping.box_locate.locator import BoxLocateConfig
from packing_looping.fakes import KinSim
from test_box_locate_flow import ORIGIN, SAFETY, Perc, placed_cup, planner
from test_box_locator import make_cloud

OLD = BoxPose(*ORIGIN[:2], 0.0)


def motion(perc, suspect=False, tip_box=(170.0, 120.0)):
    pl = planner()
    m = SkillMotion(KinSim({}), 34.5, pl, perc)
    m.locate_cfg = BoxLocateConfig(enabled=True)
    m.safety = SAFETY
    m.points_fn = lambda f, roi: f.points
    m.box_suspect = suspect
    x, y = to_base(OLD, *tip_box)
    m.out = SimpleNamespace(tcp=lambda: np.array([x, y, 260.0]))
    item = next(iter(pl.cur.placements))
    return m, pl, item


def hover(m, item):
    return m._hover(item, 0.0, False)


def test_hover_follow_returns_shift_and_moves_pose():
    true = BoxPose(ORIGIN[0] - 15.0, ORIGIN[1], 0.0)
    perc = Perc(make_cloud(pose=true), [placed_cup(OLD)])
    m, pl, item = motion(perc)
    st, why = hover(m, item)[:2]
    assert st == "shift" and "따라감" in why and pl.box_pose().x == pytest.approx(true.x, abs=2.0) and perc.moved


def test_hover_held_points_excluded():
    true = BoxPose(ORIGIN[0] - 15.0, ORIGIN[1], 0.0)
    cloud = make_cloud(pose=true)
    held = make_cloud(pose=OLD, inner=(1.0, 1.0))[:0]
    xs, ys = np.meshgrid(np.arange(0.0, 60.0, 2.0), np.arange(20.0, 225.0, 2.0))   # 든 물건 (벽보다 높음), x0 벽 쪽
    bx, by = to_base(OLD, xs.ravel(), ys.ravel())
    held = np.column_stack([bx, by, np.full(bx.shape, 200.0)])
    perc = Perc(np.vstack([cloud, held]), [placed_cup(OLD, 200.0, 40.0)])
    m, pl, item = motion(perc, tip_box=(30.0, 122.0))
    pl.cur.placements[item] = pl.cur.placements[item].__class__(**{**pl.cur.placements[item].__dict__,
                                                                   "size_mm": (60.0, 205.0, 40.0)})
    st, why = hover(m, item)[:2]
    assert st == "shift" and pl.box_pose().x == pytest.approx(true.x, abs=2.0)


def test_hover_not_found_falls_back():
    perc = Perc(np.zeros((0, 3)), [placed_cup(OLD)])
    m, pl, item = motion(perc)
    r = hover(m, item)
    assert r[0] == "ok" and pl.box_pose().x == pytest.approx(ORIGIN[0])


def test_hover_not_found_after_suspect_is_bad():
    perc = Perc(np.zeros((0, 3)), [placed_cup(OLD)])
    m, pl, item = motion(perc, suspect=True)
    r = hover(m, item)
    assert r[0] == "bad" and "못 찾음" in r[1] and m.box_suspect is False


def test_hover_too_far_bad():
    perc = Perc(make_cloud(pose=BoxPose(ORIGIN[0] - 70.0, ORIGIN[1], 0.0)), [placed_cup(OLD)])
    m, pl, item = motion(perc)
    assert hover(m, item)[0] == "bad"


def test_motion_worker_notes_box_suspect():
    from packing_looping.bus import InProcBus
    from packing_looping.contracts import Ev, Event, Mode, Verdict
    from packing_looping.workers import MotionWorker
    seen = []
    port = SimpleNamespace(note_box_suspect=lambda: seen.append(1))
    bus = InProcBus()
    MotionWorker(bus, port, lambda: 0.0, None, 0.5)
    bus.publish(Ev.VERDICT, Event(Ev.VERDICT, 0.0, "o1", 1, Verdict(Mode.REPLAN, "x", "a", code="BOX_SUSPECT")))
    bus.publish(Ev.VERDICT, Event(Ev.VERDICT, 0.0, "o1", 1, Verdict(Mode.REPLAN, "y", "a")))
    assert seen == [1]
