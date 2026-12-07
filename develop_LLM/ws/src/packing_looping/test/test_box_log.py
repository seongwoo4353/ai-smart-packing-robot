"""상자 이동 기록 (docs/2026-12-03-상자찾기-설계.md E, 계획 Task 9)."""
import math

import pytest

from packing_looping.box_locate.frame import BoxPose
from packing_looping.box_locate.log import BoxEventLog

P0 = BoxPose(333.6, 74.2, 0.0)
P1 = BoxPose(321.0, 66.0, math.radians(-1.8))
P2 = BoxPose(311.0, 60.0, math.radians(-2.0))
FIELDS = {"event_id", "wall_time", "order_id", "run_id", "when", "step", "items_in_box", "from_pose", "to_pose",
          "delta", "decision", "measured", "items", "move_count", "why"}


def log():
    out = []
    lg = BoxEventLog(out.append, clock_wall=lambda: 1000.0)
    lg.start_order("o1", "2026-12-03_001")
    return lg, out


def rec(lg, decision, a, b, step=1):
    return lg.record(when="box_check", decision=decision, from_pose=a, to_pose=b, measured={"size": [340, 245]},
                     items={"t1": "ok"}, step=step, items_in_box=step, why="x")


def test_record_fields_and_delta():
    lg, out = log()
    d = rec(lg, "follow", P0, P1)
    assert FIELDS <= set(d) and out == [d]
    assert d["delta"][2] == pytest.approx(math.hypot(12.6, 8.2), abs=0.1) and d["move_count"] == 1
    assert d["from_pose"] == [333.6, 74.2, 0.0] and d["to_pose"] == [321.0, 66.0, -1.8]
    assert d["order_id"] == "o1" and d["run_id"] == "2026-12-03_001" and d["wall_time"] == 1000.0


def test_move_count_accumulates_and_chains():
    lg, out = log()
    a = rec(lg, "follow", P0, P1)
    b = rec(lg, "follow", P1, P2, 2)
    c = rec(lg, "same", P2, P2, 3)
    assert [a["move_count"], b["move_count"], c["move_count"]] == [1, 2, 2]
    assert b["from_pose"] == a["to_pose"]


def test_start_order_resets():
    lg, out = log()
    rec(lg, "follow", P0, P1)
    lg.start_order("o2")
    assert rec(lg, "same", P1, P1)["move_count"] == 0


def test_summary():
    lg, out = log()
    rec(lg, "follow", P0, P1)
    rec(lg, "follow", P1, P2)
    rec(lg, "not_found", P2, None)
    lg.note_refix()
    lg.note_human()
    s = lg.summary("done")
    assert s["when"] == "summary" and s["end"] == "done" and s["moves"] == 2 and s["not_found"] == 1
    assert s["total_mm"] == pytest.approx(math.hypot(12.6, 8.2) + math.hypot(10.0, 6.0), abs=0.2)
    assert s["first_pose"] == [333.6, 74.2, 0.0] and s["last_pose"] == [311.0, 60.0, -2.0]
    assert s["refixes"] == 1 and s["human_calls"] == 1 and out[-1] is s


def test_no_uri_keeps_running_and_memory():
    from packing_looping.ui.incident_db import IncidentDB
    db = IncidentDB(uri="", coll="LoopingBoxEvent", sync=True)
    db.put({"event_id": "e1", "decision": "follow"})
    st = db.status()
    assert st["ok"] is not True and st["collection"].endswith("LoopingBoxEvent") and db.unsaved[-1]["event_id"] == "e1"


def test_attach_counts_and_summary_on_finish():
    from packing_looping.box_locate.log import attach
    from packing_looping.bus import InProcBus
    from packing_looping.contracts import Ev, Event, PlanStep
    bus, docs = InProcBus(), []
    bus.subscribe(Ev.BOX_EVENT, lambda ev: docs.append(ev.data))
    lg = attach(bus, lambda: 0.0)
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o9", 0, {"items": {"cup": 1}, "run_id": "r1"}))
    assert lg.order_id == "o9" and lg.run_id == "r1"
    bus.publish(Ev.EXEC_STEP, Event(Ev.EXEC_STEP, 0.0, "o9", 1, PlanStep("cup#1", "t1", "pick_place", (0, 0, 0), refix=True)))
    bus.publish(Ev.STAGE, Event(Ev.STAGE, 0.0, "o9", 1, {"from": "BOX_CHECK", "to": "PAUSED", "needs_human": True}))
    bus.publish(Ev.STAGE, Event(Ev.STAGE, 0.0, "o9", 1, {"from": "PAUSED", "to": "PAUSED", "needs_human": True}))
    lg.record(when="box_check", decision="follow", from_pose=P0, to_pose=P1, measured={}, items={}, step=1,
              items_in_box=1, why="x")
    bus.publish(Ev.FINISHED, Event(Ev.FINISHED, 0.0, "o9", 1, {"stage": "DONE", "why": "끝"}))
    s = docs[-1]
    assert s["when"] == "summary" and s["end"] == "done" and s["refixes"] == 1 and s["human_calls"] == 1
    assert docs[0]["decision"] == "follow" and docs[0]["order_id"] == "o9"
