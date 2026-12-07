"""지휘 — 빈 상자 확인 · 상자 결정 처리 · placed 의 상자 좌표 (계획 Task 7)."""
from dataclasses import replace

from packing_looping.bus import InProcBus
from packing_looping.conductor import Conductor, ConductorConfig
from packing_looping.contracts import Ev, Event, Mode, Outcome, Plan, PlanStep, Stage, Verdict

STEP = PlanStep("cup#1", "t1", "pick_place", (500.0, 0.0, 0.0), (100.0, 0.0, 0.0), in_box=(60.0, 40.0, 0.0))
STEP2 = PlanStep("cup#2", "t2", "pick_place", (500.0, 80.0, 0.0), (100.0, 100.0, 0.0), in_box=(60.0, 120.0, 0.0))
KINDS = (Ev.BOX_CHECK_REQ, Ev.STOP_MOTION, Ev.EXEC_STEP, Ev.PLAN_REQ, Ev.PERCEIVE_REQ, Ev.VERIFY_REQ, Ev.RELEASE_HELD)


def _cond(start=True, confirm=True):
    bus, log = InProcBus(), []
    c = Conductor(bus, lambda: 0.0, ConductorConfig(box_check=True, box_locate_start=start))
    for k in KINDS:
        bus.subscribe(k, lambda ev: log.append(ev))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"cup": 2}}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    bus.publish(Ev.PLAN_READY, Event(Ev.PLAN_READY, 0.0, "o1", c.version, Plan("o1", c.version, "B003", (STEP, STEP2))))
    log.clear()
    if confirm:
        bus.publish(Ev.CONFIRM, Event(Ev.CONFIRM, 0.0, "o1", c.version, None))
    return bus, c, log


def _send(bus, c, kind, data):
    bus.publish(kind, Event(kind, 0.0, "o1", c.version, data))


def _box(decision, **kw):
    return {"decision": decision, "from_pose": [333.6, 74.2, 0.0], "to_pose": [320.0, 66.0, -1.8],
            "delta": [-13.6, -8.2, 15.9, 1.8], "measured": {}, "box_id": "B003", "why": "x", **kw}


def _start_ok(bus, c):
    _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": "상자 찾음", "items": {}, "box": _box("same")})


def _place_first(bus, c):
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, True))
    _send(bus, c, Ev.VERIFY_OK, STEP)


def test_start_check_before_first_step():
    bus, c, log = _cond()
    kinds = [ev.kind for ev in log]
    assert c.stage == Stage.BOX_CHECK and kinds[0] == Ev.BOX_CHECK_REQ and Ev.EXEC_STEP not in kinds
    assert log[0].data["mode"] == "start"
    _start_ok(bus, c)
    assert c.stage == Stage.EXECUTE and log[-1].kind == Ev.EXEC_STEP and log[-1].data == STEP


def test_start_off_goes_straight():
    bus, c, log = _cond(start=False)
    assert c.stage == Stage.EXECUTE and log[-1].data == STEP


def test_box_status_asks_human_and_rechecks_on_resume():
    bus, c, log = _cond()
    whys = []
    bus.subscribe(Ev.STAGE, lambda ev: whys.append(ev.data["why"]))
    _send(bus, c, Ev.BOX_RESULT, {"status": "box", "why": "다름", "items": {}, "box": _box("wrong_box")})
    assert c.stage == Stage.PAUSED and c._await_human and "다른 상자" in whys[-1]
    log.clear()
    _send(bus, c, Ev.RESUME, None)
    assert c.stage == Stage.BOX_CHECK and log[-1].kind == Ev.BOX_CHECK_REQ and log[-1].data["mode"] == "start"


def test_place_check_sends_remaining():
    bus, c, log = _cond()
    _start_ok(bus, c)
    _place_first(bus, c)
    req = log[-1]
    assert req.kind == Ev.BOX_CHECK_REQ and req.data["mode"] == "place" and req.data["remaining"] == ["cup#2"]


def test_follow_replans_then_checks_again():
    bus, c, log = _cond()
    _start_ok(bus, c)
    _place_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": "그대로", "items": {}, "box": _box("follow")})
    assert c.stage == Stage.REOBSERVE and log[-1].kind == Ev.PERCEIVE_REQ
    _send(bus, c, Ev.SCENE_READY, None)
    assert c.stage == Stage.REPLAN
    log.clear()
    _send(bus, c, Ev.PLAN_READY, Plan("o1", c.version, "B003", (STEP2,), (STEP,)))
    assert c.stage == Stage.BOX_CHECK and log[-1].kind == Ev.BOX_CHECK_REQ and log[-1].data["mode"] == "place"
    _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": "그대로", "items": {}, "box": _box("same")})
    assert c.stage == Stage.EXECUTE and log[-1].data == STEP2


def test_shift_updates_placed_in_box():
    bus, c, log = _cond()
    _start_ok(bus, c)
    _place_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "shift", "why": "밀림", "box": _box("same"),
                                  "items": {"t1": {"status": "shift", "meas": (520.0, 10.0, 0.1, 1.0),
                                                   "meas_in_box": [80.0, 50.0, 0.1]}}})
    assert c.placed["cup#1"].in_box == (80.0, 50.0, 0.1)


def test_box_suspect_empty_hand_goes_box_check():
    bus, c, log = _cond()
    _start_ok(bus, c)
    log.clear()
    _send(bus, c, Ev.VERDICT, Verdict(Mode.REPLAN, "상자 통째 이동 의심 (20 mm)", "cup#1", code="BOX_SUSPECT"))
    kinds = [ev.kind for ev in log]
    assert Ev.STOP_MOTION in kinds and c.stage == Stage.BOX_CHECK and log[-1].data["mode"] == "place"


def test_box_suspect_while_held_does_not_stop():
    bus, c, log = _cond()
    _start_ok(bus, c)
    _send(bus, c, Ev.GRASP_OK, {"step": STEP, "why": "ok"})
    assert c.held == "cup#1"
    log.clear()
    _send(bus, c, Ev.VERDICT, Verdict(Mode.REPLAN, "상자 통째 이동 의심 (20 mm)", "cup#2", code="BOX_SUSPECT"))
    kinds = [ev.kind for ev in log]
    assert Ev.STOP_MOTION not in kinds and Ev.RELEASE_HELD not in kinds and c.stage == Stage.EXECUTE
