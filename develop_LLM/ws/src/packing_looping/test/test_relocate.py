"""잡으러 가다 잃으면 다시 찾기 (2026-12-02 설계 · docs/2026-12-02-다시찾기-설계.md).

  - '없음' 판정: 트랙 없음 · 존재 확률 < 0.5 가 1 s 이어질 때만 (순간 흔들림 무시). 하강 중 · 든 채는 판정 안 함
  - 다시 찾기 사다리: 바로 위 → 작업대 전체 → 가장자리 (+ 다른 손목 시점). 찾으면 다시 잡으러 감 (다른 트랙이면 바꿔 잡음)
  - 지휘: TARGET_LOST · 집기 중단(TARGET_GONE · PRECHECK_* · TRANSIT_TIMEOUT) → 바로 위부터, 운반 중 놓침 → 작업대 전체부터
"""
from packing_looping.adapters import TrackerPerception
from packing_looping.bus import InProcBus
from packing_looping.conductor import RELOCATE_WHYS, Conductor, ConductorConfig
from packing_looping.contracts import Ev, Event, Mode, Outcome, Plan, PlanStep, Scene, Stage, Track, Verdict
from packing_looping.fakes import FakeMotion, FakePerception, FakePlanner, FakeVerifier, FakeWorld
from packing_looping.judge import Judge, JudgeCtx
from packing_looping.monitor import Monitor
from packing_looping.planning.plan import Skill
from packing_looping.system import PickCheckConfig, System, SystemConfig
from packing_looping.world.track import Detection, Tracker, TrackState, Vis
from packing_looping.workers import PickCheckWorker

STEP = PlanStep("cup#1", "t1", "pick_place", (500.0, 0.0, 0.0), (100.0, 0.0, 0.0),
                skills=(Skill("pick", "cup#1", {"track": "t1"}), Skill("place", "cup#1", {})))
STEP2 = PlanStep("cup#2", "t2", "pick_place", (500.0, 80.0, 0.0), (100.0, 100.0, 0.0),
                 skills=(Skill("pick", "cup#2", {"track": "t2"}), Skill("place", "cup#2", {})))
CTX = JudgeCtx(stage=Stage.EXECUTE, step=STEP)


def seen(t, conf=1.0):
    return Scene(t, (Track("t1", "cup", (100.0, 0.0, 0.0), conf=conf, t=t),))


# ------------------------------------------------------------------ 1. '없음' 판정
def test_target_lost_needs_one_second():
    j = Judge()
    assert j.step(Scene(0.0, ()), 0.0, CTX).mode == Mode.CONTINUE
    assert j.step(Scene(0.9, ()), 0.9, CTX).mode == Mode.CONTINUE
    v = j.step(Scene(1.0, ()), 1.0, CTX)
    assert v.code == "TARGET_LOST" and v.mode == Mode.PAUSE_AND_OBSERVE


def test_brief_dropout_resets_timer():
    j = Judge()
    j.step(Scene(0.0, ()), 0.0, CTX)
    assert j.step(Scene(0.6, ()), 0.6, CTX).mode == Mode.CONTINUE
    assert j.step(seen(0.7), 0.7, CTX).mode == Mode.CONTINUE
    j.step(Scene(0.8, ()), 0.8, CTX)
    assert j.step(Scene(1.4, ()), 1.4, CTX).mode == Mode.CONTINUE             # 다시 0.6 s 만


def test_low_confidence_below_half_is_lost_but_above_is_not():
    j = Judge()
    j.step(seen(0.0, 0.4), 0.0, CTX)
    assert j.step(seen(1.0, 0.4), 1.0, CTX).code == "TARGET_LOST"
    j2 = Judge()
    j2.step(seen(0.0, 0.55), 0.0, CTX)
    assert j2.step(seen(1.5, 0.55), 1.5, CTX).mode == Mode.CONTINUE          # 예전 '추정 불확실'(0.6) 로 멈추지 않음


def test_descending_and_held_never_report_lost():
    from dataclasses import replace
    for ctx in (replace(CTX, descending=True), replace(CTX, held=True)):
        j = Judge()
        j.step(Scene(0.0, ()), 0.0, ctx)
        assert j.step(Scene(2.0, ()), 2.0, ctx).mode == Mode.CONTINUE


# ------------------------------------------------------------------ 2. 하강 알림 → 감시
class LatestNone:
    def latest(self, now):
        return None


def test_monitor_sets_descending_and_clears_on_next_exec_and_stage():
    bus = InProcBus()
    m = Monitor(bus, LatestNone(), Judge(), lambda: 0.0)
    bus.publish(Ev.EXEC_STEP, Event(Ev.EXEC_STEP, 0.0, "o1", 1, STEP))
    bus.publish(Ev.DESCENDING, Event(Ev.DESCENDING, 0.0, "o1", 1, {"step": STEP}))
    assert m.ctx.descending is True
    bus.publish(Ev.EXEC_STEP, Event(Ev.EXEC_STEP, 0.0, "o1", 1, STEP2))
    assert m.ctx.descending is False
    bus.publish(Ev.DESCENDING, Event(Ev.DESCENDING, 0.0, "o1", 1, {"step": STEP2}))
    bus.publish(Ev.STAGE, Event(Ev.STAGE, 0.0, "o1", 1, {"to": "PAUSED"}))
    assert m.ctx.descending is False


# ------------------------------------------------------------------ 4. 사다리 (확인 작업자)
class Perc:
    def __init__(self, found_after_rung=None, edge=None):
        self.found_after_rung, self.edge, self.calls = found_after_rung, edge or [], []
        self.relocates = []

    def pick_status(self, tid, pick_xyz, since, frames_since, recheck, cfg):
        self.calls.append((since, recheck))
        return "suspect", "트랙 잃음", (100.0, 0.0), None

    def relocate(self, product, since, avoid, cfg):
        self.relocates.append((product, set(avoid)))
        return self.found_after_rung

    def edge_candidates(self, need, since):
        return list(self.edge)


class Mot:
    def __init__(self, home=True):
        self.moves = []
        if not home:
            self.look_home = None

    def look_at(self, xy, k, done):
        self.moves.append(("look", tuple(xy), k))
        done(True, "도착")

    def look_home(self, done):
        self.moves.append(("home",))
        done(True, "도착")

    def cancel_look(self, why):
        pass


def _worker(perc, mot, cfg=None):
    bus, now, got = InProcBus(), [10.0], []
    w = PickCheckWorker(bus, perc, mot, lambda: now[0], cfg or PickCheckConfig())
    for k in (Ev.CHECK_OK, Ev.CHECK_FAIL):
        bus.subscribe(k, lambda ev: got.append((ev.kind, ev.data)))
    return bus, now, got, w


def _lost_req(bus, start=0, avoid=()):
    bus.publish(Ev.CHECK_REQ, Event(Ev.CHECK_REQ, 10.0, "o1", 1,
                                    {"step": STEP, "product": "cup", "lost": "TARGET_LOST", "start": start,
                                     "avoid": list(avoid)}))


def test_ladder_order_above_then_home_then_edge():
    perc, mot = Perc(edge=[("cup", 700.0, -200.0)]), Mot()
    bus, now, got, w = _worker(perc, mot)
    _lost_req(bus)
    assert mot.moves == [("look", (100.0, 0.0), 0), ("home",), ("look", (700.0, -200.0), 0)]
    assert got[-1][0] == Ev.CHECK_FAIL


def test_found_at_home_rung_switches_track():
    perc, mot = Perc(found_after_rung=("T9", (300.0, 0.0, 0.0))), Mot()
    bus, now, got, w = _worker(perc, mot)
    _lost_req(bus, avoid=["t2"])
    assert mot.moves == [("look", (100.0, 0.0), 0), ("home",)]             # 바로 위에서는 relocate 안 씀
    assert got[-1][0] == Ev.CHECK_OK and got[-1][1]["track_id"] == "T9" and got[-1][1]["xyz"] == (300.0, 0.0, 0.0)
    assert perc.relocates[-1] == ("cup", {"t2"})


def test_dropped_request_starts_at_home_rung():
    perc, mot = Perc(), Mot()
    bus, now, got, w = _worker(perc, mot)
    _lost_req(bus, start=1)
    assert mot.moves[0] == ("home",)


def test_lost_request_ignores_observations_before_stop():
    perc, mot = Perc(), Mot()
    bus, now, got, w = _worker(perc, mot)
    _lost_req(bus)
    assert perc.calls[0] == (10.0, True)                                  # since = 요청 시각, 위치 변화 안 따짐


def test_no_edge_candidate_uses_alt_view_within_item_limit():
    perc, mot = Perc(), Mot()
    bus, now, got, w = _worker(perc, mot, PickCheckConfig(max_looks_item=3))
    _lost_req(bus)
    assert mot.moves == [("look", (100.0, 0.0), 0), ("home",), ("look", (100.0, 0.0), 1)]
    assert got[-1][0] == Ev.CHECK_FAIL and "다 씀" in got[-1][1]["why"]


def test_relocate_skips_avoid_old_and_held_tracks():
    tk = Tracker()
    perc = TrackerPerception((300.0, 700.0, -300.0, 300.0), tk)
    tk.step(0.0, [Detection(400.0, y, 0.0, 0.0, "cup", 0.9, (60.0, 50.0, 40.0)) for y in (-200.0, 0.0, 200.0)],
            lambda tr: Vis.VISIBLE)
    ids = sorted(tk.tracks, key=lambda t: tk.tracks[t].s[1])
    for tid, (state, t_meas) in zip(ids, ((TrackState.VISIBLE, 5.0), (TrackState.VISIBLE, 1.0),
                                          (TrackState.VISIBLE, 6.0))):
        tr = tk.tracks[tid]
        tr.state, tr.t_meas, tr.p = state, t_meas, 0.95
    got = perc.relocate("cup", 2.0, {ids[2]}, PickCheckConfig())
    assert got is not None and got[0] == ids[0]                          # ids[1] 오래됨 · ids[2] 다른 단계가 씀
    tk.tracks[ids[0]].state = TrackState.HELD
    assert perc.relocate("cup", 2.0, {ids[2]}, PickCheckConfig()) is None


# ------------------------------------------------------------------ 5. 지휘
def _cond(check_next=True):
    bus, log = InProcBus(), []
    c = Conductor(bus, lambda: 0.0, ConductorConfig(check_next=check_next))
    for k in (Ev.CHECK_REQ, Ev.STOP_MOTION, Ev.EXEC_STEP, Ev.SEARCH_LOCK, Ev.PERCEIVE_REQ):
        bus.subscribe(k, lambda ev: log.append(ev))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"cup": 2}}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    bus.publish(Ev.PLAN_READY, Event(Ev.PLAN_READY, 0.0, "o1", c.version, Plan("o1", c.version, "L", (STEP, STEP2))))
    bus.publish(Ev.CONFIRM, Event(Ev.CONFIRM, 0.0, "o1", c.version, None))
    if check_next:
        assert c.stage == Stage.CHECK_NEXT
        bus.publish(Ev.CHECK_OK, Event(Ev.CHECK_OK, 0.0, "o1", c.version, {"step": STEP, "why": "ok"}))
    assert c.stage == Stage.EXECUTE
    log.clear()
    return bus, c, log


def _send(bus, c, kind, data):
    bus.publish(kind, Event(kind, 0.0, "o1", c.version, data))


def test_target_lost_verdict_goes_to_relocate():
    bus, c, log = _cond()
    _send(bus, c, Ev.VERDICT, Verdict(Mode.PAUSE_AND_OBSERVE, "cup#1 없음 (트랙 없음)", "cup#1", code="TARGET_LOST"))
    kinds = [ev.kind for ev in log]
    assert kinds[:2] == [Ev.STOP_MOTION, Ev.CHECK_REQ] and c.stage == Stage.CHECK_NEXT
    d = log[1].data
    assert d["lost"] and d["start"] == 0 and d["product"] == "cup" and d["avoid"] == ["t2"]
    assert c._phase() == "relocate"


def test_pick_abort_reasons_go_to_relocate():
    for why in RELOCATE_WHYS:
        bus, c, log = _cond()
        _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, why))
        assert c.stage == Stage.CHECK_NEXT and log[-1].kind == Ev.CHECK_REQ and log[-1].data["start"] == 0, why


def test_dropped_unlocks_and_relocates_from_home():
    bus, c, log = _cond()
    _send(bus, c, Ev.GRASP_OK, {"step": STEP, "why": "ok"})
    assert c.held == "cup#1"
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "DROPPED"))
    locks = [ev.data["locked"] for ev in log if ev.kind == Ev.SEARCH_LOCK]
    assert locks[-1] is False and c.held is None
    assert log[-1].kind == Ev.CHECK_REQ and log[-1].data["start"] == 1


def test_late_step_done_after_stop_is_ignored():
    bus, c, log = _cond()
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "TARGET_GONE"))
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "ABORTED"))
    _send(bus, c, Ev.VERDICT, Verdict(Mode.PAUSE_AND_OBSERVE, "x", "cup#1", code="TARGET_LOST"))
    assert c.stage == Stage.CHECK_NEXT and sum(ev.kind == Ev.CHECK_REQ for ev in log) == 1


def test_held_target_lost_uses_old_path():
    bus, c, log = _cond()
    c.held = "cup#1"
    _send(bus, c, Ev.VERDICT, Verdict(Mode.PAUSE_AND_OBSERVE, "x", "cup#1", code="TARGET_LOST"))
    assert not any(ev.kind == Ev.CHECK_REQ for ev in log) and c.stage == Stage.REOBSERVE


def test_check_ok_with_track_id_rewrites_step_and_pick_skill():
    bus, c, log = _cond()
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "TARGET_GONE"))
    _send(bus, c, Ev.CHECK_OK, {"step": STEP, "why": "다시 찾음", "xyz": (300.0, 0.0, 0.0), "track_id": "T9"})
    ex = [ev for ev in log if ev.kind == Ev.EXEC_STEP][-1].data
    assert ex.track_id == "T9" and ex.pick_xyz == (300.0, 0.0, 0.0)
    assert ex.skills[0].data["track"] == "T9" and STEP.skills[0].data["track"] == "t1"   # 원본은 그대로
    assert c.plan.steps[0] == ex and c.plan.steps[0].target == STEP.target          # 놓을 자리 그대로


def test_without_check_next_keeps_old_behavior():
    bus, c, log = _cond(check_next=False)
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "TARGET_GONE"))
    assert not any(ev.kind == Ev.CHECK_REQ for ev in log) and c.stage == Stage.REOBSERVE


def test_system_drop_relocates_and_finishes():
    """통합(가짜): 운반 중 놓침 → 작업대 전체부터 다시 찾기 → 다시 잡아 끝냄. 확인 요청 때 동작 단계는 비어 있음."""
    w = FakeWorld()
    w.add("t1", "cup", (100, 0, 0))
    m = FakeMotion(w)
    m.drop_once.add("cup#1")
    s = System(FakePerception(w), FakePlanner(), m, FakeVerifier(),
               SystemConfig(conductor=ConductorConfig(check_next=True)))
    busy_at_req = []
    s.bus.subscribe(Ev.CHECK_REQ, lambda ev: busy_at_req.append(m.cur is not None))
    s.order({"cup": 1})
    s.run(lambda x: x.conductor.stage == Stage.WAIT_CONFIRM, 3)
    s.send(Ev.CONFIRM)
    assert s.run(t_max=40) == Stage.DONE
    reqs = [ev.data for tp, ev in s.bus.log if tp == Ev.CHECK_REQ]
    assert any(d.get("lost") == "운반 중 놓침" and d.get("start") == 1 for d in reqs)
    assert not any(busy_at_req)


def test_wait_timeout_asks_human_without_relocating():
    bus, c, log = _cond()
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "WAIT_TIMEOUT"))
    assert c.stage == Stage.PAUSED and c._await_human
    assert not any(ev.kind == Ev.CHECK_REQ for ev in log)


def test_check_worker_defers_look_while_gripper_busy():
    perc, mot = Perc(), Mot()
    mot.busy = True
    mot.gripper_busy = lambda: mot.busy
    bus, now, got, w = _worker(perc, mot)
    _lost_req(bus)
    assert mot.moves == [] and got == []                          # 그리퍼가 끝날 때까지 이동 · 횟수 안 셈
    mot.busy = False
    w.tick()
    assert mot.moves[0] == ("look", (100.0, 0.0), 0)


# ------------------------------------------------------------------ 12-02 끝까지 집기: 내려간 뒤에는 자세 끊김만
def test_descending_ignores_stale_scene():
    """12-02 실물: 닫는 중 1 s 멈춤 → 관측 공백 → 잡은 오레오를 다시 엶. 내려간 뒤에는 카메라로 멈추지 않음."""
    from dataclasses import replace
    ctx = replace(CTX, descending=True, pose_age=0.02)
    j = Judge()
    assert j.step(None, 5.0, ctx).mode == Mode.CONTINUE
    assert j.step(Scene(0.0, ()), 5.0, ctx).mode == Mode.CONTINUE                 # 5 s 묵은 장면


def test_descending_pauses_when_pose_stale():
    from dataclasses import replace
    v = Judge().step(seen(5.0), 5.0, replace(CTX, descending=True, pose_age=1.5))
    assert v.mode == Mode.PAUSE_AND_OBSERVE and "로봇 자세 끊김" in v.reason


def test_not_descending_still_pauses_on_stale_scene():
    v = Judge().step(Scene(0.0, ()), 5.0, CTX)
    assert v.mode == Mode.PAUSE_AND_OBSERVE and v.reason == "관측 공백"


def test_monitor_fills_pose_age_from_callable():
    bus = InProcBus()
    m = Monitor(bus, LatestNone(), Judge(), lambda: 0.0)
    m.pose_age = lambda: 0.3
    m.tick()
    assert m.ctx.pose_age == 0.3
