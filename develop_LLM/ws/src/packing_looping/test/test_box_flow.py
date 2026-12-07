"""상자 확인 흐름 (docs/2026-12-02-상자확인-설계.md 1 · 2단계): 지휘 BOX_CHECK · 확인 일꾼 · place 의 HOVER_CHECK."""
from packing_looping.box_check import BoxCheckConfig, BoxFrame, Expect
from packing_looping.bus import InProcBus
from packing_looping.conductor import Conductor, ConductorConfig
from packing_looping.contracts import Ev, Event, Outcome, Plan, PlanStep, Stage
from packing_looping.motion.skills import SkillConfig, SkillExecutor
from packing_looping.planning.plan import Skill
from packing_looping.workers import BoxCheckWorker
from packing_looping.world.track import Detection
from test_skills import ITEMS, Kin, plan_for

STEP = PlanStep("cup#1", "t1", "pick_place", (500.0, 0.0, 0.0), (100.0, 0.0, 0.0))
STEP2 = PlanStep("cup#2", "t2", "pick_place", (500.0, 80.0, 0.0), (100.0, 100.0, 0.0))


# ------------------------------------------------------------------ 지휘
def _cond(**cfg):
    bus, log = InProcBus(), []
    c = Conductor(bus, lambda: 0.0, ConductorConfig(box_check=True, **cfg))
    for k in (Ev.BOX_CHECK_REQ, Ev.STOP_MOTION, Ev.EXEC_STEP, Ev.PLAN_REQ, Ev.PERCEIVE_REQ, Ev.VERIFY_REQ):
        bus.subscribe(k, lambda ev: log.append(ev))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"cup": 2}}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    bus.publish(Ev.PLAN_READY, Event(Ev.PLAN_READY, 0.0, "o1", c.version, Plan("o1", c.version, "L", (STEP, STEP2))))
    bus.publish(Ev.CONFIRM, Event(Ev.CONFIRM, 0.0, "o1", c.version, None))
    assert c.stage == Stage.EXECUTE
    log.clear()
    return bus, c, log


def _send(bus, c, kind, data):
    bus.publish(kind, Event(kind, 0.0, "o1", c.version, data))


def _placed_first(bus, c):
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, True))
    assert c.stage == Stage.VERIFY
    _send(bus, c, Ev.VERIFY_OK, STEP)


def test_verify_ok_goes_to_box_check_then_next_item():
    bus, c, log = _cond()
    _placed_first(bus, c)
    assert c.stage == Stage.BOX_CHECK and log[-1].kind == Ev.BOX_CHECK_REQ and log[-1].data["item"] == "cup#1"
    _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": "상자 안 그대로"})
    assert c.stage == Stage.EXECUTE and log[-1].kind == Ev.EXEC_STEP and log[-1].data == STEP2


def test_box_shift_reobserves_then_replans_with_placed_fixed():
    bus, c, log = _cond()
    _placed_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "shift", "why": "cup 밀림 25 mm"})
    assert c.stage == Stage.REOBSERVE and log[-1].kind == Ev.PERCEIVE_REQ    # 고친 자리가 든 새 장면으로 재계획
    _send(bus, c, Ev.SCENE_READY, None)
    req = [ev for ev in log if ev.kind == Ev.PLAN_REQ][-1]
    assert c.stage == Stage.REPLAN and [s.item_id for s in req.data["fixed"]] == ["cup#1"]
    assert [i for i, _ in req.data["remaining"]] == ["cup#2"]


def test_box_bad_refixes_by_regrasp_then_asks_human():
    bus, c, log = _cond()
    _placed_first(bus, c)
    bad = {"status": "bad", "why": "cup 크게 다름",
           "items": {"t1": {"status": "bad", "corner": 60.0, "meas": (530.0, 20.0, 0.3, 1.0)}}}
    _send(bus, c, Ev.BOX_RESULT, bad)
    fix = log[-1].data
    assert c.stage == Stage.EXECUTE and log[-1].kind == Ev.EXEC_STEP                          # 다시 집어 놓기
    assert fix.item_id == "cup#1" and fix.target == STEP.target and fix.pick_xyz == (530.0, 20.0, 0.0)   # 잰 자리 → 계획 자리
    assert "cup#1" not in c.placed and c.plan.steps[c.idx] == fix and c.plan.steps[c.idx + 1] == STEP2
    _send(bus, c, Ev.STEP_DONE, Outcome(fix, True))
    _send(bus, c, Ev.VERIFY_OK, fix)
    assert c.stage == Stage.BOX_CHECK and "cup#1" in c.placed                 # 다시 놓은 뒤 상자 확인부터
    _send(bus, c, Ev.BOX_RESULT, bad)
    assert c.stage == Stage.PAUSED and c._await_human                          # 횟수(1) 다 씀 → 사람


def test_box_bad_with_unseen_asks_human():
    bus, c, log = _cond()
    _placed_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "bad", "why": "x", "items": {"t1": {"status": "bad"},
                                                                       "t9": {"status": "unseen"}}})
    assert c.stage == Stage.PAUSED


def test_box_bad_resume_rechecks_box():
    bus, c, log = _cond(max_refix=0)
    _placed_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "bad", "why": "cup 크게 다름"})
    assert c.stage == Stage.PAUSED and c._await_human
    log.clear()
    _send(bus, c, Ev.RESUME, None)
    assert c.stage == Stage.BOX_CHECK and log[-1].kind == Ev.BOX_CHECK_REQ


def test_box_bad_box_ok_goes_to_next_item():
    """12-03 실물: 상자 안이 계획대로인데 인식 못 함 → 화면 '있음' → 상자 다시 보지 않고 다음 물건."""
    bus, c, log = _cond(max_refix=0)
    _placed_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "bad", "why": "cup 안 보임"})
    assert c.stage == Stage.PAUSED and c._await_human and c._box_ok_offer
    log.clear()
    _send(bus, c, Ev.RESUME, {"box_ok": True})
    assert c.stage == Stage.EXECUTE and log[-1].kind == Ev.EXEC_STEP and log[-1].data == STEP2
    assert "cup#1" in c.placed and not c._box_recheck


def test_box_ok_ignored_for_other_human_checks():
    bus, c, log = _cond()
    c._ask_human("다른 까닭")
    _send(bus, c, Ev.RESUME, {"box_ok": True})
    assert c.stage == Stage.PAUSED and c._await_human                          # '있음' 은 상자 안 확인에서만


def test_last_item_skips_box_check_by_default():
    bus, c, log = _cond()
    _placed_first(bus, c)
    _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": ""})
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP2, True))
    _send(bus, c, Ev.VERIFY_OK, STEP2)
    assert c.stage == Stage.DONE


def test_box_check_pause_ignores_late_result():
    bus, c, log = _cond()
    _placed_first(bus, c)
    _send(bus, c, Ev.PAUSE, "사용자")
    assert c.stage == Stage.PAUSED
    _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": ""})
    assert c.stage == Stage.PAUSED


def test_place_check_outcomes():
    bus, c, log = _cond()
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "PLACE_CHECK_SHIFT"))
    assert c.stage == Stage.REOBSERVE and c._force_replan
    bus, c, log = _cond()
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, False, "PLACE_CHECK_BAD"))
    assert c.stage == Stage.PAUSED and c._await_human and not c._release_on_resume   # 그리퍼 안 엶


# ------------------------------------------------------------------ 확인 일꾼
class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


EXP = [Expect("t1", "cup", 500.0, 0.0, 0.0, 1.0, (60.0, 50.0, 40.0)),
       Expect("t2", "cup", 500.0, 80.0, 0.0, 1.0, (60.0, 50.0, 40.0))]


class Perc:
    def __init__(self, frames, intr=object()):
        self.frames, self.intr, self.set = frames, intr, []

    def box_frames_since(self, since, v):
        return [f for f in self.frames if f.t >= since]

    def box_expects(self, table_z):
        return list(EXP)

    def set_box_pose(self, tid, x, y, yaw):
        self.set.append((tid, x, y, yaw))


class Mot:
    table_z = 0.0

    def __init__(self, auto=True):
        self.looks, self.auto, self.cancels, self.done = [], auto, [], None

    def look_at(self, xy, k, done):
        self.looks.append((tuple(round(v) for v in xy), k))
        self.done = done
        if self.auto:
            done(True, "도착")

    def cancel_look(self, why):
        self.cancels.append(why)


def _frames(dx=0.0, n=3, t0=1.0, with_t2=True):
    out = []
    for k in range(n):
        ds = [Detection(500.0 + dx, 0.0, 0.0, 1.0, "cup", 0.9, (60.0, 50.0, 40.0))]
        if with_t2:
            ds.append(Detection(500.0, 80.0, 0.0, 1.0, "cup", 0.9, (60.0, 50.0, 40.0)))
        out.append(BoxFrame(t0 + k * 0.1, 0.0, tuple(ds), None))
    return out


def _worker(perc, mot, clock):
    bus, got = InProcBus(), []
    w = BoxCheckWorker(bus, perc, mot, clock, BoxCheckConfig())
    bus.subscribe(Ev.BOX_RESULT, lambda ev: got.append(ev.data))
    bus.subscribe(Ev.CHECK_NOTE, lambda ev: None)
    return bus, w, got


def _req(bus):
    bus.publish(Ev.BOX_CHECK_REQ, Event(Ev.BOX_CHECK_REQ, 0.0, "o1", 1, {"item": "cup#1"}))


def test_box_worker_ok_looks_at_center():
    clk = Clock()
    perc, mot = Perc(_frames()), Mot()
    bus, w, got = _worker(perc, mot, clk)
    _req(bus)
    assert mot.looks == [((500, 40), 0)]
    clk.t = 2.0
    w.tick()
    assert got[-1]["status"] == "ok"


def test_box_worker_shift_records_measured_pose():
    clk = Clock()
    perc, mot = Perc(_frames(dx=25.0)), Mot()
    bus, w, got = _worker(perc, mot, clk)
    _req(bus)
    clk.t = 2.0
    w.tick()
    assert got[-1]["status"] == "shift" and perc.set[0][0] == "t1" and abs(perc.set[0][1] - 525.0) < 0.1


def test_box_worker_unseen_looks_again_then_reports():
    clk = Clock()
    perc, mot = Perc(_frames(with_t2=False)), Mot()
    bus, w, got = _worker(perc, mot, clk)
    _req(bus)
    clk.t = 2.0
    w.tick()
    assert not got and mot.looks[-1][1] == 1                       # 다음 시점
    perc.frames = _frames(with_t2=False, t0=3.0)
    clk.t = 4.0
    w.tick()
    assert got[-1]["status"] == "unseen"


def test_box_worker_timeout_asks_human():
    clk = Clock()
    perc, mot = Perc([]), Mot()
    bus, w, got = _worker(perc, mot, clk)
    _req(bus)
    clk.t = 1.0
    w.tick()
    assert not got
    clk.t = 10.0
    w.tick()
    assert got[-1]["status"] == "bad" and "새 정지 프레임 없음" in got[-1]["why"]


def test_box_worker_without_camera_passes():
    perc, mot = Perc(_frames(), intr=None), Mot()
    bus, w, got = _worker(perc, mot, Clock())
    _req(bus)
    assert got[-1]["status"] == "ok" and not mot.looks


def test_box_check_pause_drops_look():
    clk = Clock()
    perc, mot = Perc(_frames()), Mot(auto=False)
    bus, w, got = _worker(perc, mot, clk)
    _req(bus)
    bus.publish(Ev.STOP_MOTION, Event(Ev.STOP_MOTION, 0.0, "o1", 1, None))
    assert mot.cancels == ["정지"]
    mot.done(True, "늦은 도착")
    clk.t = 5.0
    w.tick()
    assert not got


# ------------------------------------------------------------------ place 의 HOVER_CHECK
def _place(hover):
    rb = Kin((450.0, -100.0, 250.0))
    ex = SkillExecutor(rb, 0.0, SkillConfig(hover_check=True))
    ex.plan = plan_for(ITEMS)
    ex.held, ex.held_h, ex.held_gd = "A#1", 50.0, 20.0
    calls = []

    def h(item, since, moved):
        calls.append(moved)
        return hover(len(calls), moved)
    ex.hover = h
    ex.queue = [Skill("place", "A#1", {})]
    t = 0.0
    while ex.busy and t < 30.0:
        ex.tick(t, 0.02)
        rb.step(0.02)
        t += 0.02
    segs = [s for _, k, s in ex.log if k == "place"]
    return ex, segs, calls


def test_hover_ok_then_places():
    ex, segs, calls = _place(lambda n, moved: None if n < 3 else ("ok", "그대로"))
    assert ex.outcomes[-1].result == "ok" and segs[:3] == ["TRANSIT", "HOVER_CHECK", "DESCEND"]


def test_hover_shift_and_bad_abort_holding():
    ex, segs, _ = _place(lambda n, moved: ("shift", "밀림 25 mm"))
    oc = ex.outcomes[-1]
    assert oc.result == "ABORTED" and oc.data["why"] == "PLACE_CHECK_SHIFT" and ex.held == "A#1"
    ex, segs, _ = _place(lambda n, moved: ("bad", "크게 다름"))
    assert ex.outcomes[-1].data["why"] == "PLACE_CHECK_BAD" and "DESCEND" not in segs


def test_hover_view_moves_once_then_returns_over_slot():
    ex, segs, calls = _place(lambda n, moved: ("view", "가려짐", (430.0, -60.0)) if not moved else ("ok", "봄"))
    assert ex.outcomes[-1].result == "ok"
    assert segs[:5] == ["TRANSIT", "HOVER_CHECK", "HOVER_MOVE", "HOVER_CHECK", "TRANSIT"] and calls[-1] is True


def test_hover_no_frames_times_out_and_places():
    ex, segs, _ = _place(lambda n, moved: None)
    assert ex.outcomes[-1].result == "ok" and "DESCEND" in segs


# ------------------------------------------------------------------ 12-02 17:03 실물: 다시 집기가 끊기면 그 자리에 다른 물건
BAD = {"status": "bad", "why": "cup 크게 다름",
       "items": {"t1": {"status": "bad", "corner": 44.0, "meas": (530.0, 20.0, 0.3, 1.0)}}}


def _refix_started(**cfg):
    from dataclasses import replace as _r
    bus, c, log = _cond(**cfg)
    _placed_first(bus, c)
    c.cfg = _r(c.cfg, check_next=True)                     # 실물처럼 집기 전 위치 확인 켬
    _send(bus, c, Ev.BOX_RESULT, BAD)
    fix = log[-1].data
    assert c.stage == Stage.EXECUTE and fix.refix
    return bus, c, log, fix


def test_refix_resumes_as_refix_after_pause_not_table_check():
    from packing_looping.contracts import Mode, Verdict
    bus, c, log, fix = _refix_started()
    _send(bus, c, Ev.VERDICT, Verdict(Mode.PAUSE_AND_OBSERVE, "새 물체 T4"))
    assert c.stage == Stage.REOBSERVE
    _send(bus, c, Ev.SCENE_READY, None)
    _send(bus, c, Ev.PLAN_VALID, None)
    assert c.stage == Stage.EXECUTE and log[-1].kind == Ev.EXEC_STEP and log[-1].data == fix   # CHECK_NEXT 아님


def test_refix_interrupted_replan_locks_measured_spot():
    bus, c, log, fix = _refix_started()
    _send(bus, c, Ev.STEP_DONE, Outcome(fix, False, "GRASP_FAILED"))
    _send(bus, c, Ev.SCENE_READY, None)
    req = [ev for ev in log if ev.kind == Ev.PLAN_REQ][-1]
    fixed = {s.item_id: s for s in req.data["fixed"]}
    assert fixed["cup#1"].target == (530.0, 20.0, 0.0) and not fixed["cup#1"].refix     # 빈 칸으로 보지 않음
    assert [i for i, _ in req.data["remaining"]] == ["cup#2"]


def test_judge_skips_new_object_during_refix():
    from packing_looping.contracts import Mode, Scene, Track
    from packing_looping.judge import JudgeCtx, JudgeConfig, assess
    step = PlanStep("cup#1", "t1", "pick_place", (500.0, 0.0, 0.0), (530.0, 20.0, 0.0), refix=True)
    sc = Scene(1.0, (Track("t1", "cup", (530.0, 20.0, 0.0)), Track("t9", "jelly", (100.0, 300.0, 0.0))))
    ctx = JudgeCtx(Stage.EXECUTE, step, known=frozenset({"t1"}))
    assert assess(sc, 1.0, ctx, JudgeConfig()).mode == Mode.CONTINUE
    assert assess(sc, 1.0, JudgeCtx(Stage.EXECUTE, STEP, known=frozenset({"t1"})), JudgeConfig()).mode \
        == Mode.PAUSE_AND_OBSERVE                                              # 보통 단계는 그대로 새 물체


# ------------------------------------------------------------------ 보이는 물건 주문: 새로 보인 물건 → 주문에 더해 재계획 (③)
def test_scene_order_adds_new_items_on_reobserve():
    from packing_looping.contracts import Mode, Verdict
    bus, c, log = _cond()
    asked = []
    c.scene_order, c.scene_extras = True, lambda need: asked.append(dict(need)) or {"jelly": 1}
    _send(bus, c, Ev.VERDICT, Verdict(Mode.PAUSE_AND_OBSERVE, "새 물체 T4"))
    _send(bus, c, Ev.SCENE_READY, None)
    req = [ev for ev in log if ev.kind == Ev.PLAN_REQ][-1]
    assert asked == [{"cup": 2}] and c.stage == Stage.REPLAN
    assert sorted(i for i, _ in req.data["remaining"]) == ["cup#1", "cup#2", "jelly#1"]


def test_scene_extras_off_for_picked_orders_and_while_holding():
    from packing_looping.contracts import Mode, Verdict
    bus, c, log = _cond()
    c.scene_extras = lambda need: {"jelly": 1}                                 # 고른 물건 주문: 더하지 않음
    _send(bus, c, Ev.VERDICT, Verdict(Mode.PAUSE_AND_OBSERVE, "새 물체 T4"))
    _send(bus, c, Ev.SCENE_READY, None)
    assert c.stage == Stage.REOBSERVE and "jelly#1" not in c.items           # 검증으로 감 (재계획 아님)
    c.scene_order, c.held = True, "cup#1"
    assert not c._add_extras()


# ------------------------------------------------------------------ 끝내기 전 작업대 다시 보기 (12-03 실물: 마이쮸 남기고 완료)
def _scene_cond(extras):
    bus, log = InProcBus(), []
    c = Conductor(bus, lambda: 0.0, ConductorConfig(box_check=True))
    c.scene_extras = lambda need: dict(extras)
    for k in (Ev.STOP_MOTION, Ev.EXEC_STEP, Ev.PLAN_REQ, Ev.PERCEIVE_REQ, Ev.VERIFY_REQ, Ev.BOX_CHECK_REQ):
        bus.subscribe(k, lambda ev: log.append(ev))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"cup": 1}, "scene": True}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    bus.publish(Ev.PLAN_READY, Event(Ev.PLAN_READY, 0.0, "o1", c.version, Plan("o1", c.version, "L", (STEP,))))
    bus.publish(Ev.CONFIRM, Event(Ev.CONFIRM, 0.0, "o1", c.version, None))
    if c.stage == Stage.BOX_CHECK:                                 # 빈 상자 확인
        _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": ""})
    assert c.stage == Stage.EXECUTE
    _send(bus, c, Ev.STEP_DONE, Outcome(STEP, True))
    _send(bus, c, Ev.VERIFY_OK, STEP)
    if c.stage == Stage.BOX_CHECK:
        _send(bus, c, Ev.BOX_RESULT, {"status": "ok", "why": ""})
    return bus, c, log


def test_scene_order_looks_at_table_before_done():
    bus, c, log = _scene_cond({})
    assert c.stage == Stage.REOBSERVE and log[-1].kind == Ev.PERCEIVE_REQ and log[-1].data == {"look_home": True}
    _send(bus, c, Ev.SCENE_READY, None)
    assert c.stage == Stage.DONE


def test_scene_order_adds_left_item_before_done():
    bus, c, log = _scene_cond({"jelly_red": 1})
    assert c.stage == Stage.REOBSERVE
    _send(bus, c, Ev.SCENE_READY, None)
    assert c.stage == Stage.REPLAN and "jelly_red#1" in c.items and log[-1].kind == Ev.PLAN_REQ
