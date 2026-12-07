"""복구 동작: 원래 자리에 내려놓기 · 보류 · 보류 물건 제외 (docs/2026-12-03-LLM복구-설계.md 6장 · B)."""
from packing_looping.adapters import assemble
from packing_looping.bus import InProcBus
from packing_looping.conductor import ConductorConfig
from packing_looping.contracts import Ev, Event, Outcome, Scene, Stage, Track
from packing_looping.fakes import KinSim
from packing_looping.system import RecoverConfig, SystemConfig
from packing_looping.workers import PlannerWorker
from test_parts import BOXES, CATALOG, PICKUP, go, placed_in_box

ON = SystemConfig(conductor=ConductorConfig(check_next=True), recover=RecoverConfig(enabled=True))
ON_LLM = SystemConfig(conductor=ConductorConfig(check_next=True), recover=RecoverConfig(enabled=True, llm=True))


def make(cfg, complete=None):
    sim = KinSim({"a": ("A", CATALOG["A"].dims, (0.0, 0.0)), "b": ("B", CATALOG["B"].dims, (120.0, 150.0))})
    s, perc, planner, motion = assemble(sim, CATALOG, BOXES, (450.0, -100.0, 0.0), PICKUP, cfg=cfg,
                                        recover_complete=complete)
    sim.perception = perc
    s.hooks.append(sim.tick)
    s.run(lambda x: x.clock.t >= 0.5)
    return s, sim


def whys(s):
    return [m.data["why"] for tp, m in s.bus.log if tp == Ev.STAGE]


def test_grasp_bad_put_back_then_done():
    s, sim = make(ON_LLM, lambda p: '{"action":"put_back","reason":"r"}')
    sim.bad_width["A"] = 20.0                 # 한 번만 덜 잡힘
    go(s, {"A": 1})
    assert s.run(t_max=150) == Stage.DONE, whys(s)
    assert placed_in_box(sim, "a") and not s.conductor.aside
    assert any("복구: put_back" in w for w in whys(s))


def test_grasp_bad_no_llm_sets_aside_done():
    s, sim = make(ON)
    sim.bad_width["A"] = 20.0
    go(s)
    assert s.run(t_max=150) == Stage.DONE, whys(s)
    assert list(s.conductor.aside) == ["A#1"] and placed_in_box(sim, "b") and not placed_in_box(sim, "a")
    assert sim.held is None and abs(sim.obj["a"]["xy"][0]) < 30 and abs(sim.obj["a"]["xy"][1]) < 30   # 원래 자리
    assert not any("사람 확인" in w for w in whys(s))


def test_plan_req_carries_avoid_tracks():
    s, sim = make(ON)
    go(s, {"A": 1})
    s.conductor.avoid_tracks.add("t-a")
    s.conductor._request_plan(Stage.REPLAN, "x")
    req = [m.data for tp, m in s.bus.log if tp == Ev.PLAN_REQ][-1]
    assert req["avoid"] == ["t-a"]


def test_planner_worker_drops_avoid_tracks_from_scene():
    seen = []

    class Port:
        def plan(self, oid, ver, remaining, fixed, scene):
            seen.append([t.id for t in scene.tracks])

    bus = InProcBus()
    w = PlannerWorker(bus, Port(), lambda: 0.0)
    w.scene = Scene(0.0, (Track("t1", "A", (0, 0, 0)), Track("t2", "A", (50, 0, 0))))
    bus.publish(Ev.PLAN_REQ, Event(Ev.PLAN_REQ, 0.0, "o", 1, {"remaining": [], "fixed": [], "avoid": ["t1"]}))
    assert seen == [["t2"]]


def test_scene_order_does_not_readd_aside():
    s, _ = make(ON)
    c = s.conductor
    c.scene_order, c.items, c.aside, c._aside_product = True, {}, {"A#1": "x"}, {"A#1": "A"}
    seen = []
    c.scene_extras = lambda need: seen.append(dict(need)) or {}
    c._add_extras()
    assert seen[0].get("A") == 1


def test_recover_motion_failure_asks_human():
    s, sim = make(ON_LLM, lambda p: '{"action":"put_back","reason":"r"}')
    sim.bad_width["A"] = 20.0
    go(s, {"A": 1})
    s.run(lambda x: x.conductor._recover_motion is not None, 60)
    step = s.conductor._recover_motion[1]
    s.bus.publish(Ev.STEP_DONE, Event(Ev.STEP_DONE, s.clock(), s.conductor.order_id, s.conductor.version,
                                      Outcome(step, False, "WAIT_TIMEOUT")))
    assert s.conductor._await_human and s.conductor._recover_motion is None


def test_judge_does_not_flag_drop_while_putting_back():
    from packing_looping.judge import JudgeConfig, JudgeCtx, assess
    from packing_looping.contracts import Mode, PlanStep
    from packing_looping.planning.plan import Skill
    st = PlanStep("A#1", "T1", "pick_place", (0, 0, 0), (0.0, 0.0, 0.0),
                  skills=(Skill("stash", "A#1", {"xy": (0.0, 0.0)}),))
    sc = Scene(1.0, (Track("T1", "A", (0, 0, 0)), Track("T9", "A", (0, 0, 0))))
    v = assess(sc, 1.0, JudgeCtx(stage=Stage.EXECUTE, step=st, held=True, known=frozenset({"T1"})), JudgeConfig())
    assert v.mode == Mode.CONTINUE and v.code != "DROP_SUSPECT"
