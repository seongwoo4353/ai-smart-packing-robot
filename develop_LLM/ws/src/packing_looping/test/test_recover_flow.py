"""지휘: 사람 부르던 자리 → 복구 판단 (docs/2026-12-03-LLM복구-설계.md). KinSim 실제 부품."""
from packing_looping.conductor import ConductorConfig
from packing_looping.contracts import Ev, Event, Stage
from packing_looping.system import RecoverConfig, SystemConfig
from test_parts import go, make, placed_in_box

ON = SystemConfig(conductor=ConductorConfig(check_next=True), recover=RecoverConfig(enabled=True))


def whys(s):
    return [m.data["why"] for tp, m in s.bus.log if tp == Ev.STAGE]


def test_recover_off_is_unchanged():          # 기존 동작: 집기 폭 이상 → 사람
    s, sim, *_ = make(SystemConfig())
    sim.bad_width["A"] = 20.0
    go(s, {"A": 1})
    s.run(lambda x: x.conductor._await_human, 30)
    assert s.conductor._await_human and s.recover is None


def test_set_aside_last_item_finishes_partial():
    s, sim, *_ = make(ON)
    go(s, {"A": 1})
    s.run(lambda x: x.conductor.stage == Stage.EXECUTE, 30)
    s.conductor._recover_or_human("PLAN_FAILED", None, {"volume": {"A#1": 1.0}}, "x", candidates=["A#1"])
    s.run(t_max=5)
    assert s.conductor.stage == Stage.DONE and "부분 완료" in s.conductor_why(), whys(s)
    fin = [m.data for tp, m in s.bus.log if tp == Ev.FINISHED][-1]
    assert "A#1" in fin["aside"]


def test_stale_decision_ignored_after_cancel():
    s, sim, *_ = make(ON)
    go(s, {"A": 1})
    s.conductor._recovering = {"situation": "GRASP_BAD", "item": "A#1", "step": None}
    s.send(Ev.CANCEL)
    s.bus.publish(Ev.RECOVER_DECISION, Event(Ev.RECOVER_DECISION, s.clock(), s.conductor.order_id, s.conductor.version,
                  {"action": "put_back", "item": "", "by": "llm", "reason": "", "situation": "GRASP_BAD",
                   "for_item": "A#1"}))
    assert s.conductor.stage == Stage.CANCELLED and s.conductor._recovering is None


def test_decision_for_other_item_is_ignored():
    s, sim, *_ = make(ON)
    go(s, {"A": 1})
    s.run(lambda x: x.conductor.stage == Stage.EXECUTE, 30)
    s.send(Ev.PAUSE)                          # PAUSED 로 (복구 답을 받는 단계)
    req = {"situation": "GRASP_BAD", "item": "A#1", "step": None}
    s.conductor._recovering = req
    s.bus.publish(Ev.RECOVER_DECISION, Event(Ev.RECOVER_DECISION, s.clock(), s.conductor.order_id, s.conductor.version,
                  {"action": "reobserve_all", "item": "", "by": "llm", "reason": "", "situation": "GRASP_BAD",
                   "for_item": "Z#9"}))
    assert s.conductor._recovering is req and s.conductor.ignored[-1] == (Stage.PAUSED, Ev.RECOVER_DECISION)


def test_replan_limit_sets_aside_and_continues():
    s, sim, *_ = make(SystemConfig(conductor=ConductorConfig(check_next=True, max_replans=0),
                                   recover=RecoverConfig(enabled=True)))
    sim.fail_once.add("A")                    # 집기 실패 → 재계획 상한 0 → REPLAN_LIMIT → A 보류
    go(s)
    assert s.run(t_max=120) == Stage.DONE, whys(s)
    assert list(s.conductor.aside) == ["A#1"] and placed_in_box(sim, "b")
    assert not any("사람 확인" in w for w in whys(s))
