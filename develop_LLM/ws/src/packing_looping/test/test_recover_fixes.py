"""최종 검토 지적 (Critical 1 · 2, Important 3 · 4 · 5) 재현 시험."""
from packing_looping.contracts import Ev, Event, Outcome, Stage
from packing_looping.llm.recover import RecoverHarness, RecoverReq
from test_parts import go
from test_recover_actions import ON, make


def _at_first_exec(items=None):
    s, sim = make(ON)
    go(s, items)
    s.run(lambda x: x.conductor.stage == Stage.EXECUTE, 30)
    return s, sim, s.conductor


def test_c1_aside_then_box_check_removes_step_from_plan():
    s, sim, c = _at_first_exec()
    step = c._current()
    rstep = c._origin_step(step, False)
    c._recover_motion = ("set_aside_held_then_box_check", rstep, "aside_box_check", "PLACE_CHECK_BAD")
    s.bus.publish(Ev.STEP_DONE, Event(Ev.STEP_DONE, s.clock(), c.order_id, c.version, Outcome(rstep, True)))
    assert step.item_id in c.aside
    assert all(st.item_id != step.item_id for st in c.plan.steps[c.idx:])


def test_c2_set_aside_item_while_holding_it_puts_it_down_first():
    s, sim, c = _at_first_exec()
    step = c._current()
    c.held = step.item_id
    c._run_recovery("set_aside_item", step.item_id, {"situation": "REPLAN_LIMIT", "item": "", "step": None,
                                                     "human_msg": "x", "human_kw": {}})
    assert c._recover_motion is not None and c._recover_motion[0] == "set_aside_held"
    assert step.item_id not in c.aside            # 내려놓은 뒤에 보류 기록


def test_i3_cap_escalates_to_terminal_action():
    h = RecoverHarness(None, max_per_item=1)
    r = lambda held: RecoverReq("DROP_SUSPECT", "A#1", 1, held, {}, [])  # noqa: E731
    h.decide(r(True))
    assert h.decide(r(True)).action == "set_aside_held"
    h2 = RecoverHarness(None, max_per_item=1)
    h2.decide(r(False))
    d = h2.decide(r(False))
    assert (d.action, d.item) == ("set_aside_item", "A#1")
    h3 = RecoverHarness(None, max_per_item=1)
    pb = RecoverReq("PLACE_CHECK_BAD", "A#1", 1, True, {}, [])
    h3.decide(pb)
    assert h3.decide(pb).action == "set_aside_held"
    h4 = RecoverHarness(None, max_per_order=1)
    h4.decide(RecoverReq("BOX_ITEMS_BAD", "", 1, False, {"unseen": True}, []))
    assert h4.decide(RecoverReq("BOX_PROBLEM", "", 1, False, {}, [])).action == "end_order_hold"


def test_i4_late_answer_for_older_request_is_ignored():
    s, sim, c = _at_first_exec()
    s.send(Ev.PAUSE)
    c._recover_seq = 2
    req = {"situation": "REPLAN_LIMIT", "item": "", "step": None, "human_msg": "x", "human_kw": {}, "seq": 2}
    c._recovering = req
    s.bus.publish(Ev.RECOVER_DECISION, Event(Ev.RECOVER_DECISION, s.clock(), c.order_id, c.version,
                  {"action": "accept_measured", "item": "", "by": "llm", "reason": "", "situation": "BOX_ITEMS_BAD",
                   "for_item": "", "seq": 1}))
    assert c._recovering is req


def test_i4_worker_echoes_seq():
    from packing_looping.bus import InProcBus
    from packing_looping.llm.recover_worker import RecoverWorker
    bus, got = InProcBus(), []
    bus.subscribe(Ev.RECOVER_DECISION, got.append)
    RecoverWorker(bus, lambda: 0.0, RecoverHarness(None))
    bus.publish(Ev.RECOVER_REQ, Event(Ev.RECOVER_REQ, 0.0, "o", 1, {"situation": "GRASP_BAD", "item": "A#1",
                                                                    "attempt": 1, "held": True, "seq": 7}))
    assert got[0].data["seq"] == 7


def test_i5_end_order_hold_records_remaining_items():
    s, sim, c = _at_first_exec()
    rest = [i for i in c.items if i not in c.placed]
    c._run_recovery("end_order_hold", "", {"situation": "BOX_PROBLEM", "item": "", "step": None,
                                           "human_msg": "x", "human_kw": {}})
    fin = [m.data for tp, m in s.bus.log if tp == Ev.FINISHED][-1]
    assert set(rest) <= set(fin["aside"]) and "보류" in fin["why"]


def test_recover_pause_keeps_reason_in_log():
    """12-03 실물: 복구 경로가 사람 메시지(상자 못 찾음 이유)를 버려 로그에 이유가 안 남음."""
    s, sim, c = _at_first_exec()
    c._recover_or_human("BOX_PROBLEM", None, {"decision": "not_found", "why": "맞닿은 두 변을 못 찾음"},
                        "상자 못 찾음 (맞닿은 두 변을 못 찾음) — 상자를 확인한 뒤 재개하세요")
    whys = [m.data["why"] for tp, m in s.bus.log if tp == Ev.STAGE]
    assert any("BOX_PROBLEM" in w and "맞닿은 두 변을 못 찾음" in w for w in whys)
