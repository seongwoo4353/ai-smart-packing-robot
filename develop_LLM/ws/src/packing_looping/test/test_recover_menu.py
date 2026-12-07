"""LLM 복구 메뉴 · 판단기 (docs/2026-12-03-LLM복구-설계.md 5 · 8장)."""
import time

from packing_looping.llm.recover import MENUS, RecoverHarness, RecoverReq, fallback


def req(sit="GRASP_BAD", item="A#1", attempt=1, held=True, facts=None, cands=None):
    return RecoverReq(sit, item, attempt, held, facts or {}, cands or [])


def test_no_llm_uses_fallback():
    d = RecoverHarness(None).decide(req())
    assert (d.action, d.by) == ("set_aside_held", "fallback")


def test_llm_choice_in_menu():
    h = RecoverHarness(lambda p: '{"action":"put_back","reason":"r"}')
    d = h.decide(req())
    assert (d.action, d.by) == ("put_back", "llm") and h.decisions[-1]["by"] == "llm"


def test_llm_out_of_menu_falls_back():
    d = RecoverHarness(lambda p: '{"action":"fly","reason":"r"}').decide(req())
    assert (d.action, d.by) == ("set_aside_held", "fallback")


def test_llm_item_outside_candidates_falls_back():
    f = {"volume": {"A#1": 1.0, "B#1": 5.0}}
    h = RecoverHarness(lambda p: '{"action":"set_aside_item","item":"Z#9","reason":"r"}')
    d = h.decide(req("PLAN_FAILED", "", held=False, facts=f, cands=["A#1", "B#1"]))
    assert (d.action, d.item, d.by) == ("set_aside_item", "B#1", "fallback")


def test_timeout_and_bad_json_fall_back():
    slow = RecoverHarness(lambda p: (time.sleep(0.3), "{}")[1], timeout_s=0.05)
    assert slow.decide(req()).by == "fallback"
    assert RecoverHarness(lambda p: "not json").decide(req()).by == "fallback"


def test_per_item_cap_forces_fallback():
    calls = []
    h = RecoverHarness(lambda p: calls.append(p) or '{"action":"put_back","reason":"r"}', max_per_item=2)
    acts = [h.decide(req(attempt=i + 1)).by for i in range(3)]
    assert acts == ["llm", "llm", "fallback"] and len(calls) == 2


def test_box_items_code_rule_and_unseen():
    h = RecoverHarness(None)
    d = h.decide(req("BOX_ITEMS_BAD", "", held=False, facts={"refix_left": 1}))
    assert (d.action, d.by) == ("refix_once_more", "code")
    assert fallback(req("BOX_ITEMS_BAD", "", 1, False, {"unseen": True}), "x").action == "recheck_box"
    assert fallback(req("BOX_ITEMS_BAD", "", 2, False, {"unseen": True}), "x").action == "end_order_hold"
    assert fallback(req("BOX_ITEMS_BAD", "", 1, False, {}), "x").action == "accept_measured"


def test_replan_limit_picks_most_failed():
    d = fallback(req("REPLAN_LIMIT", "", held=False, facts={"fails": {"A#1": 1, "B#1": 3}}, cands=["A#1", "B#1"]), "x")
    assert (d.action, d.item) == ("set_aside_item", "B#1")


def test_item_action_without_candidates_ends_order():
    assert fallback(req("PLAN_FAILED", "", held=False), "x").action == "end_order_hold"


def test_reset_clears_counts():
    h = RecoverHarness(None, max_per_order=1)
    h.decide(req())
    h.reset()
    assert h.decide(req(item="B#1")).action == "set_aside_held" and len(h.decisions) == 1


def test_every_menu_has_its_fallback_in_menu_or_hold():
    for sit, menu in MENUS.items():
        d = fallback(req(sit, "A#1", 1, True, {"volume": {"A#1": 1}, "fails": {"A#1": 1}}, ["A#1"]), "x")
        assert d.action in menu or d.action in ("end_order_hold", "recheck_box"), sit


def test_prompt_has_menu_and_no_coordinates_asked():
    seen = []
    RecoverHarness(lambda p: seen.append(p) or '{"action":"put_back","reason":"r"}').decide(req())
    assert '"menu":["put_back","set_aside_held"]' in seen[0] and "사람은 없다" in seen[0]
