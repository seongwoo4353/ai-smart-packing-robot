"""12-04 실물: 보이는 물건 주문에서 마이쮸 1개를 2개로 셈 (진행 중 겹친 트랙 2개 → 새 물건으로 더함)
→ 계획이 '작업대에서 못 찾음' → 가장자리 · 전에 본 자리 2번 봐도 1개 → 사람 확인.

보이는 물건 주문은 수를 카메라로 셌으니, 다시 봐도 없으면 그 물건을 주문에서 빼고 남은 것으로 재계획한다.
사람이 정한 주문(물건 목록 있음)은 그대로 사람 확인.
"""
import pytest

from packing_looping.adapters import PackingPlanner, PlanError, PlanFailWhy, Product
from packing_looping.bus import InProcBus
from packing_looping.conductor import Conductor, ConductorConfig
from packing_looping.contracts import Ev, Event, Scene, Stage, Track
from packing_looping.planning.bin_packing import Box


def test_plan_error_carries_short_counts():
    pl = PackingPlanner({"jelly_red": Product((60, 40, 30), 30.0)}, [Box("B003", (340.0, 245.0, 100.0))], (0, 0, 0))
    scene = Scene(0.0, (Track("t1", "jelly_red", (600.0, -100.0, 0.0), conf=1.0),))
    with pytest.raises(PlanError) as e:
        pl.plan("o1", 1, [("jelly_red#1", "jelly_red"), ("jelly_red#2", "jelly_red")], [], scene)
    assert e.value.short == {"jelly_red": 1}
    why = PlanFailWhy(str(e.value), e.value.short)
    assert isinstance(why, str) and "jelly_red 1개" in why and why.short == {"jelly_red": 1}


def _setup(scene_order: bool):
    bus, log = InProcBus(), []
    c = Conductor(bus, lambda: 0.0, ConductorConfig(edge_search=True, max_edge_searches=1))
    for k in (Ev.SEARCH_REQ, Ev.PERCEIVE_REQ, Ev.PLAN_REQ):
        bus.subscribe(k, lambda ev: log.append(ev))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"jelly_red": 2, "다이제": 1}, "scene": scene_order}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    assert c.stage == Stage.PLAN
    return bus, c, log


def _fail(bus, c):
    why = PlanFailWhy("작업대에서 못 찾음: jelly_red 1개 (보이는 것: jelly_red 1, 다이제 1)", {"jelly_red": 1})
    bus.publish(Ev.PLAN_FAILED, Event(Ev.PLAN_FAILED, 0.0, "o1", c.version, why))


def _search_found_then_fail_again(bus, c):
    _fail(bus, c)
    assert c.stage == Stage.REOBSERVE                                   # 먼저 보러 감
    bus.publish(Ev.SEARCH_DONE, Event(Ev.SEARCH_DONE, 0.0, "o1", c.version, {"found": True, "product": "jelly_red"}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", c.version, None))
    assert c.stage == Stage.REPLAN
    _fail(bus, c)                                                       # 봐도 1개뿐


def test_scene_order_drops_item_still_missing_after_search():
    bus, c, log = _setup(scene_order=True)
    _search_found_then_fail_again(bus, c)
    assert c.stage == Stage.REPLAN and not c._await_human
    assert log[-1].kind == Ev.PLAN_REQ
    assert sorted(i for i, _ in log[-1].data["remaining"]) == sorted(i for i in c.items)
    assert sum(1 for p in c.items.values() if p == "jelly_red") == 1 and len(c.missing) == 1
    assert "작업대에 없어 뺌" in c._done_why()


def test_scene_order_drops_when_nowhere_to_look():
    bus, c, log = _setup(scene_order=True)
    _fail(bus, c)
    bus.publish(Ev.SEARCH_DONE, Event(Ev.SEARCH_DONE, 0.0, "o1", c.version, {"found": False, "why": "없음"}))
    assert c.stage == Stage.REPLAN and sum(1 for p in c.items.values() if p == "jelly_red") == 1


def test_named_order_still_asks_human():
    bus, c, _ = _setup(scene_order=False)
    _search_found_then_fail_again(bus, c)
    assert c.stage == Stage.PAUSED and c._await_human
    assert sum(1 for p in c.items.values() if p == "jelly_red") == 2


def test_dropped_item_not_added_back_by_same_double_track():
    bus, c, _ = _setup(scene_order=True)
    _search_found_then_fail_again(bus, c)
    c.scene_extras = lambda need: {"jelly_red": 1}                      # 겹친 트랙이 또 보여도
    assert c._add_extras() is False and sum(1 for p in c.items.values() if p == "jelly_red") == 1
    c.scene_extras = lambda need: {"jelly_red": 2}                      # 정말 하나 더 놓였으면 더함
    assert c._add_extras() is True and sum(1 for p in c.items.values() if p == "jelly_red") == 2


def test_dropping_last_items_finishes():
    bus, now = InProcBus(), [0.0]
    c = Conductor(bus, lambda: 0.0, ConductorConfig(edge_search=False))
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o1", 0, {"items": {"jelly_red": 1}, "scene": True}))
    bus.publish(Ev.SCENE_READY, Event(Ev.SCENE_READY, 0.0, "o1", 0, None))
    bus.publish(Ev.PLAN_FAILED, Event(Ev.PLAN_FAILED, 0.0, "o1", c.version, PlanFailWhy("못 찾음", {"jelly_red": 1})))
    assert c.stage == Stage.FAILED and c.missing
