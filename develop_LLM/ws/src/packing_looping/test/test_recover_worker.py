"""복구 작업자: RECOVER_REQ → (실행기) → RECOVER_DECISION."""
from packing_looping.bus import InProcBus
from packing_looping.contracts import Ev, Event
from packing_looping.llm.recover import RecoverHarness
from packing_looping.llm.recover_worker import RecoverWorker
from packing_looping.system import RecoverConfig, SystemConfig


def test_req_gives_one_decision_with_same_version():
    bus, got = InProcBus(), []
    bus.subscribe(Ev.RECOVER_DECISION, got.append)
    RecoverWorker(bus, lambda: 0.0, RecoverHarness(None))
    data = {"situation": "GRASP_BAD", "item": "A#1", "attempt": 1, "held": True, "facts": {}, "candidates": []}
    bus.publish(Ev.RECOVER_REQ, Event(Ev.RECOVER_REQ, 0.0, "o1", 3, data))
    assert len(got) == 1 and got[0].plan_version == 3 and got[0].order_id == "o1"
    assert got[0].data["action"] == "set_aside_held" and got[0].data["for_item"] == "A#1"
    assert got[0].data["situation"] == "GRASP_BAD" and got[0].data["by"] == "fallback"


def test_order_resets_harness():
    bus = InProcBus()
    w = RecoverWorker(bus, lambda: 0.0, RecoverHarness(None))
    w.h.decisions.append({"x": 1})
    bus.publish(Ev.ORDER, Event(Ev.ORDER, 0.0, "o2", 0, {"items": {}}))
    assert w.h.decisions == []


def test_recover_config_default_off():
    c = SystemConfig().recover
    assert isinstance(c, RecoverConfig) and not c.enabled and not c.llm and c.timeout_s == 8.0
