"""가상 데모 피드: 새 지휘(Conductor) 가상 주문 → struct · residual · order_done · decision 소식."""
import json
import time

import pytest

from pack_ui import structure
from pack_ui.feeds import DEMO_CASES, ConductorFeed, FlowBus


def run_fast(case):
    bus = FlowBus()
    fd = ConductorFeed(bus, case, speed=500.0)
    fd.start()
    fd.join(120)
    assert not fd.running
    return bus.since(0, limit=100000)


def test_feed_publishes_struct_residual_done():
    evs = run_fast("normal")
    kinds = [e["type"] for e in evs]
    assert "struct" in kinds and kinds.count("residual") == 3 and kinds.count("order_done") == 1
    done_at = kinds.index("order_done")
    assert done_at > max(i for i, k in enumerate(kinds) if k == "residual")       # 끝 소식은 잔차 다 뒤
    assert evs[-1]["type"] == "context" and evs[-1]["data"]["demo"] is False      # 맨 끝 = 데모 끝남 (실물 피드의 running 과 따로)
    assert all(set(e["impl"]) <= structure.ids()["impl"] for e in evs if e["type"] == "struct")
    assert set(evs[done_at]["data"]["stage_s"]) == {"scan", "plan", "pick_place", "fix"}
    assert evs[done_at]["data"]["success"] is True


def test_no_duplicate_consecutive_struct():
    s = [(tuple(e["impl"]), json.dumps(e["sub"], sort_keys=True), e.get("seg"), e.get("item"))
         for e in run_fast("normal") if e["type"] == "struct"]
    assert len(s) > 20 and all(a != b for a, b in zip(s, s[1:]))


def test_gone_llm_case_uses_llm_node():
    evs = run_fast("gone_llm")
    assert any("llm" in e["impl"] for e in evs if e["type"] == "struct")
    assert any(e["type"] == "decision" and e["data"]["by"] == "llm" for e in evs)


def test_stops_fast_mid_run():
    slow = ConductorFeed(FlowBus(), "normal", speed=0.5)
    slow.start()
    time.sleep(0.3)
    t0 = time.time()
    slow.stop(2.0)
    assert not slow.running and time.time() - t0 < 1.5


def test_cases_and_unknown_rejected():
    assert set(DEMO_CASES) == {"normal", "moved", "gone_llm", "push", "repick", "hidden"}
    with pytest.raises(ValueError):
        ConductorFeed(FlowBus(), "nope")


def test_slowing_down_mid_run_keeps_moving():
    """빠르게 돌다가 속도를 낮춰도 멈춘 듯 기다리지 않음 (바꾼 순간부터 새 속도로 이어 감)."""
    bus = FlowBus()
    fd = ConductorFeed(bus, "normal", speed=40.0)
    fd.start()
    time.sleep(0.6)
    fd.speed = 1.0                   # 화면 속도 막대 (/api/sim/speed)
    t_change = max(e.get("t") or 0 for e in bus.since(0, limit=100000) if e["type"] == "struct")
    time.sleep(1.5)
    t_after = max(e.get("t") or 0 for e in bus.since(0, limit=100000) if e["type"] == "struct")
    fd.stop(2.0)
    assert t_after > t_change
