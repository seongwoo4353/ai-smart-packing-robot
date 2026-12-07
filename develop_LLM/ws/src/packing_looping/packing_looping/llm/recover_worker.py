"""복구 작업자: RECOVER_REQ → RecoverHarness.decide (실행기에서) → RECOVER_DECISION.

시뮬 · 시험 = InlineRunner (바로), 실물 = ThreadRunner(bus.post_fn) — LLM 을 기다리는 동안 지휘 · 감시 · 화면이 멈추지 않고,
답은 지휘 스레드에서 사건으로 나간다. 늦은 답 거르기는 받는 쪽(지휘)이 한다 (order_id · plan_version · 대기 중 물건).
"""
from __future__ import annotations

from typing import Callable

from ..bus import Bus
from ..contracts import Ev, Event
from ..jobs import InlineRunner
from .recover import RecoverDecision, RecoverHarness, RecoverReq, fallback


class RecoverWorker:
    def __init__(self, bus: Bus, clock: Callable[[], float], harness: RecoverHarness, runner=None):
        self.bus, self.clock, self.h = bus, clock, harness
        self.runner = runner or InlineRunner()
        bus.subscribe(Ev.RECOVER_REQ, self._on_req)
        bus.subscribe(Ev.ORDER, lambda ev: self.h.reset())

    def _on_req(self, ev: Event) -> None:
        d = ev.data
        req = RecoverReq(d["situation"], d.get("item", ""), int(d.get("attempt", 1)), bool(d.get("held", False)),
                         dict(d.get("facts") or {}), list(d.get("candidates") or []))
        seq = d.get("seq")
        self.runner.submit(lambda: self.h.decide(req), lambda dec: self._done(ev, req, dec, seq))

    def _done(self, ev: Event, req: RecoverReq, dec, seq=None) -> None:
        if not isinstance(dec, RecoverDecision):          # 판단기 안 오류도 안전 기본값으로
            dec = fallback(req, f"판단 오류: {type(dec).__name__}")
        self.bus.publish(Ev.RECOVER_DECISION, Event(
            Ev.RECOVER_DECISION, self.clock(), ev.order_id, ev.plan_version,
            {"action": dec.action, "item": dec.item, "by": dec.by, "reason": dec.reason,
             "situation": req.situation, "for_item": req.item, "seq": seq}))
