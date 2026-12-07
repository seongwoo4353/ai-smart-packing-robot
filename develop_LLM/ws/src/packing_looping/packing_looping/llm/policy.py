"""정책 작업자: DECIDE_REQ → Harness(코드 규칙 → LLM → 안전 기본값) → DECISION.

LLM 은 '느린 작업 층' (설계 6장): 예외 사건 때만 한 번 부르고, 실시간 제어 루프에는 들어가지 않는다.
InProcBus 에서는 동기로 돌지만, 실물(RosBus)에서는 이 작업자를 별도 노드 · 스레드로 두면 지휘가 막히지 않는다.
LLM 은 허용 목록(ALLOWED) 안의 행동 이름만 고를 수 있고, 안전 정지 해제 · 좌표 생성 권한은 없다.
"""
from __future__ import annotations

from typing import Callable

from ..bus import Bus
from ..contracts import Ev, Event
from .harness import Event as HEvent
from .harness import Harness, HarnessConfig, LLMDecider


class PolicyWorker:
    def __init__(self, bus: Bus, clock: Callable[[], float], decider: LLMDecider | None = None,
                 cfg: HarnessConfig = HarnessConfig()):
        self.bus, self.clock = bus, clock
        self.h = Harness(decider, cfg)
        bus.subscribe(Ev.DECIDE_REQ, self._on_req)

    def _on_req(self, ev: Event) -> None:
        r = ev.data
        dec = self.h.handle(HEvent(r["kind"], r["item"], r["attempt"], data=dict(r.get("data", {}))))
        self.bus.publish(Ev.DECISION, Event(Ev.DECISION, self.clock(), ev.order_id, ev.plan_version,
                                            {"action": dec.action, "by": dec.by, "reason": dec.reason,
                                             "kind": r["kind"], "item": r["item"]}))
