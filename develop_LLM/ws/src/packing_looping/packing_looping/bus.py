"""이벤트 버스.

Bus 는 인터페이스다. 시뮬 · 시험은 InProcBus(동기 · 한 줄 대기열 · 재현 가능),
실물은 나중에 RosBus(토픽 = 사건 종류)로 같은 인터페이스를 구현해 끼운다.

InProcBus 규칙
  - publish 는 대기열에 넣는다. 처리 중에 또 publish 하면 지금 처리가 끝난 뒤 순서대로 처리한다(재진입 없음).
    → 같은 입력이면 항상 같은 순서 · 같은 결과 (6장 '같은 시나리오 재생 비교'의 전제)
  - Event 에는 seq 를 매기고 log 에 남긴다 (재생 · 디버깅용).
  - 구독자 예외는 삼키지 않는다: 시험에서 바로 드러나야 한다.
"""
from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import replace
from typing import Callable, Protocol

from .contracts import Event

Handler = Callable[[object], None]


class Bus(Protocol):
    def publish(self, topic: str, msg: object) -> None: ...
    def subscribe(self, topic: str, cb: Handler) -> None: ...


class InProcBus:
    def __init__(self) -> None:
        self._subs: dict[str, list[Handler]] = defaultdict(list)
        self._q: deque[tuple[str, object]] = deque()
        self._busy = False
        self._seq = 0
        self.log: list[tuple[str, object]] = []

    def subscribe(self, topic: str, cb: Handler) -> None:
        self._subs[topic].append(cb)

    def publish(self, topic: str, msg: object) -> None:
        if isinstance(msg, Event):
            self._seq += 1
            msg = replace(msg, seq=self._seq)
        self._q.append((topic, msg))
        if self._busy:
            return
        self._busy = True
        try:
            while self._q:
                tp, m = self._q.popleft()
                self.log.append((tp, m))
                for cb in list(self._subs.get(tp, ())):
                    cb(m)
        except Exception:
            self._q.clear()                # 남은 사건을 다음 publish 때 엉뚱하게 처리하지 않게
            raise
        finally:
            self._busy = False

    def kinds(self) -> list[str]:
        """기록된 토픽 순서 (시험용)."""
        return [tp for tp, _ in self.log]
