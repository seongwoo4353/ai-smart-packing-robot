"""느린 계산(계획)을 제어 주기 밖에서 돌리는 실행기. 결과는 반드시 지휘 스레드에서 적용한다.

InlineRunner  바로 계산하고 바로 결과 적용 (가상 · 시험: 결정적, 재현 가능)
ThreadRunner  계산은 작업 스레드 하나에서. 결과 적용은 deliver(fn) 로 지휘 스레드에 넘긴다 (RosBus.post_fn).
              아직 시작 안 한 옛 작업은 새 작업이 오면 버린다 (같은 종류는 최신만 의미가 있음: 계획 버전).

오래된 결과 거르기는 받는 쪽(PlannerWorker)이 한다: 요청할 때의 order_id · plan_version 과 '지금 원하는 버전'이 다르면 버림.
"""
from __future__ import annotations

import queue
import threading
from typing import Any, Callable


class InlineRunner:
    def submit(self, fn: Callable[[], Any], done: Callable[[Any], None]) -> None:
        try:
            r = fn()
        except Exception as e:          # 계산 오류도 결과로 (지휘가 계획 실패로 다룸)
            r = e
        done(r)

    def close(self) -> None:
        pass


class ThreadRunner:
    def __init__(self, deliver: Callable[[Callable[[], None]], None], name: str = "plan"):
        self.deliver = deliver
        self._q: queue.Queue = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self.dropped = 0                 # 시작 전에 새 작업에 밀려 버린 수
        self._t = threading.Thread(target=self._loop, name=f"packing_looping-{name}", daemon=True)
        self._t.start()

    def submit(self, fn, done) -> None:
        while True:
            try:
                self._q.put_nowait((fn, done))
                return
            except queue.Full:
                try:
                    self._q.get_nowait()       # 아직 시작 안 한 옛 작업 버림
                    self.dropped += 1
                except queue.Empty:
                    pass

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                fn, done = self._q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                r = fn()
            except Exception as e:
                r = e
            self.deliver(lambda done=done, r=r: done(r))

    def close(self) -> None:
        self._stop.set()
