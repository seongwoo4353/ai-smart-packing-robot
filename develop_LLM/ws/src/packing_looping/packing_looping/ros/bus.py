"""RosBus: 프로세스 안 버스(InProcBus) + ROS 다리. rclpy 없이도 시험할 수 있게 ROS 객체는 밖에서 주입한다.

지휘 · 감시 · 작업자는 한 스레드에서만 돈다 (재현성 · 경쟁 없음):
  - ROS 콜백(다른 스레드)은 post() 로 받은편지함에 넣기만 한다.
  - 노드 타이머(지휘 스레드)가 pump() 로 꺼내 버스에 publish 한다.
  - export(kind, send) 로 정한 사건은 JSON 으로 바꿔 ROS 토픽으로 내보낸다 (send 는 노드의 publisher).

pump 정책 (사건 우선 · 밀릴 때):
  - 한 번에 받은편지함을 다 꺼낸 뒤, 안전 정지 · 해제 · 취소 · 일시 정지(CRITICAL)를 먼저 (서로의 순서는 유지).
    이것들은 절대 버리지 않는다. 그다음 나머지를 도착 순서대로.
  - 같은 묶음 안 중복 확인 · 재개 · 일시 정지(COALESCE)는 첫 하나만 (두 번 눌러도 한 번).
  - 바깥 사건(post)이 max_keep 보다 많이 밀리면 오래된 것부터 버리고 dropped 에 센다 (CRITICAL · 작업 결과 post_fn 제외).
  - 노드는 매 주기 pump() 를 감시 · 동작 계산보다 먼저 부른다 → 사건이 주기 계산보다 먼저 반영.
"""
from __future__ import annotations

import json
import queue
from dataclasses import asdict, is_dataclass
from enum import Enum
from typing import Callable

from ..bus import InProcBus
from ..contracts import Ev, Event

CRITICAL = (Ev.SAFETY_STOP, Ev.SAFETY_RELEASE, Ev.CANCEL, Ev.PAUSE)
COALESCE = (Ev.CONFIRM, Ev.RESUME, Ev.PAUSE)


def encode(obj):
    """사건 · 데이터 → JSON 으로 바꿀 수 있는 값 (dataclass · Enum · tuple · numpy)."""
    if isinstance(obj, Enum):
        return obj.value
    if is_dataclass(obj) and not isinstance(obj, type):
        return {k: encode(v) for k, v in asdict(obj).items()}
    if isinstance(obj, dict):
        return {str(k): encode(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set, frozenset)):
        return [encode(v) for v in obj]
    if hasattr(obj, "tolist"):
        return obj.tolist()
    if isinstance(obj, float):
        return round(obj, 3)
    return obj


def to_json(kind: str, msg) -> str:
    d = encode(msg)
    if isinstance(d, dict):
        d.setdefault("kind", kind)
    return json.dumps(d, ensure_ascii=False)


class RosBus(InProcBus):
    def __init__(self, clock: Callable[[], float], max_keep: int = 100):
        super().__init__()
        self.clock = clock
        self.max_keep = max_keep
        self.dropped: list[str] = []                 # 밀려서 버린 바깥 사건 종류 (기록)
        self._inbox: queue.SimpleQueue = queue.SimpleQueue()

    # ---------------------------------------------------------------- ROS → 버스
    def post(self, kind: str, data: object = None, order_id: str = "") -> None:
        """어느 스레드에서 불러도 됨. 실제 처리는 pump() 때."""
        self._inbox.put((kind, data, order_id))

    def post_fn(self, fn: Callable[[], None]) -> None:
        """지휘 스레드에서 돌릴 함수 (예: 안전 정지 때 게이트 래치)."""
        self._inbox.put((None, fn, ""))

    def pump(self) -> int:
        batch = []
        while True:
            try:
                batch.append(self._inbox.get_nowait())
            except queue.Empty:
                break
        crit = [b for b in batch if b[0] in CRITICAL]
        rest = [b for b in batch if b[0] not in CRITICAL]
        ext = [i for i, b in enumerate(rest) if b[0] is not None]
        if len(ext) > self.max_keep:                 # 밀림: 오래된 바깥 사건부터 버림
            cut = set(ext[:len(ext) - self.max_keep])
            self.dropped += [rest[i][0] for i in sorted(cut)]
            rest = [b for i, b in enumerate(rest) if i not in cut]
        seen, n = set(), 0
        for kind, data, oid in crit + rest:
            if kind in COALESCE:
                if (kind, oid) in seen:
                    continue
                seen.add((kind, oid))
            n += 1
            if kind is None:
                data()
            else:
                self.publish(kind, Event(kind, self.clock(), oid, 0, data))
        return n

    # ---------------------------------------------------------------- 버스 → ROS
    def export(self, kind: str, send: Callable[[str], None]) -> None:
        self.subscribe(kind, lambda m, k=kind: send(to_json(k, m)))
