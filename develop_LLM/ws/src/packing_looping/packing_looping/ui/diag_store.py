"""개발자 탭: `/looping/diag` 를 최근 몇십 초 쌓고, 멈춤 사건이 오면 직전 몇 초를 '사건 기록' 으로 붙잡아
무엇이 먼저 나빠졌는지 순위를 매긴다 (원인 카드). ROS · DB 없음 (시험 가능). 수치는 전부 튜닝 값.

멈춤 사건 (`/looping/event`):
  stage    → PAUSED · REOBSERVE · SAFETY_STOP · FAILED, 또는 CHECK_NEXT 로 '다시 찾기'
  verdict  → PAUSE_AND_OBSERVE · SAFETY_STOP
  finished → DONE 이 아니거나 '부분 완료'
같은 멈춤이 여러 사건으로 겹쳐 오면 merge_s 안은 한 사건으로 묶는다.
"""
from __future__ import annotations

import socket
import threading
import time
import uuid
from collections import deque
from typing import Callable

STOP_STAGES = {"PAUSED", "REOBSERVE", "SAFETY_STOP", "FAILED"}
STOP_MODES = {"PAUSE_AND_OBSERVE", "SAFETY_STOP"}


def _get(d: dict, path: str):
    for k in path.split("."):
        if not isinstance(d, dict):
            return None
        d = d.get(k)
    return d


def _num(x):
    return x if isinstance(x, (int, float)) and not isinstance(x, bool) else None


# (키, 사람 말, 값 꺼내기, 넘었나) — 순서 = 같은 시각에 넘었을 때 우선순위
RULES: list[tuple[str, str, Callable[[dict], object], Callable[[object], bool]]] = [
    ("slow_call", "두산 호출 느림 (그리퍼 통신 등)", lambda d: (_get(d, "loop.slow_calls") or [None])[0],
     lambda v: v is not None),
    ("tick", "지휘 주기 느림 (> 200 ms)", lambda d: _num(_get(d, "loop.tick_max_ms")), lambda v: v is not None and v > 200),
    ("pose_age", "로봇 자세 늦음 (> 0.2 s)", lambda d: _num(_get(d, "judge.pose_age_s")),
     lambda v: v is not None and v > 0.2),
    ("feed", "장면 넣기 느림 (> 67 ms)", lambda d: _num(_get(d, "perc.feed_max_ms")), lambda v: v is not None and v > 67),
    ("scene_age", "장면 늦음 (> 0.5 s, 관측 공백)", lambda d: _num(_get(d, "perc.scene_age_s")),
     lambda v: v is not None and v > 0.5),
    ("edge", "대상이 화면 끝에 걸려 못 잼", lambda d: next((x for x in (_get(d, "perc.excluded") or [])
                                                     if "가장자리" in str(x)), None), lambda v: v is not None),
]


def rank(samples: list[dict]) -> list[dict]:
    """규칙마다 처음 넘은 시각 → 이른 순 (같으면 RULES 순서)."""
    out = []
    for order, (key, label, get, bad) in enumerate(RULES):
        for d in samples:
            v = get(d)
            if bad(v):
                out.append({"key": key, "label": label, "first_t": d.get("t"), "value": v, "_o": order})
                break
    out.sort(key=lambda r: (r["first_t"] if r["first_t"] is not None else float("inf"), r["_o"]))
    for r in out:
        r.pop("_o")
    return out


def is_stop_event(ev: dict) -> bool:
    kind, d = ev.get("kind"), ev.get("data") or {}
    if kind == "stage":
        to = d.get("to")
        if d.get("from") == to:                               # 같은 단계 안 소식 (기다리는 중 등) 은 새 멈춤 아님
            return False
        return to in STOP_STAGES or (to == "CHECK_NEXT" and "다시 찾기" in str(d.get("why", "")))
    if kind == "verdict":
        return d.get("mode") in STOP_MODES
    if kind == "finished":
        return d.get("stage") != "DONE" or "부분" in str(d.get("why", ""))
    return False


class DiagStore:
    def __init__(self, keep_s: float = 30.0, window_s: float = 5.0, merge_s: float = 2.0, keep_incidents: int = 20,
                 clock: Callable[[], float] = time.time, on_incident: Callable[[dict], None] | None = None,
                 software: str = ""):
        self.keep_s, self.window_s, self.merge_s = keep_s, window_s, merge_s
        self.clock, self.on_incident, self.software = clock, on_incident, software
        self._lock = threading.Lock()
        self._s: deque[dict] = deque()
        self._stage_log: deque[dict] = deque(maxlen=10)
        self._inc: deque[dict] = deque(maxlen=keep_incidents)
        self.host = socket.gethostname()

    # ---------------------------------------------------------------- 받기
    def add(self, d: dict) -> None:
        if not isinstance(d, dict):
            return
        d = {**d, "t": d.get("t") or self.clock()}
        with self._lock:
            self._s.append(d)
            while self._s and d["t"] - self._s[0]["t"] > self.keep_s:
                self._s.popleft()

    def on_event(self, ev: dict) -> dict | None:
        """멈춤 사건이면 사건 기록을 만들거나(merge_s 안이면) 이어 붙인다. 만든 기록을 돌려줌."""
        if not isinstance(ev, dict):
            return None
        now = self.clock()
        d = ev.get("data") or {}
        if ev.get("kind") == "stage" and d.get("from") != d.get("to"):
            with self._lock:
                self._stage_log.append({"t": now, "from": d.get("from"), "to": d.get("to"), "why": d.get("why", "")})
        if not is_stop_event(ev):
            return None
        trig = {"kind": ev.get("kind"), "from": d.get("from"), "to": d.get("to") or d.get("stage") or d.get("mode"),
                "why": d.get("why") or d.get("reason") or "", "t": now}
        with self._lock:
            last = self._inc[-1] if self._inc else None
            if last is not None and now - last["wall_time"] <= self.merge_s:
                last["triggers"].append(trig)
                return None
            samples = [s for s in self._s if now - s["t"] <= self.window_s]
            latest = samples[-1] if samples else {}
            ranked = rank(samples)
            inc = {"incident_id": uuid.uuid4().hex, "wall_time": now,
                   "wall_iso": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(now)),
                   "order_id": ev.get("order_id", ""), "plan_version": ev.get("plan_version", 0),
                   "item_id": _get(latest, "plan.item"), "trigger": trig, "triggers": [trig],
                   "suspect": ranked[0] if ranked else None, "ranked": ranked, "window_s": self.window_s,
                   "samples": samples, "stage_log": list(self._stage_log), "host": self.host,
                   "software": self.software}
            self._inc.append(inc)
        if self.on_incident is not None:
            self.on_incident(inc)
        return inc

    # ---------------------------------------------------------------- 내보내기
    def latest(self) -> dict | None:
        with self._lock:
            return self._s[-1] if self._s else None

    def series(self, since: float = 0.0) -> list[dict]:
        with self._lock:
            return [s for s in self._s if s["t"] > since]

    def incidents(self) -> list[dict]:
        """최근 사건 (새 것 먼저, 진단 열은 빼고 — 펼칠 때 incident() 로)."""
        with self._lock:
            return [{k: v for k, v in i.items() if k != "samples"} for i in reversed(self._inc)]

    def incident(self, incident_id: str) -> dict | None:
        with self._lock:
            return next((i for i in self._inc if i["incident_id"] == incident_id), None)
