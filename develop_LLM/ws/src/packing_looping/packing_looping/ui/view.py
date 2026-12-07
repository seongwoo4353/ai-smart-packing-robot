"""화면 상태: 노드가 보내는 메시지(JSON 문자열)를 받아 '지금 화면에 보일 것' 하나로 접는다. ROS · FastAPI 없음.

받는 것 (server.py 의 다리 노드가 그대로 넘김)
  on_info     /looping/info      실행 환경 · 상품 · 상자 (래치)
  on_event    /looping/event     지휘 사건 (kind: stage · verdict · decision · finished · exec_step · step_done · verify_*)
  on_preview  /looping/preview   계획 미리 보기 (상자 안 자리 포함)
  on_mode     /looping/mode      모드 명령 (감시 주기마다) — 끊기면 화면도 '정지'로 본다 (데드맨과 같은 뜻)
  on_alert    /alert             기존 알림 형식 {"kind","text","order_id","code"}
  on_safety   /looping/safety    누가 눌렀든 안전 입력 (stop · release) — 해제 여부는 지휘가 사건으로 안 알려 줌
  on_stt      /stt/text          음성 인식 문장 (voice_processing 과 같은 토픽)
  on_response /response          음성 응답 JSON {"kind", "text", "order"}
  note        화면에서 한 일 (주문 보냄 · 확인 등)

rev 는 무엇이든 바뀔 때마다 1 씩 오른다. 화면(SSE)은 rev 가 바뀌면 snapshot() 을 보낸다.
"""
from __future__ import annotations

import json
import threading
import time
from collections import deque
from typing import Callable

WATCH = {"EXECUTE", "VERIFY"}
PHASE_KO = {"carrying": "물체를 적재 중", "place_verify": "놓임 확인 중", "reobserve_before_next_pick": "다음 물체 위치 확인 중",
            "pick": "집으러 가는 중", "relocate": "다시 찾는 중 (바로 위 → 작업대 전체 → 가장자리)"}
IDLE_STAGES = {"READY", "WAIT_CONFIRM", "DONE", "CANCELLED", "FAILED"}   # 작업이 없어 멈춰 둔 단계 (일시 정지는 아님)                          # 물건을 다루는 중인 단계
EXCEPT = {"PAUSED", "REOBSERVE", "REPLAN"}
STOPPED_MODES = {"PAUSE_AND_OBSERVE", "REPLAN", "SAFETY_STOP"}
LEVEL_OF_STAGE = {"DONE": "ok", "FAILED": "err", "CANCELLED": "warn", "SAFETY_STOP": "err",
                  "PAUSED": "warn", "REOBSERVE": "warn", "REPLAN": "warn"}


def _loads(s) -> dict:
    if isinstance(s, dict):
        return s
    try:
        d = json.loads(s)
    except (TypeError, ValueError):
        return {}
    return d if isinstance(d, dict) else {}


BOX_DECISION_KO = {"same": "그대로", "follow": "이동 따라감", "too_far": "크게 밀림", "not_found": "못 찾음",
                   "wrong_box": "다른 상자", "tilted": "기울어짐", "out_of_reach": "놓을 자리가 범위 밖"}


class LoopView:
    def __init__(self, clock: Callable[[], float] = time.time, mode_stale_s: float = 1.0, log_len: int = 300):
        self.clock, self.mode_stale_s = clock, mode_stale_s
        self._lock = threading.Lock()
        self.rev = 0
        self._log: deque[dict] = deque(maxlen=log_len)
        self._seq = 0
        self.info: dict | None = None
        self.box_log: dict = {"lines": [], "moves": 0}   # 상자 찾기 기록 (최근 20, 새 것 위) · 이번 주문 이동 횟수
        self.stage, self.stage_why, self.order_id, self.plan_version = "READY", "", "", 0
        self.needs_human = False
        self.release_on_resume = False
        self.phase = ""                                # carrying · place_verify · reobserve_before_next_pick · pick
        self.search_locked = False                     # 파지 ~ 놓임 확인: 능동 탐색 잠금
        self.unconfirmed: dict[str, str] = {}          # 위치 확인 불가로 뺀 물건 → 사유
        self.plan: dict | None = None
        self.item_state: dict[str, str] = {}           # item_id → wait · now · verify · done · fixed · bad
        self.current: str = ""
        self.mode: dict | None = None
        self.mode_at = 0.0
        self.verdict: dict | None = None
        self.decision: dict | None = None
        self.finished: dict | None = None
        self.alert: dict | None = None
        self.safety_input = ""                         # "" · stop · release (마지막 안전 입력)
        # 음성 대화 (최근 40줄). listen = 음성 노드의 '듣는 중' 마지막 줄 (소리 크기 · 호출어 점수, 계속 덮어씀)
        self.talk: dict = {"stt": "", "say": "", "lines": [], "at": None, "listen": "", "listen_at": None}
        self.manual: dict = {"teach": False, "busy": "", "last": "", "ok": None}   # 수동 조작 (홈 · 직접교시)

    # ================================================================ 받기
    def on_info(self, s) -> None:
        d = _loads(s)
        if not d:
            return
        with self._lock:
            self.info = d
            self._add("info", f"노드 연결: {d.get('world', '?')} · armed={d.get('armed')} · "
                              f"상품 {len(d.get('products', []))}종 · 상자 {len(d.get('boxes', []))}개", "info")

    def on_mode(self, s) -> None:
        d = _loads(s)
        if not d.get("mode"):
            return
        with self._lock:
            prev = (self.mode or {}).get("mode")
            self.mode = {k: d.get(k) for k in ("mode", "max_speed", "order_id", "plan_version", "ttl", "target_track")}
            self.mode_at = self.clock()
            self.rev += 1
            if prev is not None and prev != d["mode"] and self.stage in WATCH:   # 작업 밖 정지는 정상이라 안 적음
                self._add("mode", f"모드 {prev} → {d['mode']}", "warn" if d["mode"] != "CONTINUE" else "info")

    def on_preview(self, s) -> None:
        d = _loads(s)
        if "items" not in d:
            return
        with self._lock:
            self.plan = d
            old = self.item_state
            self.item_state = {it["item_id"]: ("fixed" if it.get("fixed") else
                                               ("done" if old.get(it["item_id"]) == "done" else "wait"))
                               for it in d["items"]}
            self.current = ""
            self.order_id, self.plan_version = d.get("order_id", self.order_id), int(d.get("version", 0))
            n = sum(1 for it in d["items"] if not it.get("fixed"))
            self._add("preview", f"계획 v{self.plan_version}: {d.get('box_id')} 상자 · 놓을 물건 {n}개", "info")

    def on_alert(self, s) -> None:
        d = _loads(s)
        if not d.get("text"):
            return
        with self._lock:
            self.alert = {**d, "wall": self.clock()}
            lvl = "ok" if d.get("code") == "ORDER_DONE" else ("err" if d.get("kind") in ("plan_failed",) else "info")
            self._add("alert", d["text"], lvl)

    def on_safety(self, s) -> None:
        cmd = str(s).strip().lower()
        if cmd not in ("stop", "release"):
            return
        with self._lock:
            self.safety_input = cmd
            self._add("safety", "안전 정지 입력" if cmd == "stop" else "안전 해제 입력 (재개 승인은 따로)",
                      "err" if cmd == "stop" else "warn")

    def on_stt(self, s) -> None:
        text = str(s).strip()
        if not text:
            return
        with self._lock:
            self.talk["stt"], self.talk["at"] = text, self.clock()
            self.talk["lines"] = (self.talk["lines"] + [{"who": "me", "text": text, "wall": self.clock()}])[-40:]
            self.rev += 1

    def on_response(self, s) -> None:
        d = _loads(s)
        text = d.get("text") if d else str(s).strip()
        if not text:
            return
        with self._lock:
            self.talk["say"], self.talk["at"] = text, self.clock()
            self.talk["lines"] = (self.talk["lines"] + [{"who": "bot", "text": text, "kind": d.get("kind", ""),
                                                        "wall": self.clock()}])[-40:]
            self.rev += 1

    # 음성 노드 자체 로그 (/rosout, 노드 이름 voice_order). STT · 대답과 겹치는 줄은 뺌 (말풍선으로 이미 보임)
    VOICE_SKIP = ("STT:", "[TTS]", "[말하기]", "선반 위 수량 갱신")      # 수량은 5 s 마다 와서 뺌

    def on_voice_log(self, level: int, text: str) -> None:
        t = str(text or "").strip()
        if not t or t.startswith(self.VOICE_SKIP):
            return
        with self._lock:
            if t.startswith("듣는 중"):
                self.talk["listen"], self.talk["listen_at"] = t, self.clock()
            else:
                lv = "err" if level >= 40 else "warn" if level >= 30 else "info"
                self.talk["lines"] = (self.talk["lines"] + [{"who": "log", "text": t, "level": lv,
                                                            "wall": self.clock()}])[-40:]
                self.talk["at"] = self.clock()
            self.rev += 1

    def note(self, text: str, level: str = "ui") -> None:
        with self._lock:
            self._add("ui", text, level)

    def on_event(self, s) -> None:
        ev = _loads(s)
        kind, data = ev.get("kind"), ev.get("data")
        if not kind:
            return
        with self._lock:
            h = getattr(self, f"_ev_{kind}", None)
            if h is not None:
                h(ev, data if data is not None else {})
                self.rev += 1

    # ---------------------------------------------------------------- 사건별
    def _ev_stage(self, ev, d) -> None:
        to, why = d.get("to", self.stage), d.get("why", "")
        self.order_id = ev.get("order_id") or self.order_id
        self.plan_version = ev.get("plan_version", self.plan_version)
        human = bool(d.get("needs_human", "사람 확인" in why))
        self.release_on_resume = bool(d.get("release_on_resume", False))
        self.box_ok = bool(d.get("box_ok", False))
        self.phase = d.get("phase", "") or ""
        self.unconfirmed = dict(d.get("unconfirmed") or self.unconfirmed)
        for iid in self.unconfirmed:
            self.item_state[iid] = "unconfirmed"
        if d.get("from") == to:                          # 같은 단계 안 소식 (사람 확인 필요 등)
            self.stage_why = why
            self.needs_human = human
            self._add("stage", f"{to}: {why}", "warn" if self.needs_human else "info")
            return
        if to == "PERCEIVE" and d.get("from") in ("READY", "DONE", "CANCELLED", "FAILED"):
            self._new_order()
        self.stage, self.stage_why, self.needs_human = to, why, human
        if to != "SAFETY_STOP":
            self.safety_input = "" if self.safety_input == "release" else self.safety_input
        if to == "CHECK_NEXT" and d.get("item"):
            self.current = d["item"]
        if to == "VERIFY" and self.current:
            self.item_state[self.current] = "verify"
        if to in EXCEPT | {"SAFETY_STOP"} and self.current and self.item_state.get(self.current) in ("now", "held", "verify"):
            self.item_state[self.current] = "wait"       # 다시 계획 · 확인할 물건
        self._add("stage", f"{d.get('from')} → {to}" + (f": {why}" if why else ""), LEVEL_OF_STAGE.get(to, "info"))

    def _ev_picked(self, ev, d) -> None:
        iid = (d.get("step") or {}).get("item_id", self.current)
        if iid and not d.get("resumed"):
            self.item_state[iid] = "held"
            self._add("step", f"{iid} 집어 듦 → 집기 직후 확인", "info")

    def _ev_grasp_ok(self, ev, d) -> None:
        self._add("step", f"{(d.get('step') or {}).get('item_id', '')} 집기 확인: {d.get('why', '')}", "ok")

    def _ev_grasp_bad(self, ev, d) -> None:
        iid = (d.get("step") or {}).get("item_id", self.current)
        self.item_state[iid] = "bad"
        self._add("step", f"{iid} 집기 확인 실패: {d.get('why', '')}", "err")

    def _ev_search_lock(self, ev, d) -> None:
        self.search_locked = bool(d.get("locked"))
        if self.search_locked and self.stage == "EXECUTE":
            self.phase = "carrying"
        self._add("step", (f"{d.get('item', '')} 들고 감 — 놓임 확인까지 탐색 이동 안 함" if self.search_locked
                           else f"{d.get('item', '')} 탐색 잠금 해제 ({d.get('why', '')})"), "info")

    def _ev_check_ok(self, ev, d) -> None:
        iid = (d.get("step") or {}).get("item_id", "")
        n = d.get("looks", 0)
        self._add("step", f"{iid} 위치 확인됨: {d.get('why', '')}" + (f" (시점 이동 {n}번)" if n else " (이동 없음)"), "ok")

    def _ev_check_fail(self, ev, d) -> None:
        iid = (d.get("step") or {}).get("item_id", "")
        self._add("step", f"{iid} 위치 확인 불가: {d.get('why', '')}", "warn")

    def _ev_search_done(self, ev, d) -> None:
        self._add("step", (f"가장자리 {d.get('product', '')} 다시 봄 → 재계획" if d.get("found")
                           else f"가장자리 물체 확인 못 함: {d.get('why', '')}"), "info" if d.get("found") else "warn")

    def _ev_exec_step(self, ev, d) -> None:
        iid = d.get("item_id", "")
        self.current = iid
        if iid:
            self.item_state[iid] = "now"
        self._add("step", f"{iid} 집어 놓기 시작", "info")

    def _ev_step_done(self, ev, d) -> None:
        iid = (d.get("step") or {}).get("item_id", self.current)
        if d.get("ok"):
            self._add("step", f"{iid} 동작 끝 → 놓임 확인", "info")
        else:
            self.item_state[iid] = "bad"
            self._add("step", f"{iid} 동작 실패: {d.get('why', '')}", "err")

    def _ev_verify_ok(self, ev, d) -> None:
        iid = d.get("item_id", self.current)
        self.item_state[iid] = "done"
        self.current = ""
        self._add("step", f"{iid} 놓임 확인", "ok")

    def _ev_verify_bad(self, ev, d) -> None:
        iid = d.get("item_id", self.current)
        self.item_state[iid] = "bad"
        self._add("step", f"{iid} 놓임 확인 실패", "err")

    def _ev_verdict(self, ev, d) -> None:
        self.verdict = {k: d.get(k) for k in ("mode", "reason", "item_id", "max_speed")}
        self.verdict["wall"] = self.clock()
        m = d.get("mode", "")
        self._add("verdict", f"감시 판정 {m}" + (f": {d.get('reason')}" if d.get("reason") else "")
                  + (f" ({d.get('item_id')})" if d.get("item_id") else ""),
                  "info" if m == "CONTINUE" else ("err" if m == "SAFETY_STOP" else "warn"))

    def _ev_decision(self, ev, d) -> None:
        self.decision = {**d, "wall": self.clock()}
        self._add("decision", f"정책 판단: {d.get('action')} ({d.get('by', '?')})"
                  + (f" — {d.get('reason')}" if d.get("reason") else ""), "llm")

    def _ev_finished(self, ev, d) -> None:
        self.finished = {**d, "order_id": ev.get("order_id", ""), "wall": self.clock()}
        self.current = ""

    def _ev_manual(self, ev, d) -> None:
        """노드 수동 조작 결과 {cmd, ok, why, teach, busy}."""
        self.manual = {"teach": bool(d.get("teach", self.manual.get("teach"))), "busy": d.get("busy", "") or "",
                       "last": f"{d.get('cmd', '')}: {d.get('why', '')}", "ok": d.get("ok")}
        self._add("manual", f"수동 조작 {d.get('cmd', '')} → {'됨' if d.get('ok') else '안 됨'}: {d.get('why', '')}",
                  "ok" if d.get("ok") else "warn")

    def _ev_preview(self, ev, d) -> None:      # /looping/event 의 preview 는 /looping/preview 로 따로 받음
        pass

    def _new_order(self) -> None:
        self.plan, self.item_state, self.current = None, {}, ""
        self.verdict = self.decision = self.finished = None
        self.needs_human = self.release_on_resume = self.box_ok = False
        self.phase, self.search_locked, self.unconfirmed = "", False, {}
        self.safety_input = ""
        self.box_log = {"lines": [], "moves": 0}

    def _ev_box_event(self, ev, d) -> None:
        """상자 찾기 기록 한 건 (docs/2026-12-03-상자찾기-설계.md E). 요약은 줄 대신 이동 횟수만."""
        if d.get("when") == "summary":
            self.box_log["moves"] = int(d.get("moves", self.box_log["moves"]))
            return
        wall = d.get("wall_time")
        t = time.strftime("%H:%M:%S", time.localtime(float(wall))) if wall else ""
        line = {"t": t, "when": d.get("when", ""), "step": d.get("step"), "decision": d.get("decision", ""),
                "from": d.get("from_pose"), "to": d.get("to_pose"), "delta": d.get("delta"), "why": d.get("why", "")}
        self.box_log["lines"] = [line] + self.box_log["lines"][:19]
        self.box_log["moves"] = int(d.get("move_count", self.box_log["moves"]))
        if d.get("decision") not in ("same", None, ""):
            lvl = "info" if d.get("decision") == "follow" else "warn"
            self._add("box", f"상자 {BOX_DECISION_KO.get(d.get('decision'), d.get('decision'))}: {d.get('why', '')}", lvl)

    def _add(self, kind: str, text: str, level: str) -> None:
        self._seq += 1
        self.rev += 1
        self._log.append({"seq": self._seq, "wall": self.clock(), "kind": kind, "text": text, "level": level})

    # ================================================================ 내보내기
    def mode_alive(self) -> bool:
        return self.mode is not None and self.clock() - self.mode_at <= self.mode_stale_s

    def snapshot(self, log_since: int = 0) -> dict:
        with self._lock:
            alive = self.mode_alive()
            mode = dict(self.mode or {})
            mode.update(alive=alive, age_s=round(self.clock() - self.mode_at, 2) if self.mode else None)
            effective = mode.get("mode") if alive else "NO_SIGNAL"
            if alive and self.stage in IDLE_STAGES and effective == "PAUSE_AND_OBSERVE":
                effective = "IDLE"                         # 작업 밖: 감시가 단계 하한으로 멈춰 둔 것 (이상 아님)
            moving_ok = alive and effective in ("CONTINUE", "SLOW") and self.stage in WATCH | {"PERCEIVE"}
            items = []
            for it in (self.plan or {}).get("items", []):
                items.append({**it, "state": self.item_state.get(it["item_id"], "wait")})
            todo = [i for i in items if not i.get("fixed")]
            return {
                "rev": self.rev, "info": self.info,
                "stage": self.stage, "stage_why": self.stage_why, "order_id": self.order_id,
                "plan_version": self.plan_version, "needs_human": self.needs_human,
                "release_on_resume": self.release_on_resume,
                "phase": self.phase, "phase_ko": PHASE_KO.get(self.phase, ""), "search_locked": self.search_locked,
                "unconfirmed": dict(self.unconfirmed),
                "plan": {**{k: v for k, v in self.plan.items() if k != "items"}, "items": items} if self.plan else None,
                "progress": {"done": sum(1 for i in todo if i["state"] == "done"), "total": len(todo),
                             "current": self.current},
                "mode": mode, "effective_mode": effective, "moving_ok": moving_ok,
                "stopped": effective in STOPPED_MODES | {"NO_SIGNAL", "IDLE"},
                "verdict": self.verdict, "decision": self.decision, "finished": self.finished, "alert": self.alert,
                "safety": {"stage": self.stage == "SAFETY_STOP", "input": self.safety_input},
                "actions": self._actions(),
                "talk": {**self.talk, "lines": list(self.talk["lines"])},
                "manual": dict(self.manual),
                "box_log": {"lines": [dict(x) for x in self.box_log["lines"]], "moves": self.box_log["moves"]},
                "log": [e for e in self._log if e["seq"] > log_since],
            }

    def _actions(self) -> dict:
        """지금 누를 수 있는 버튼 (지휘 상태표와 같은 조건 — 눌러도 지휘가 무시할 버튼은 끈다)."""
        st = self.stage
        idle = st in ("READY", "DONE", "CANCELLED", "FAILED")
        teach = bool(self.manual.get("teach"))
        return {
            "order": idle and self.info is not None and not teach,
            # 안전 정지가 걸려 있으면 노드가 홈을 거절함 (12-02 실물: 정지 → 취소 뒤 홈이 조용히 안 됨) → 해제 먼저
            "home": idle and not teach and not self.manual.get("busy") and self.safety_input != "stop",
            "teach_on": idle and not teach and not self.manual.get("busy"),
            "teach_off": teach,
            "open": idle and not teach and not self.manual.get("busy"),
            "confirm": st == "WAIT_CONFIRM",
            "cancel": not idle,
            "pause": st in ("PERCEIVE", "PLAN", "CHECK_NEXT", "EXECUTE", "VERIFY", "BOX_CHECK", "REOBSERVE", "REPLAN")
                     and not self.needs_human,
            "resume": (st == "SAFETY_STOP" and self.safety_input == "release")
                      or (st in ("PAUSED", "REOBSERVE") and self.needs_human),
            "box_ok": st == "PAUSED" and self.needs_human and self.box_ok,
            "release": self.safety_input == "stop" or (st == "SAFETY_STOP" and self.safety_input != "release"),
        }
