"""지휘 하네스 (설계 3장 · 4.9).

예외 사다리의 L4 를 맡는다: 코드 규칙으로 정할 수 있는 사건은 코드가 바로 정하고, 애매한 사건만 LLM 을 부른다.
LLM 에는 사진 없이 짧은 상태 JSON + 허용 행동 목록만 준다. 허용 목록 밖 답 · 시간 초과 · 예산 초과 · 오류는
안전 기본값(SAFE_DEFAULT = 멈추고 사람에게 묻기)으로 바꾼다. LLM 호출은 complete(prompt) -> str 함수로 주입한다
(시험 = 가짜 함수, 실물 = openai_complete). 모든 판단은 decisions 에 남긴다 (DB Decision 컬렉션으로).
"""
from __future__ import annotations

import json
import os
import time
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout
from dataclasses import dataclass, field
from typing import Callable

SAFE_DEFAULT = "ask_human"

ALLOWED: dict[str, list[str]] = {
    "TARGET_GONE": ["skip_item", "reobserve_all", "ask_human"],
    "INTRUSION": ["wait_more", "reobserve_all", "register_new_item", "ask_human"],
    "GRASP_FAILED": ["alt_grasp", "put_back", "skip_item", "replan_remaining", "ask_human"],
    "PLACE_OFFSET": ["retry_place", "accept_and_replan", "abort", "ask_human"],
    "PLAN_UNKNOWN": ["extend_time", "split_boxes", "ask_human"],
    "T1_LOW_CONF": ["treat_as_safe", "ask_human"],
    "TARGET_MOVED": ["reobserve_all", "skip_item", "ask_human"],
    "NEW_OBJECT": ["track_as_obstacle", "register_new_item", "ask_human"],
    "SUSPECT_HIDDEN": ["look_after_pick", "reobserve_all", "ask_human"],
}

SYSTEM = (
    "너는 협동로봇 포장 시스템의 예외 판단 지휘자다. 계산(배치 · 좌표 · 경로)은 하지 않는다.\n"
    "상태를 보고 allowed 중 하나만 고른다. 확신이 없으면 ask_human.\n"
    '답은 JSON 한 줄만: {"action": "<allowed 중 하나>", "reason": "<한 문장>"}'
)


@dataclass
class Event:
    kind: str
    item: str = ""
    attempt: int = 1
    tried: list[str] = field(default_factory=list)
    data: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Decision:
    action: str
    by: str          # code · llm · fallback
    reason: str = ""
    step: str = ""   # 사다리에서 멈춘 칸 (STEPS). 화면이 '어느 갈래를 탔는지' 빛으로 보여 줄 때 씀


# 판단이 멈춘 칸 (UI 흐름도 노드 id 와 같음, pack_ui/orchestra.py)
STEPS = {
    "code": "코드 규칙이 정함",
    "no_llm": "LLM 없음 → 안전 기본값",
    "budget": "주문당 LLM 호출 예산 초과 → 안전 기본값",
    "tokens": "입력 토큰 상한 초과 → 안전 기본값",
    "timeout": "LLM 시간 초과 → 안전 기본값",
    "error": "LLM 답 형식 · 네트워크 오류 → 안전 기본값",
    "not_allowed": "허용 목록 밖 답 → 안전 기본값",
    "llm": "LLM 이 허용 목록 중 하나를 고름",
}


@dataclass(frozen=True)
class HarnessConfig:
    max_llm_calls: int = 6         # 주문 1건 예산
    llm_timeout_s: float = 8.0
    shift_ok_mm: float = 25.0      # d_L1
    yaw_ok_deg: float = 15.0       # ψ_L1
    eta: float = 0.5               # 4.4 잔차 감소율 하한
    intrusion_wait_s: float = 5.0  # T_wait
    max_prompt_tokens: int = 1500  # 4.9: 1회 입력 상한 (넘으면 LLM 안 부르고 안전 기본값)


def estimate_tokens(text: str) -> int:
    """토큰 수 어림 (모델마다 다름): 한글 · 영문 섞인 짧은 JSON 기준 UTF-8 바이트 / 3."""
    return max(1, len(text.encode("utf-8")) // 3)


class LLMDecider:
    def __init__(self, complete: Callable[[str], str]):
        self.complete = complete

    def prompt(self, state: dict) -> str:
        return SYSTEM + "\n상태:\n" + json.dumps(state, ensure_ascii=False, separators=(",", ":"))

    @staticmethod
    def parse(text: str) -> dict:
        start, end = text.find("{"), text.rfind("}")
        return json.loads(text[start:end + 1])


class Harness:
    def __init__(self, decider: LLMDecider | None, cfg: HarnessConfig,
                 on_decision: Callable[[dict], None] | None = None):
        self.decider = decider
        self.cfg = cfg
        self.on_decision = on_decision      # 판단 하나마다 기록 dict 를 넘김 (UI 실시간 표시용, 없어도 됨)
        self.llm_calls = 0
        self.decisions: list[dict] = []
        self._last_tokens, self._last_latency = 0, 0.0

    # ------------------------------------------------------------------ 코드 규칙
    def _by_code(self, ev: Event) -> Decision | None:
        c, d = self.cfg, ev.data
        if ev.kind == "USER_STOP":
            return Decision("stop", "code", "사용자 정지", "code")
        if ev.kind == "TARGET_MOVED":
            if d.get("shift_mm", 1e9) <= c.shift_ok_mm and abs(d.get("dyaw_deg", 1e9)) <= c.yaw_ok_deg \
                    and d.get("residual_drop", 1.0) >= c.eta:
                return Decision("update_target", "code", "작은 변위 → 목표 갱신", "code")
            return Decision("reobserve_region", "code", "큰 변위 → 그 영역 다시 인식", "code")
        if ev.kind == "TARGET_GONE" and ev.attempt <= 1:
            return Decision("reobserve_region", "code", "작업대 영역 다시 인식", "code")
        if ev.kind == "INTRUSION" and d.get("waited_s", 0.0) < c.intrusion_wait_s:
            return Decision("wait", "code", "멈추고 사라질 때까지 기다림", "code")
        if ev.kind == "GRASP_FAILED" and ev.attempt <= 1:
            return Decision("alt_grasp", "code", "제자리 내려놓고 다른 파지점 1회", "code")
        if ev.kind == "PLACE_OFFSET" and d.get("within_tol") and d.get("remaining_ok", True):
            return Decision("accept", "code", "허용치 안, 남은 계획 그대로 됨", "code")
        if ev.kind == "PLAN_UNKNOWN" and not d.get("largest_box"):
            return Decision("extend_time" if ev.attempt <= 1 else "next_box", "code", "한도 늘리기 · 다음 상자", "code")
        if ev.kind == "NEW_OBJECT" and not d.get("in_order"):
            return Decision("track_as_obstacle", "code", "주문에 없는 물건 → 피할 장애물로만 추적", "code")
        if ev.kind == "SUSPECT_HIDDEN" and d.get("lift_mm", 0.0) <= d.get("max_lift_mm", 80.0):
            return Decision("look_after_pick", "code", "위 물건을 먼저 집고 그 자리 다시 봄", "code")
        if ev.kind == "T1_LOW_CONF" and not d.get("affects_plan"):
            return Decision("treat_as_safe", "code", "안전 쪽 값으로 계획", "code")
        return None

    # ------------------------------------------------------------------ 입구
    def handle(self, ev: Event) -> Decision:
        self._last_tokens, self._last_latency = 0, 0.0
        dec = self._by_code(ev) or self._by_llm(ev)
        rec = {"event": ev.kind, "item": ev.item, "attempt": ev.attempt,
               "action": dec.action, "by": dec.by, "reason": dec.reason, "step": dec.step,
               "allowed": ALLOWED.get(ev.kind, [SAFE_DEFAULT]) if dec.by != "code" else [],
               "llm_calls": self.llm_calls, "data": ev.data,
               "prompt_tokens": self._last_tokens, "latency_s": round(self._last_latency, 3)}
        self.decisions.append(rec)
        if self.on_decision is not None:
            try:
                self.on_decision(rec)
            except Exception:       # 화면 쪽 오류가 판단을 막지 않게
                pass
        return dec

    def _by_llm(self, ev: Event) -> Decision:
        allowed = ALLOWED.get(ev.kind, [SAFE_DEFAULT])
        if self.decider is None:
            return Decision(SAFE_DEFAULT, "fallback", "LLM 없음", "no_llm")
        if self.llm_calls >= self.cfg.max_llm_calls:
            return Decision(SAFE_DEFAULT, "fallback", "LLM 예산 초과", "budget")
        state = {"event": ev.kind, "item": ev.item, "attempt": ev.attempt, "tried": ev.tried,
                 "data": ev.data, "allowed": allowed}
        prompt = self.decider.prompt(state)
        self._last_tokens = estimate_tokens(prompt)
        if self._last_tokens > self.cfg.max_prompt_tokens:
            return Decision(SAFE_DEFAULT, "fallback", f"입력 예산 초과 {self._last_tokens} 토큰", "tokens")
        self.llm_calls += 1
        t0 = time.monotonic()
        pool = ThreadPoolExecutor(max_workers=1)      # 호출마다 새로: 늦은 호출이 다음 호출을 막지 않게
        try:
            text = pool.submit(self.decider.complete, prompt).result(timeout=self.cfg.llm_timeout_s)
            ans = self.decider.parse(text)
        except FutureTimeout:
            return Decision(SAFE_DEFAULT, "fallback", f"LLM 시간 초과 {self.cfg.llm_timeout_s:.1f}s", "timeout")
        except Exception as e:      # 형식 오류 · 네트워크 오류
            return Decision(SAFE_DEFAULT, "fallback", f"LLM 오류: {type(e).__name__}", "error")
        finally:
            self._last_latency = time.monotonic() - t0
            pool.shutdown(wait=False)
        action = str(ans.get("action", ""))
        if action not in allowed:
            return Decision(SAFE_DEFAULT, "fallback", f"허용 목록 밖 답 '{action}'", "not_allowed")
        return Decision(action, "llm", f"{ans.get('reason', '')} ({time.monotonic() - t0:.1f}s)", "llm")


def openai_complete(model: str = "gpt-4o", max_tokens: int = 120) -> Callable[[str], str]:
    """실물용 complete: OPENAI_API_KEY 환경변수 (키는 출력 · 기록하지 않는다). openai 패키지는 이때만 import."""
    from openai import OpenAI
    client = OpenAI(api_key=os.environ["OPENAI_API_KEY"])

    def complete(prompt: str) -> str:
        sys_part, _, user_part = prompt.partition("\n상태:\n")
        r = client.chat.completions.create(model=model, max_tokens=max_tokens, temperature=0,
                                           response_format={"type": "json_object"},
                                           messages=[{"role": "system", "content": sys_part},
                                                     {"role": "user", "content": user_part}])
        return r.choices[0].message.content or ""
    return complete
