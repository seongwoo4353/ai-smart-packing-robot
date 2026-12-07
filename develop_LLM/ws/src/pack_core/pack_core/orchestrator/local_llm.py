"""로컬 LLM 으로 예외 판단 (미정 8) — 모델 자리만 비워 두고 나머지는 다 만든다.

왜 로컬인가: 지휘 LLM 은 '허용 행동 목록 중 하나 + 한 문장 이유' 만 고른다 (입력 1.5k 토큰 안, 출력 ~40 토큰).
  큰 모델이 필요 없고, 네트워크 · 비용 · 키 문제가 없으며, 지연을 로봇 안에서 잴 수 있다.

구조
  LocalModelSlot     모델을 끼우는 자리. generate(system, user, max_tokens, grammar) -> str 하나만 구현하면 된다.
  EmptySlot          지금 기본값 (비어 있음) → NotImplementedError → 하네스가 안전 기본값(ask_human)으로 바꿈
  allowed_grammar()  답을 {"action": <허용 목록 중 하나>, "reason": "..."} 로 묶는 GBNF 문법
                     (llama.cpp 계열은 문법으로 '목록 밖 답' 자체를 못 내게 할 수 있음, 아니면 하네스가 거름)
  local_complete()   하네스 LLMDecider 가 받는 complete(prompt) -> str 로 감쌈 (state 의 allowed 로 문법 생성)
  CachedComplete     같은 상황(사건 종류 · 허용 목록 · 거친 값) 은 이전 답을 다시 씀 → 호출 수 · 지연 줄임
  ChainComplete      여러 complete 를 차례로 (로컬 → 다른 로컬 · 클라우드). 앞이 실패하면 다음
  probe()            시작할 때 한 번 불러 지연 · 형식을 잼 → system_check · 하네스 시간 한도에 씀

모델 후보 · 실행기는 정하지 않았다 (사용자 결정): 이 파일 맨 아래 '끼우는 예' 주석 참고.
"""
from __future__ import annotations

import hashlib
import json
import time
from dataclasses import dataclass
from typing import Callable, Protocol, Sequence

SEP = "\n상태:\n"          # harness.LLMDecider.prompt 와 같은 구분자


class LocalModelSlot(Protocol):
    name: str

    def generate(self, system: str, user: str, max_tokens: int, grammar: str | None) -> str: ...


class EmptySlot:
    """비워 둔 자리. 모델을 정하면 이 클래스 대신 실제 슬롯을 넣는다."""
    name = "empty"

    def generate(self, system: str, user: str, max_tokens: int, grammar: str | None) -> str:
        raise NotImplementedError("로컬 모델 자리가 비어 있음 (pack_core/orchestrator/local_llm.py)")


def allowed_grammar(allowed: Sequence[str]) -> str:
    """GBNF: {"action":"<allowed 하나>","reason":"<따옴표 · 줄바꿈 없는 문장>"}"""
    alts = " | ".join('"\\"' + a + '\\""' for a in allowed)
    return (
        'root ::= "{" ws "\\"action\\"" ws ":" ws action ws "," ws "\\"reason\\"" ws ":" ws reason ws "}"\n'
        f"action ::= {alts}\n"
        'reason ::= "\\"" [^"\\n]{0,80} "\\""\n'
        'ws ::= [ ]?\n'
    )


def split_prompt(prompt: str) -> tuple[str, str, list[str]]:
    system, _, user = prompt.partition(SEP)
    try:
        allowed = list(json.loads(user).get("allowed", []))
    except (json.JSONDecodeError, AttributeError):
        allowed = []
    return system, user, allowed


def local_complete(slot: LocalModelSlot, max_tokens: int = 60, use_grammar: bool = True) -> Callable[[str], str]:
    def complete(prompt: str) -> str:
        system, user, allowed = split_prompt(prompt)
        grammar = allowed_grammar(allowed) if (use_grammar and allowed) else None
        return slot.generate(system, user, max_tokens, grammar)
    complete.__name__ = f"local_complete[{getattr(slot, 'name', '?')}]"
    return complete


def _coarse(v):
    """캐시 키용으로 값을 거칠게: 숫자는 유효숫자 1자리, 목록 · 사전은 안쪽까지."""
    if isinstance(v, float):
        return float(f"{v:.1g}")
    if isinstance(v, dict):
        return {k: _coarse(x) for k, x in sorted(v.items())}
    if isinstance(v, list):
        return [_coarse(x) for x in v]
    return v


class CachedComplete:
    """같은 상황이면 이전 답을 다시 쓴다. 키 = 사건 · 시도 횟수 · 해 본 것 · 허용 목록 · 거친 data (물건 이름은 뺌)."""

    def __init__(self, inner: Callable[[str], str], max_size: int = 256):
        self.inner, self.max_size = inner, max_size
        self.cache: dict[str, str] = {}
        self.hits = self.misses = 0

    def key(self, prompt: str) -> str:
        _, user, _ = split_prompt(prompt)
        try:
            st = json.loads(user)
            st = {k: _coarse(st.get(k)) for k in ("event", "attempt", "tried", "allowed", "data")}
            raw = json.dumps(st, sort_keys=True, ensure_ascii=False)
        except json.JSONDecodeError:
            raw = user
        return hashlib.sha1(raw.encode("utf-8")).hexdigest()

    def __call__(self, prompt: str) -> str:
        k = self.key(prompt)
        if k in self.cache:
            self.hits += 1
            return self.cache[k]
        self.misses += 1
        out = self.inner(prompt)
        if len(self.cache) >= self.max_size:
            self.cache.pop(next(iter(self.cache)))
        self.cache[k] = out
        return out


class ChainComplete:
    def __init__(self, completes: Sequence[Callable[[str], str]]):
        self.completes = list(completes)
        self.used: list[str] = []

    def __call__(self, prompt: str) -> str:
        last: Exception | None = None
        for c in self.completes:
            try:
                out = c(prompt)
                self.used.append(getattr(c, "__name__", type(c).__name__))
                return out
            except Exception as e:          # 자리 비어 있음 · 서버 꺼짐 · 형식 오류 → 다음
                last = e
        raise last if last else RuntimeError("complete 없음")


@dataclass
class ProbeResult:
    ok: bool
    latency_s: float
    answer: str
    error: str = ""


def probe(complete: Callable[[str], str], timeout_hint_s: float = 8.0) -> ProbeResult:
    """시험 질문 하나로 동작 · 지연 확인. 답이 허용 목록 안 JSON 인지까지 본다."""
    from .harness import SYSTEM
    state = {"event": "TARGET_GONE", "item": "probe", "attempt": 2, "tried": ["reobserve_region"], "data": {},
             "allowed": ["skip_item", "reobserve_all", "ask_human"]}
    prompt = SYSTEM + SEP + json.dumps(state, ensure_ascii=False)
    t0 = time.monotonic()
    try:
        text = complete(prompt)
    except Exception as e:
        return ProbeResult(False, time.monotonic() - t0, "", f"{type(e).__name__}: {e}")
    dt = time.monotonic() - t0
    try:
        ans = json.loads(text[text.find("{"): text.rfind("}") + 1])
        ok = ans.get("action") in state["allowed"]
    except json.JSONDecodeError:
        ok = False
    return ProbeResult(ok and dt <= timeout_hint_s, dt, text, "" if ok else "형식 · 허용 목록 밖")


# ---------------------------------------------------------------------------------------------
# 끼우는 예 (모델 · 실행기 정한 뒤 이 자리에 클래스 하나 추가 — 지금은 쓰지 않음)
#
#   class LlamaCppSlot:                       # llama-cpp-python, GGUF 파일, CPU/GPU
#       name = "llama.cpp"
#       def __init__(self, gguf_path): from llama_cpp import Llama, LlamaGrammar; ...
#       def generate(self, system, user, max_tokens, grammar):
#           g = LlamaGrammar.from_string(grammar) if grammar else None
#           r = self.llm.create_chat_completion(messages=[...], max_tokens=max_tokens, temperature=0, grammar=g)
#           return r["choices"][0]["message"]["content"]
#
#   class HttpSlot:                           # Ollama · llama.cpp server · vLLM 의 OpenAI 호환 /v1/chat/completions
#       name = "http"
#       def generate(...): urllib 로 POST (localhost 만), grammar 는 서버가 받으면 넣고 아니면 하네스가 거름
# ---------------------------------------------------------------------------------------------
