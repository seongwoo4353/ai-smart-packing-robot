"""LLM 복구 판단기 (docs/2026-12-03-LLM복구-설계.md 5 · 8장). 순수 판단 (ROS · 로봇 없음).

지휘가 사람을 부르던 자리에서 상황(situation)과 사실(facts)을 받아 복구 동작 하나를 고른다.
순서: 코드 규칙 → LLM(그 상황 메뉴 안에서만) → 안전 기본값. 상한(물건당 · 주문당 · LLM 호출 · 시간 · 입력 토큰)을
넘거나 LLM 답이 틀리면 안전 기본값. LLM 은 좌표를 만들지 않는다: 동작 이름과 물건 id(candidates 중) 만 고른다.
"""
from __future__ import annotations

import json
import time
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout
from dataclasses import asdict, dataclass, field
from typing import Callable

from .harness import LLMDecider, estimate_tokens

MENUS: dict[str, list[str]] = {
    "PLAN_FAILED": ["reobserve_all", "set_aside_item"],
    "REPLAN_LIMIT": ["reobserve_all", "set_aside_item"],
    "GRASP_BAD": ["put_back", "set_aside_held"],
    "DROP_SUSPECT": ["release_at_origin", "reobserve_all"],
    "PLACE_CHECK_BAD": ["put_back_then_box_check", "set_aside_held_then_box_check"],
    "BOX_ITEMS_BAD": ["recheck_box", "refix_once_more", "accept_measured", "set_aside_from_box"],
    "BOX_PROBLEM": ["relocate_box", "end_order_hold"],
}
ITEM_ACTIONS = {"set_aside_item", "set_aside_from_box"}

SYSTEM = (
    "너는 협동로봇 포장 시스템의 복구 판단자다. 로봇은 이미 멈춰 있고 사람은 없다.\n"
    "좌표 · 경로는 만들지 않는다. 상태를 보고 menu 중 하나만 고른다. "
    "item 이 필요한 동작(set_aside_item · set_aside_from_box)이면 candidates 중 하나를 item 으로 준다.\n"
    "확신이 없으면 안전 기본값 '{safe}' 을 고른다.\n"
    '답은 JSON 한 줄만: {{"action": "<menu 중 하나>", "item": "<필요할 때만>", "reason": "<한 문장>"}}'
)


@dataclass
class RecoverReq:
    situation: str
    item: str
    attempt: int
    held: bool
    facts: dict = field(default_factory=dict)
    candidates: list = field(default_factory=list)


@dataclass(frozen=True)
class RecoverDecision:
    action: str
    item: str
    by: str          # code · llm · fallback
    reason: str = ""


def _pick_max(req: RecoverReq, key: str) -> str:
    vals = req.facts.get(key) or {}
    best, best_v = "", None
    for c in req.candidates:                     # 같으면 candidates 순서 첫째
        v = float(vals.get(c, 0.0))
        if best_v is None or v > best_v:
            best, best_v = c, v
    return best


def fallback(req: RecoverReq, why: str) -> RecoverDecision:
    s = req.situation
    if s in ("PLAN_FAILED", "REPLAN_LIMIT"):
        item = _pick_max(req, "volume" if s == "PLAN_FAILED" else "fails")
        if not item:
            return RecoverDecision("end_order_hold", "", "fallback", f"{why} · 뺄 물건 없음")
        return RecoverDecision("set_aside_item", item, "fallback", why)
    if s == "BOX_ITEMS_BAD":
        if req.facts.get("unseen"):
            act = "recheck_box" if req.attempt <= 1 else "end_order_hold"
        else:
            act = "accept_measured"
        return RecoverDecision(act, "", "fallback", why)
    act = {"GRASP_BAD": "set_aside_held", "DROP_SUSPECT": "release_at_origin",
           "PLACE_CHECK_BAD": "put_back_then_box_check"}.get(s, "end_order_hold")
    return RecoverDecision(act, req.item if act == "set_aside_held" else "", "fallback", why)


def escalate(req: RecoverReq, why: str) -> RecoverDecision:
    """상한을 넘음 → 끝나는 동작으로 올림 (반복 금지, 설계 4장 '시도 상한 → 보류').
    물건을 들었으면 원래 자리에 두고 보류, 물건이 정해졌으면 그 물건 보류, 물건 없는 상황은 주문 보류.
    계획 실패 · 재계획 상한은 이미 물건 하나를 빼는 동작이라 안전 기본값 그대로."""
    if req.situation in ("PLAN_FAILED", "REPLAN_LIMIT"):
        return fallback(req, why)
    if req.item and req.held:
        return RecoverDecision("set_aside_held", req.item, "fallback", why)
    if req.item:
        return RecoverDecision("set_aside_item", req.item, "fallback", why)
    return RecoverDecision("end_order_hold", "", "fallback", why)


def by_code(req: RecoverReq) -> RecoverDecision | None:
    f = req.facts
    if req.situation == "BOX_ITEMS_BAD" and not f.get("unseen") and int(f.get("refix_left", 0)) > 0:
        return RecoverDecision("refix_once_more", "", "code", "다시 놓기 횟수 남음")
    return None


class RecoverHarness:
    def __init__(self, complete: Callable[[str], str] | None, max_llm_calls: int = 6, timeout_s: float = 8.0,
                 max_prompt_tokens: int = 1500, max_per_item: int = 2, max_per_order: int = 6):
        self.complete = complete
        self.max_llm_calls, self.timeout_s, self.max_prompt_tokens = max_llm_calls, timeout_s, max_prompt_tokens
        self.max_per_item, self.max_per_order = max_per_item, max_per_order
        self.reset()

    def reset(self) -> None:
        self.decisions: list[dict] = []
        self.llm_calls = 0
        self.per_item: dict[tuple[str, str], int] = {}
        self.done_before: list[str] = []

    def decide(self, req: RecoverReq) -> RecoverDecision:
        key = (req.situation, req.item)
        n = self.per_item[key] = self.per_item.get(key, 0) + 1
        if n > self.max_per_item:
            dec = escalate(req, f"물건당 복구 상한 {self.max_per_item}")
        elif len(self.decisions) >= self.max_per_order:
            dec = escalate(req, f"주문당 복구 상한 {self.max_per_order}")
        else:
            dec = by_code(req) or self._by_llm(req)
        self.done_before.append(dec.action)
        self.decisions.append({**asdict(req), "action": dec.action, "chosen_item": dec.item, "by": dec.by,
                               "reason": dec.reason, "llm_calls": self.llm_calls})
        return dec

    def prompt(self, req: RecoverReq) -> str:
        safe = fallback(req, "").action
        state = {"situation": req.situation, "item": req.item, "attempt": req.attempt, "held": req.held,
                 "facts": req.facts, "candidates": list(req.candidates), "menu": MENUS.get(req.situation, []),
                 "done_before": list(self.done_before)}
        return SYSTEM.format(safe=safe) + "\n상태:\n" + json.dumps(state, ensure_ascii=False, separators=(",", ":"))

    def _by_llm(self, req: RecoverReq) -> RecoverDecision:
        menu = MENUS.get(req.situation, [])
        if self.complete is None:
            return fallback(req, "LLM 없음")
        if self.llm_calls >= self.max_llm_calls:
            return fallback(req, "LLM 예산 초과")
        p = self.prompt(req)
        if estimate_tokens(p) > self.max_prompt_tokens:
            return fallback(req, "입력 토큰 상한 초과")
        self.llm_calls += 1
        t0 = time.monotonic()
        pool = ThreadPoolExecutor(max_workers=1)      # 호출마다 새로: 늦은 호출이 다음 호출을 막지 않게
        try:
            ans = LLMDecider.parse(pool.submit(self.complete, p).result(timeout=self.timeout_s))
        except FutureTimeout:
            return fallback(req, f"LLM 시간 초과 {self.timeout_s:.1f}s")
        except Exception as e:                        # 형식 · 네트워크 오류
            return fallback(req, f"LLM 오류: {type(e).__name__}")
        finally:
            pool.shutdown(wait=False)
        action, item = str(ans.get("action", "")), str(ans.get("item", "") or "")
        if action not in menu:
            return fallback(req, f"메뉴 밖 답 '{action}'")
        if action in ITEM_ACTIONS:
            if item not in req.candidates:
                return fallback(req, f"후보 밖 물건 '{item}'")
        else:
            item = req.item if action in ("set_aside_held", "put_back") else ""
        return RecoverDecision(action, item, "llm", f"{ans.get('reason', '')} ({time.monotonic() - t0:.1f}s)")


# ---------------------------------------------------------------- 실물 연결 (ros/node.py)
RECOVER_YAML_KEYS = {"model", "timeout_s", "max_llm_calls", "max_per_item", "max_per_order", "set_aside_xy"}


def recover_config_from(d: dict | None, enabled: bool, llm: bool, warn: Callable[[str], None]):
    """robot.yaml `recover` 묶음 + 노드 파라미터 → system.RecoverConfig. set_aside_xy 는 자리만 (아직 안 씀, 설계 B)."""
    from ..system import RecoverConfig
    d = dict(d or {})
    if set(d) - RECOVER_YAML_KEYS:
        warn(f"robot.yaml recover 모르는 키 무시: {sorted(set(d) - RECOVER_YAML_KEYS)}")
    kw = {k: v for k, v in d.items() if k in RECOVER_YAML_KEYS - {"set_aside_xy"}}
    for k in ("timeout_s",):
        if k in kw:
            kw[k] = float(kw[k])
    for k in ("max_llm_calls", "max_per_item", "max_per_order"):
        if k in kw:
            kw[k] = int(kw[k])
    return RecoverConfig(enabled=bool(enabled), llm=bool(llm), **kw)


def load_openai_key(start=None) -> str:
    """OPENAI_API_KEY: 환경변수 → 패키지 resource/.env (ui/incident_db.find_uri 와 같은 찾기). 키는 출력 · 기록하지 않는다."""
    import os
    from pathlib import Path
    if os.environ.get("OPENAI_API_KEY"):
        return os.environ["OPENAI_API_KEY"]
    starts = [Path(start)] if start else [Path(__file__).resolve().parent, Path.cwd()]
    for s in starts:
        for d in [s, *s.parents]:
            cands = [d / "src" / "packing_looping" / "resource" / ".env"]
            if (d / "package.xml").is_file():
                cands.insert(0, d / "resource" / ".env")
            for f in cands:
                if not f.is_file():
                    continue
                for line in f.read_text(encoding="utf-8", errors="ignore").splitlines():
                    line = line.strip()
                    if line.startswith("OPENAI_API_KEY") and "=" in line:
                        v = line.split("=", 1)[1].strip().strip('"').strip("'")
                        if v:
                            return v
    return ""
