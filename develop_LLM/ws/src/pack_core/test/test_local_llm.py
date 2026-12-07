import json
import re

from pack_core.orchestrator.harness import Event, Harness, HarnessConfig, LLMDecider
from pack_core.orchestrator.llm_eval import CASES, evaluate_decider, model_ok
from pack_core.orchestrator.local_llm import (CachedComplete, ChainComplete, EmptySlot, allowed_grammar,
                                              local_complete, probe)


class FakeSlot:
    """문법에서 허용 목록을 읽어 첫 번째를 고르는 가짜 로컬 모델 (실제 모델 자리 흉내)."""
    name = "fake"

    def __init__(self):
        self.calls = 0

    def generate(self, system, user, max_tokens, grammar):
        self.calls += 1
        allowed = re.findall(r'\\"(\w+)\\""', grammar.split("action ::=")[1].split("\n")[0])
        pick = next((a for a in allowed if a != "ask_human"), allowed[0])
        return json.dumps({"action": pick, "reason": "가짜"}, ensure_ascii=False)


def test_empty_slot_falls_back_safely():
    h = Harness(LLMDecider(local_complete(EmptySlot())), HarnessConfig())
    d = h.handle(Event("TARGET_GONE", "A", attempt=2))
    assert d.action == "ask_human" and d.by == "fallback"


def test_grammar_lists_only_allowed():
    g = allowed_grammar(["skip_item", "ask_human"])
    assert '\\"skip_item\\"' in g and '\\"ask_human\\"' in g and "reobserve" not in g


def test_fake_local_model_cache_chain_probe():
    slot = FakeSlot()
    cached = CachedComplete(local_complete(slot))
    h = Harness(LLMDecider(ChainComplete([local_complete(EmptySlot()), cached])), HarnessConfig())
    a = h.handle(Event("TARGET_GONE", "A", attempt=2, data={"d": 10.2}))
    b = h.handle(Event("TARGET_GONE", "B", attempt=2, data={"d": 10.4}))   # 거친 값 같음 → 캐시
    assert a.by == b.by == "llm" and a.action == "skip_item"
    assert slot.calls == 1 and cached.hits == 1
    assert probe(local_complete(slot)).ok
    assert not probe(local_complete(EmptySlot())).ok


def test_llm_eval_baseline_and_fake():
    base = evaluate_decider(None)
    assert base["fallback_rate"] == 1.0 and base["valid_rate"] == 0.0
    rep = evaluate_decider(local_complete(FakeSlot()))
    assert rep["valid_rate"] == 1.0 and rep["n"] == len(CASES)
    ok = model_ok(rep)
    assert ok["valid_rate"] and ok["latency_p95_s"]
