"""S5 baseline(규칙만) vs LLM 비교표 (설계 6장 S5: 성공률 · LLM 호출 수 · 토큰 · 시간)."""
import json

import pytest

pytest.importorskip("pack_sim")

from pack_core.eval.compare import DECIDERS, compare, scripted_complete, table_md  # noqa: E402
from pack_sim.scenarios import SCENARIOS, build  # noqa: E402


def test_scenarios_build_world_catalog_order():
    for name in SCENARIOS:
        sc = build(name, seed=1)
        assert sc.order and sc.catalog and sc.boxes
        assert set(sc.order) <= set(sc.catalog)


def test_scripted_llm_answers_inside_allowed_list():
    prompt = 'SYS\n상태:\n' + json.dumps({"event": "TARGET_GONE", "allowed": ["skip_item", "ask_human"]})
    ans = json.loads(scripted_complete(prompt))
    assert ans["action"] == "skip_item"


def test_compare_baseline_vs_scripted_llm():
    rows = compare(["normal", "gone_llm"], ["none", "scripted"], seeds=[1])
    by = {(r["scenario"], r["decider"]): r for r in rows}
    # 정상 주문은 둘 다 성공, LLM 0회
    assert by[("normal", "none")]["success"] and by[("normal", "scripted")]["success"]
    assert by[("normal", "scripted")]["llm_calls"] == 0
    # 사라짐: 규칙만이면 사람에게 넘기고 멈춤, LLM 이면 건너뛰고 재계획해 성공
    assert not by[("gone_llm", "none")]["success"]
    assert by[("gone_llm", "scripted")]["success"]
    assert by[("gone_llm", "scripted")]["llm_calls"] >= 1
    assert by[("gone_llm", "scripted")]["prompt_tokens"] > 0
    for r in rows:
        assert r["order_s"] > 0 and "decisions" in r


def test_table_has_summary_per_decider():
    rows = compare(["normal", "gone_llm"], ["none", "scripted"], seeds=[1])
    md = table_md(rows)
    assert "| 상황 |" in md and "규칙만" in md and "합계" in md
    assert "성공률" in md


def test_openai_decider_needs_key(monkeypatch):
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    with pytest.raises(RuntimeError):
        DECIDERS["openai"]()
