"""LLM 지휘 화면 정의 · 사건 시험 · plan-agents 기록 읽기."""
import json

import pytest

from pack_core.orchestrator.harness import ALLOWED, STEPS, Event, Harness, HarnessConfig
from pack_ui import orchestra as o


def test_ladder_paths_are_consistent():
    """step 마다 지나는 노드 · 선이 정의에 있고, 선은 노드 사이마다 하나 (화면이 차례로 빛냄)."""
    spec = o.harness_spec()
    ids = {n["id"] for n in spec["nodes"]}
    assert set(spec["paths"]) == set(STEPS)
    for step, p in spec["paths"].items():
        assert set(p["nodes"]) <= ids and set(p["edges"]) <= set(spec["edges"]), step
        assert len(p["edges"]) == len(p["nodes"]) - 1, step
    assert set(spec["rules"]) >= set(ALLOWED) and set(o.PRESETS) == set(spec["rules"])
    json.dumps(spec, ensure_ascii=False)


@pytest.mark.parametrize("kind,case,llm,used,long_,step", [
    ("INTRUSION", "code", "fake", 0, False, "code"),
    ("INTRUSION", "llm", "none", 0, False, "no_llm"),
    ("INTRUSION", "llm", "fake", 6, False, "budget"),
    ("INTRUSION", "llm", "fake", 0, True, "tokens"),
    ("GRASP_FAILED", "llm", "slow", 0, False, "timeout"),
    ("GRASP_FAILED", "llm", "broken", 0, False, "error"),
    ("GRASP_FAILED", "llm", "bad", 0, False, "not_allowed"),
    ("TARGET_GONE", "llm", "fake", 0, False, "llm"),
    ("TARGET_MOVED", "llm", "fake", 0, False, "code"),     # LLM 을 깨우는 경우가 없는 사건 → 코드
])
def test_try_event_every_branch(kind, case, llm, used, long_, step):
    r = o.try_event(kind, case, llm, used, long_)
    assert r["step"] == step
    if step == "llm":
        assert r["by"] == "llm" and r["action"] in ALLOWED[kind] and r["action"] != "ask_human"
    elif step != "code":
        assert r["by"] == "fallback" and r["action"] == "ask_human"
    json.dumps(r, ensure_ascii=False)


def test_harness_calls_on_decision():
    got = []
    h = Harness(None, HarnessConfig(), on_decision=got.append)
    h.handle(Event("GRASP_FAILED", "A", attempt=2))
    assert got and got[0]["step"] == "no_llm" and got[0] is h.decisions[-1]


def test_agent_runs(tmp_path):
    d = tmp_path / "ws" / "src" / "plan-agents" / "test" / "runs"
    (d / "r_llm").mkdir(parents=True)
    (d / "r_base").mkdir()
    (d / "r_llm" / "report.json").write_text(json.dumps({
        "mode": "llm", "box_id": "1", "events": [{"kind": "observe_table", "n": 2}, {"kind": "commit", "plan_id": "P1"}],
        "result": {"tool_calls": [{"tool": "observe_table", "input": "{}"}, {"tool": "list_boxes", "input": "{}"},
                                  {"tool": "commit_plan", "input": "{'plan_id': 'P1'}"}], "final_json": {"box_id": "1"}}}))
    (d / "r_base" / "report.json").write_text(json.dumps({"mode": "baseline", "events": [{"kind": "verify", "status": "ok"}]}))
    runs = {r["name"]: r for r in o.list_agent_runs(tmp_path)}
    assert runs["r_llm"]["llm"] and not runs["r_base"]["llm"]
    r = o.load_agent_run(tmp_path, "r_llm")
    assert [s["tool"] for s in r["steps"]] == ["observe_table", "list_boxes", "commit_plan"]
    assert r["steps"][1]["event"] is None and r["steps"][2]["event"]["plan_id"] == "P1"
    assert o.load_agent_run(tmp_path, "r_base")["steps"][0]["tool"] == "verify_step"
    with pytest.raises(FileNotFoundError):
        o.load_agent_run(tmp_path, "../x")
    assert o.list_agent_runs(None) == []
