"""지휘 하네스 (설계 3장 사건표 · 4.9 예산): 코드가 풀 수 있는 건 코드가, 애매한 것만 LLM 이, 이상한 답은 안전 기본값으로."""
import json
import time

from pack_core.orchestrator.harness import ALLOWED, Event, Harness, HarnessConfig, LLMDecider


def llm_returning(action, reason="테스트"):
    calls = []

    def complete(prompt: str) -> str:
        calls.append(prompt)
        return json.dumps({"action": action, "reason": reason}, ensure_ascii=False)
    return complete, calls


def test_small_move_is_handled_by_code_without_llm():
    complete, calls = llm_returning("skip_item")
    h = Harness(LLMDecider(complete), HarnessConfig())
    d = h.handle(Event("TARGET_MOVED", "OREO#1", data={"shift_mm": 12.0, "dyaw_deg": 4.0}))
    assert d.action == "update_target" and d.by == "code"
    assert calls == []


def test_user_stop_never_goes_to_llm():
    complete, calls = llm_returning("wait_more")
    h = Harness(LLMDecider(complete), HarnessConfig())
    assert h.handle(Event("USER_STOP")).action == "stop"
    assert calls == []


def test_second_grasp_failure_escalates_to_llm_with_allowed_actions():
    complete, calls = llm_returning("put_back")
    h = Harness(LLMDecider(complete), HarnessConfig())
    first = h.handle(Event("GRASP_FAILED", "JELLY#1", attempt=1))
    assert first.by == "code" and first.action == "alt_grasp"
    second = h.handle(Event("GRASP_FAILED", "JELLY#1", attempt=2, tried=["alt_grasp"]))
    assert second.by == "llm" and second.action == "put_back"
    sent = json.loads(calls[0].split("\n상태:\n", 1)[1])
    assert set(sent["allowed"]) == set(ALLOWED["GRASP_FAILED"])


def test_answer_outside_allowed_list_becomes_safe_default():
    complete, _ = llm_returning("move_robot_to_x")      # 허용 목록에 없음
    h = Harness(LLMDecider(complete), HarnessConfig())
    d = h.handle(Event("TARGET_GONE", "OREO#1", attempt=2))
    assert d.action == "ask_human" and d.by == "fallback"


def test_budget_exceeded_skips_llm_call():
    complete, calls = llm_returning("skip_item")
    h = Harness(LLMDecider(complete), HarnessConfig(max_llm_calls=1))
    h.handle(Event("TARGET_GONE", "A", attempt=2))
    d = h.handle(Event("TARGET_GONE", "B", attempt=2))
    assert len(calls) == 1
    assert d.by == "fallback" and d.action == "ask_human"


def test_slow_llm_times_out_to_safe_default():
    def slow(prompt):
        time.sleep(0.5)
        return json.dumps({"action": "skip_item"})
    h = Harness(LLMDecider(slow), HarnessConfig(llm_timeout_s=0.1))
    d = h.handle(Event("TARGET_GONE", "A", attempt=2))
    assert d.by == "fallback" and d.action == "ask_human"


def test_report_sent_to_llm_is_short():
    complete, calls = llm_returning("wait_more")
    h = Harness(LLMDecider(complete), HarnessConfig())
    h.handle(Event("INTRUSION", "OREO#1", data={"waited_s": 9.0, "blobs": [{"xy_mm": [412, -188], "h_mm": 48}]}))
    assert len(calls[0]) < 1500
