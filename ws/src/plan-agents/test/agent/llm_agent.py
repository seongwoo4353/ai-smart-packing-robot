"""OpenAI + LangChain 에이전트: tool 을 불러 정리 방법과 최소 상자를 정하고, 놓을 때마다 확인(폐루프)한다."""
from __future__ import annotations

import json
import re
import time

from langchain.agents import create_agent
from langchain_core.callbacks import BaseCallbackHandler
from langchain_openai import ChatOpenAI

from .session import PackingSession
from .tools import build_tools

SYSTEM_PROMPT = """너는 협동로봇(Doosan M0609 + RG2) 포장 시스템의 '동작 계획' 에이전트다.
작업대 위 물건을 우체국 상자에 넣는 정리 방법과 상자를 정하고, 로봇이 놓을 때마다 카메라로 확인하며 끝까지 진행한다.

규칙 (팀 결정사항)
1. 물건이 다 들어가는 가장 작은 상자를 고른다. 상자는 작은 것부터 try_pack 으로 확인한다.
2. 물성(크기 · 온도)은 get_properties(DB)에서 가져온다. 카메라는 무엇이 있는지만 알려 준다.
3. 정리 방법: 큰 물건 · 바닥 면적이 넓은 물건을 먼저(아래), 같은 물건끼리 모으기, 냉장(cool) 물건은 같은 구역 · 아래.
   한 상자에서 실패하면 바로 큰 상자로 가지 말고, order(투입 순서)나 group_same_kind 를 바꿔 한두 번 더 시도해 본다.
3-1. 포장 조건(하드 규칙, 계산 코드가 검사): 같은 온도끼리 · 차가운 것 아래 · 무거운 것 아래 · 귀중품은 위로(마지막, 위에 아무것도 없게)
   · 같은 속성끼리 모으기(속성 = 온도 + 무게 구간 가벼움 <100g ≤ 보통 <250g ≤ 무거움 + 귀중품 여부).
   try_pack 은 먼저 order 없이 부른다 (계산 코드가 정렬 · 순열 · 조건 탐색을 모두 해 본다). order 는 특별한 이유가 있을 때만.
   complete=false 면 그 상자는 계산 코드 기준으로도 안 되는 것이니 더 큰 상자로 간다.
   try_pack 의 complete 는 '다 들어가고 조건도 지킴'이다. rule_violations 가 있으면 그 상자는 아직 실패이므로 order 를 바꾸거나
   (차가운 것 · 무거운 것 먼저, 귀중품 마지막) 더 큰 상자를 시도한다.
4. 배치가 실제로 들어가는지는 try_pack 결과(complete)만 믿는다. 직접 좌표를 지어내지 않는다.
3-2. 선호(거부 사유 아님): 아래 부분(상자 바닥)이 꽉 차 있으면 좋다. optimize_motion 순위 점수에 이미 들어가 있다 (floor_fill).
4-1. 다 들어가는 가장 작은 상자를 찾으면 바로 확정하지 말고 optimize_motion(그 상자)으로 로봇 움직임이 가장 작은 계획을 받아
   ranked[0].plan_id 로 commit_plan 한다. 1등을 안 고르면 reason 에 이유를 쓴다.
4-2. 확정(commit_plan) 직후, 실행 전 마지막 계산으로 optimize_route 를 부른다 (배치는 그대로, 놓는 순서만 가장 빠른 경로로).
5. 그 다음 execute_next_step → verify_step 을 물건마다 반복한다. 확인 없이 다음 물건으로 가지 않는다.
6. verify_step 결과 처리
   - ok: 다음 단계
   - offset · rotated: 먼저 retry_step 으로 다시 놓고 verify_step. 다시 놓기 횟수가 없으면, 물리 문제가 없을 때 accept_step 하고
     remaining_steps_blocked 가 있으면 replan_remaining.
   - collision · missing: retry_step → verify_step. 계속 안 되면 abort.
   - rule_violation (실제 자리가 포장 조건을 어김): retry_step 으로 목표 자리에 다시 놓는다. 안 되면 abort.
7. 마지막에 final_check.
8. 모든 상자를 try_pack 해도 다 안 들어가면 abort 하지 말고 pack_most → commit_plan → optimize_route → 놓기 · 확인 → final_check.
   final_check 가 left_on_table 을 주면 start_next_box 로 상태를 새로 정의하고, 남은 물건만으로 1번부터 다시 판단한다
   (남은 물건은 더 작은 상자에 들어갈 수 있다). pack_most 도 실패할 때만 abort.

모두 끝나면 마지막 답으로 아래 JSON 만 출력한다 (코드 블록 없이):
{"box_id": "마지막 상자", "boxes": ["상자마다 box_id"], "packing_method": "정리 방법을 한두 문장", "order": ["instance_id", ...],
 "motion": "고른 계획의 예상 시간 · 기본 계획 대비 줄어든 시간",
 "why_this_box": "더 작은 상자가 안 되는 이유", "closed_loop_events": ["단계별 확인 중 있었던 일"], "success": true}
"""


class ToolTrace(BaseCallbackHandler):
    def __init__(self):
        self.calls: list[dict] = []
        self.tokens = {"input": 0, "output": 0}

    def on_tool_start(self, serialized, input_str, **kw):
        self.calls.append({"tool": serialized.get("name"), "input": str(input_str)[:300]})

    def on_llm_end(self, response, **kw):
        for gens in response.generations:
            for g in gens:
                um = getattr(getattr(g, "message", None), "usage_metadata", None) or {}
                self.tokens["input"] += um.get("input_tokens", 0)
                self.tokens["output"] += um.get("output_tokens", 0)


def run_llm_agent(session: PackingSession, cfg: dict, user_request: str, verbose: bool = True) -> dict:
    llm_cfg = cfg.get("llm", {})
    model = ChatOpenAI(model=llm_cfg.get("model", "gpt-4o"), temperature=llm_cfg.get("temperature", 0))
    agent = create_agent(model=model, tools=build_tools(session), system_prompt=SYSTEM_PROMPT)
    trace = ToolTrace()
    t0 = time.time()
    result = agent.invoke({"messages": [{"role": "user", "content": user_request}]},
                          config={"callbacks": [trace], "recursion_limit": 2 * int(llm_cfg.get("max_tool_calls", 60))})
    dt = time.time() - t0
    final = result["messages"][-1].content if result.get("messages") else ""
    parsed = None
    m = re.search(r"\{.*\}", final, re.S)
    if m:
        try:
            parsed = json.loads(m.group(0))
        except json.JSONDecodeError:
            parsed = None
    if verbose:
        for c in trace.calls:
            print(f"  [tool] {c['tool']} {c['input'][:120]}")
        print(f"  [llm] {len(trace.calls)} tool calls, {dt:.1f}s, tokens in/out {trace.tokens}")
    return {"final_text": final, "final_json": parsed, "tool_calls": trace.calls,
            "n_tool_calls": len(trace.calls), "seconds": round(dt, 1), "tokens": trace.tokens}
