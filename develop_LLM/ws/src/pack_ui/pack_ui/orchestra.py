"""'LLM 지휘' 화면 정의 · 시험 도구 (FastAPI 와 무관, 시험 가능).

두 가지 LLM 지휘를 그린다 (설계: docs/설계/새구조_설계.html 3장 '예외 사다리 · LLM 지휘').
  1. 예외 판단 하네스 (pack_core/orchestrator/harness.py)
     사건 → 코드 규칙 → (애매하면) LLM 이 허용 목록 중 하나 → 안 되면 안전 기본값(ask_human).
     판단 하나마다 Harness 가 기록(step 포함)을 남기고, 화면은 그 step 의 갈래를 빛으로 보여 준다.
     ALLOWED · HarnessConfig 값은 harness.py 에서 그대로 읽는다 (같은 내용 두 번 안 씀).
  2. plan-agents 에이전트 (ws/src/plan-agents/test, 시험본 · launch 밖)
     LangChain 에이전트가 tool 을 부르고, session.py 하네스가 순서를 막는다.
     실행 기록(runs/*/report.json 의 tool_calls)을 순서대로 다시 보여 준다 (지금 LLM 을 부르지 않음).

try_event()  사건 하나를 하네스에 넣어 본다. LLM 자리에는 가짜 함수만 넣는다 (실제 API 를 부르지 않음).
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import replace
from pathlib import Path

from pack_core.orchestrator.harness import (ALLOWED, SAFE_DEFAULT, STEPS, SYSTEM, Event, Harness, HarnessConfig,
                                            LLMDecider)

# ───────────────────────────── 1. 하네스 사다리 흐름도 (viewBox 0 0 760 930)
def _n(id, shape, x, y, w, h, title, body=(), kind="step"):
    return {"id": id, "shape": shape, "x": x, "y": y, "w": w, "h": h, "title": title, "body": list(body),
            "kind": kind}


LADDER_NODES = [
    _n("ev", "pill", 120, 10, 260, 44, "사건 발생 (코드가 감지)", kind="event"),
    _n("q_code", "diamond", 130, 80, 240, 76, "코드 규칙으로 정해지나?", ["값 · 몇 번째 시도"]),
    _n("code", "rect", 470, 88, 260, 64, "코드가 바로 정함", ["목표 고침 · 다시 인식 · 기다림 …", "LLM 안 부름 (by = code)"],
       kind="ok"),
    _n("q_llm", "diamond", 130, 186, 240, 70, "LLM 이 붙어 있나?"),
    _n("q_budget", "diamond", 130, 286, 240, 70, "주문당 호출 예산 남음?"),
    _n("build", "rect", 120, 386, 260, 64, "상태 JSON 만들기", ["사건 · 물건 · 시도 · 값 + 허용 목록", "사진은 안 줌"]),
    _n("q_tokens", "diamond", 130, 476, 240, 70, "입력 토큰 상한 안?"),
    _n("call", "rect", 120, 576, 260, 60, "LLM 호출", ["temperature 0 · 답은 JSON 한 줄"], kind="llm"),
    _n("q_reply", "diamond", 130, 666, 240, 70, "제때 · 형식 맞게 답?"),
    _n("q_allowed", "diamond", 130, 766, 240, 70, "답이 허용 목록 안?"),
    _n("llm", "pill", 120, 866, 260, 44, "LLM 이 고른 행동 실행 (by = llm)", kind="ok"),
    _n("human", "rect", 470, 560, 260, 96, "안전 기본값 ask_human",
       ["멈추고 /alert 로 사람에게 (L5)", "by = fallback", "이유는 판단 기록에 남김"], kind="safe"),
]

# 선: id → path d, 글
LADDER_EDGES = {
    "e_ev_code": ("M250,54 V80", ""),
    "e_code_yes": ("M370,118 H470", "예"),
    "e_code_no": ("M250,156 V186", "아니오"),
    "e_llm_yes": ("M250,256 V286", "예"),
    "e_llm_no": ("M370,221 H430 V600 H470", "아니오"),
    "e_budget_yes": ("M250,356 V386", "예"),
    "e_budget_no": ("M370,321 H430 V600 H470", "아니오"),
    "e_build_tok": ("M250,450 V476", ""),
    "e_tok_yes": ("M250,546 V576", "예"),
    "e_tok_no": ("M370,511 H430 V600 H470", "아니오"),
    "e_call_reply": ("M250,636 V666", ""),
    "e_reply_yes": ("M250,736 V766", "예"),
    "e_reply_no": ("M370,701 H430 V620 H470", "시간 초과 · 오류"),
    "e_allowed_yes": ("M250,836 V866", "예"),
    "e_allowed_no": ("M370,801 H430 V620 H470", "아니오"),
}

_SPINE = ["ev", "q_code"]
_TO_LLM = _SPINE + ["q_llm"]
_TO_BUDGET = _TO_LLM + ["q_budget"]
_TO_TOK = _TO_BUDGET + ["build", "q_tokens"]
_TO_CALL = _TO_TOK + ["call", "q_reply"]
_E_TO_LLM = ["e_ev_code", "e_code_no"]
_E_TO_BUDGET = _E_TO_LLM + ["e_llm_yes"]
_E_TO_TOK = _E_TO_BUDGET + ["e_budget_yes", "e_build_tok"]
_E_TO_CALL = _E_TO_TOK + ["e_tok_yes", "e_call_reply"]

# 하네스 Decision.step → 지나간 노드 · 선 (마지막 노드가 결과)
LADDER_PATHS = {
    "code": (_SPINE + ["code"], ["e_ev_code", "e_code_yes"]),
    "no_llm": (_TO_LLM + ["human"], _E_TO_LLM + ["e_llm_no"]),
    "budget": (_TO_BUDGET + ["human"], _E_TO_BUDGET + ["e_budget_no"]),
    "tokens": (_TO_TOK + ["human"], _E_TO_TOK + ["e_tok_no"]),
    "timeout": (_TO_CALL + ["human"], _E_TO_CALL + ["e_reply_no"]),
    "error": (_TO_CALL + ["human"], _E_TO_CALL + ["e_reply_no"]),
    "not_allowed": (_TO_CALL + ["q_allowed", "human"], _E_TO_CALL + ["e_reply_yes", "e_allowed_no"]),
    "llm": (_TO_CALL + ["q_allowed", "llm"], _E_TO_CALL + ["e_reply_yes", "e_allowed_yes"]),
}

# 사건마다 코드 규칙 (harness._by_code 와 같은 뜻, 글로만). 값은 HarnessConfig 에서 채움
def _rules(c: HarnessConfig) -> dict:
    return {
        "USER_STOP": {"name": "사용자 정지 · 취소", "code": "즉시 멈춤 (LLM 거치지 않음)", "wake": "없음"},
        "TARGET_MOVED": {"name": "물건이 밀림",
                         "code": f"≤ {c.shift_ok_mm:g} mm · ≤ {c.yaw_ok_deg:g}° · 잔차 감소율 ≥ {c.eta:g} → 목표 고침, "
                                 "아니면 그 영역 다시 인식",
                         "wake": "없음 (늘 코드가 정함)"},
        "TARGET_GONE": {"name": "물건이 없어짐", "code": "1번째: 작업대 영역 다시 인식", "wake": "같은 물건 2번째"},
        "INTRUSION": {"name": "사람 손 · 모르는 것 들어옴", "code": f"멈추고 {c.intrusion_wait_s:g} s 기다림",
                      "wake": f"{c.intrusion_wait_s:g} s 지나도 남음"},
        "GRASP_FAILED": {"name": "못 집음 · 미끄러짐", "code": "1번째: 제자리 내려놓고 다른 파지점", "wake": "2번째 실패"},
        "PLACE_OFFSET": {"name": "놓은 자리 어긋남", "code": "허용치 안 · 남은 계획 됨 → 받아들임",
                         "wake": "허용치 밖 · 남은 계획 막힘"},
        "PLAN_UNKNOWN": {"name": "적재 풀이 '모름'", "code": "한도 늘려 1번, 그다음 큰 상자", "wake": "가장 큰 상자도 모름"},
        "T1_LOW_CONF": {"name": "상품 확률 낮음 · 속성 애매", "code": "안전 쪽 값으로 계획",
                        "wake": "온도 · 귀중품이 계획을 바꿀 때"},
        "NEW_OBJECT": {"name": "주문에 없는 새 물건", "code": "피할 장애물로만 추적", "wake": "주문에 있는 상품일 때"},
        "SUSPECT_HIDDEN": {"name": "밑에 숨은 물건 의심 (바닥이 뜸)", "code": "위 물건 먼저 집고 그 자리 다시 봄",
                           "wake": "들어 올릴 높이가 너무 클 때"},
    }


# 시험 사건: (코드가 정하는 값, LLM 을 깨우는 값). None = 그런 경우 없음
PRESETS = {
    "USER_STOP": ({"attempt": 1, "data": {}}, None),
    "TARGET_MOVED": ({"attempt": 1, "data": {"shift_mm": 12.0, "dyaw_deg": 3.0, "residual_drop": 0.8}}, None),
    "TARGET_GONE": ({"attempt": 1, "data": {"residual_area_cm2": 31}},
                    {"attempt": 2, "data": {"residual_area_cm2": 31, "unknown_blobs": []}}),
    "INTRUSION": ({"attempt": 1, "data": {"waited_s": 2.0}},
                  {"attempt": 1, "data": {"waited_s": 6.0, "blobs": [{"xy_mm": [412, -188], "h_mm": 48}]}}),
    "GRASP_FAILED": ({"attempt": 1, "data": {"width_mm": 3.0}}, {"attempt": 2, "data": {"width_mm": 2.5}}),
    "PLACE_OFFSET": ({"attempt": 1, "data": {"within_tol": True, "remaining_ok": True, "offset_mm": 5.0}},
                     {"attempt": 1, "data": {"within_tol": False, "remaining_ok": False, "offset_mm": 14.0}}),
    "PLAN_UNKNOWN": ({"attempt": 1, "data": {"largest_box": False}}, {"attempt": 1, "data": {"largest_box": True}}),
    "T1_LOW_CONF": ({"attempt": 1, "data": {"affects_plan": False, "prob": 0.82}},
                    {"attempt": 1, "data": {"affects_plan": True, "prob": 0.72, "attr": "temperature"}}),
    "NEW_OBJECT": ({"attempt": 1, "data": {"in_order": False, "product": "JELLY"}},
                   {"attempt": 1, "data": {"in_order": True, "product": "OREO"}}),
    "SUSPECT_HIDDEN": ({"attempt": 1, "data": {"lift_mm": 12.0, "max_lift_mm": 80.0}},
                       {"attempt": 1, "data": {"lift_mm": 95.0, "max_lift_mm": 80.0}}),
}

# 가짜 LLM (실제 API 를 부르지 않음). 각 갈래를 눈으로 보려고 둔다
FAKE_LLMS = {
    "none": "LLM 없음 (지금 실물과 같음)",
    "fake": "가짜 LLM: 허용 목록 첫 행동",
    "bad": "가짜 LLM: 목록 밖 답",
    "slow": "가짜 LLM: 늦게 답 (시간 초과)",
    "broken": "가짜 LLM: JSON 아님",
}
TRY_TIMEOUT_S = 1.0     # 시험에서는 시간 초과를 빨리 보이려고 짧게


def fake_complete(kind: str, delay: float = 0.25):
    def complete(prompt: str) -> str:
        _, _, user = prompt.partition("\n상태:\n")
        allowed = json.loads(user).get("allowed", [SAFE_DEFAULT])
        if kind == "slow":
            time.sleep(TRY_TIMEOUT_S + 0.5)
        time.sleep(delay)
        if kind == "bad":
            return '{"action": "move_arm_now", "reason": "목록에 없는 행동"}'
        if kind == "broken":
            return "음... 아마 건너뛰는 게 좋겠습니다"
        pick = next((a for a in allowed if a != SAFE_DEFAULT), SAFE_DEFAULT)
        return json.dumps({"action": pick, "reason": "가짜 LLM: 허용 목록 첫 행동"}, ensure_ascii=False)
    return complete


def decider_for(kind: str) -> LLMDecider | None:
    if kind in ("", "none", None):
        return None
    if kind not in FAKE_LLMS:
        raise ValueError(f"llm 은 {' | '.join(FAKE_LLMS)}: {kind!r}")
    return LLMDecider(fake_complete(kind))


def try_event(kind: str, case: str = "llm", llm: str = "fake", used_calls: int = 0, long_state: bool = False,
              cfg: HarnessConfig | None = None) -> dict:
    """사건 하나를 하네스에 넣고 판단 기록(step 포함)을 돌려준다."""
    if kind not in PRESETS:
        raise ValueError(f"모르는 사건 {kind!r}")
    code_p, llm_p = PRESETS[kind]
    p = (llm_p or code_p) if case == "llm" else code_p
    data = dict(p["data"])
    if long_state:      # 입력 토큰 상한 갈래를 보려고 상태를 길게
        data["history"] = [{"t": i, "note": "지난 관측 기록 " * 4} for i in range(120)]
    cfg = replace(cfg or HarnessConfig(), llm_timeout_s=TRY_TIMEOUT_S)
    h = Harness(decider_for(llm), cfg)
    h.llm_calls = max(0, int(used_calls))
    h.handle(Event(kind, "OREO#1", attempt=int(p["attempt"]), data=data))
    rec = dict(h.decisions[-1])
    if long_state:
        rec["data"] = {**p["data"], "history": f"… {len(data['history'])}개 (길게 만든 상태)"}
    rec["llm"] = llm
    rec["case"] = case if llm_p or case == "code" else "code"
    return rec


def harness_spec(cfg: HarnessConfig | None = None) -> dict:
    c = cfg or HarnessConfig()
    body = {"q_budget": [f"주문 1건에 최대 {c.max_llm_calls}번"], "q_tokens": [f"≤ {c.max_prompt_tokens} 토큰 (어림)"],
            "q_reply": [f"{c.llm_timeout_s:g} s 안 · JSON"]}
    nodes = [{**n, "body": body.get(n["id"], n["body"])} for n in LADDER_NODES]
    return {
        "viewBox": [0, 0, 760, 930],
        "nodes": nodes,
        "edges": {k: {"d": d, "label": lbl} for k, (d, lbl) in LADDER_EDGES.items()},
        "paths": {k: {"nodes": n, "edges": e, "text": STEPS[k]} for k, (n, e) in LADDER_PATHS.items()},
        "allowed": ALLOWED,
        "safe_default": SAFE_DEFAULT,
        "rules": _rules(c),
        "presets": {k: {"code": v[0], "llm": v[1]} for k, v in PRESETS.items()},
        "fake_llms": FAKE_LLMS,
        "config": {"max_llm_calls": c.max_llm_calls, "llm_timeout_s": c.llm_timeout_s,
                   "max_prompt_tokens": c.max_prompt_tokens, "try_timeout_s": TRY_TIMEOUT_S},
        "system_prompt": SYSTEM,
        "ladder": [
            ["L0", "예측 깊이 잔차", "매 프레임, 차이 없으면 계속", "수 ms · CPU"],
            ["L1", "근처 다시 재기", "작은 변위면 목표만 고침", "10 ms 안"],
            ["L2", "영역 YOLO", "침입 · 큰 변위일 때 그 영역만", "수십 ~ 수백 ms"],
            ["L3", "남은 물건 재계획", "fastpack, 놓인 것 고정", "0.01 ~ 수 s"],
            ["L4", "LLM 판단", "규칙으로 애매한 사건만 · 허용 행동 1개", "수 s · API 요금"],
            ["L5", "사람", "/alert 로 알리고 멈춤", "사람 시간"],
        ],
        "code_path": "pack_core/orchestrator/harness.py",
    }


# ───────────────────────────── 2. plan-agents 에이전트 (viewBox 0 0 1000 560)
AGENT_GROUPS = [
    ("see", "① 보기", ["observe_table", "get_properties", "list_boxes"]),
    ("plan", "② 상자 · 배치 계획", ["try_pack", "optimize_motion", "pack_most", "commit_plan", "optimize_route"]),
    ("act", "③ 놓기 · 확인 (폐루프)", ["execute_next_step", "verify_step", "retry_step", "accept_step",
                                    "replan_remaining"]),
    ("end", "④ 마무리", ["final_check", "start_next_box", "abort"]),
]
TOOL_TEXT = {
    "observe_table": "고정 카메라로 작업대 인식", "get_properties": "DB 물성 (크기 · 온도 · 무게)",
    "list_boxes": "상자 목록 (작은 순)", "try_pack": "상자 하나에 배치 계산",
    "optimize_motion": "움직임 가장 적은 계획 후보", "pack_most": "다 안 들어갈 때 최대한",
    "commit_plan": "계획 확정", "optimize_route": "놓는 순서만 빠르게",
    "execute_next_step": "다음 물건 집어 놓기", "verify_step": "손목 · 고정 카메라로 확인",
    "retry_step": "다시 놓기 (횟수 제한)", "accept_step": "어긋난 자리 인정",
    "replan_remaining": "남은 물건만 다시 계획", "final_check": "상자 전체 최종 확인",
    "start_next_box": "남은 물건으로 다음 상자", "abort": "멈추고 UI 에 이유",
}
AGENT_GUARDS = [
    "더 작은 상자를 모두 시도해야 commit_plan 됨",
    "optimize_route 전에는 execute_next_step 막힘",
    "verify_step 없이 다음 물건 금지",
    "다시 놓기 횟수 제한 · 물리 문제 있으면 accept_step 거부",
]


def agent_spec() -> dict:
    nodes, x0, colw, gap = [], 20, 228, 16
    for gi, (gid, title, tools) in enumerate(AGENT_GROUPS):
        x = x0 + gi * (colw + gap)
        for ti, t in enumerate(tools):
            nodes.append({"id": t, "group": gid, "x": x, "y": 262 + ti * 56, "w": colw, "h": 46,
                          "title": t, "body": TOOL_TEXT[t]})
    return {
        "viewBox": [0, 0, 1000, 560],
        "agent": {"x": 330, "y": 14, "w": 340, "h": 78, "title": "LLM 에이전트",
                  "body": ["LangChain create_agent · OpenAI", "다음에 부를 tool 하나를 고름"]},
        "guard": {"x": 20, "y": 130, "w": 960, "h": 70, "title": "하네스 (session.py) — LLM 이 아니라 코드가 강제",
                  "rules": AGENT_GUARDS},
        "groups": [{"id": g, "title": t, "x": x0 + i * (colw + gap), "w": colw} for i, (g, t, _) in enumerate(AGENT_GROUPS)],
        "tools": nodes,
        "code_path": "ws/src/plan-agents/test (agent/llm_agent.py · tools.py · session.py)",
        "note": "시험본입니다. launch 에 들어 있지 않아 지금 시스템에서는 돌지 않고, 저장된 실행 기록만 다시 보여 줍니다.",
    }


def find_repo_root() -> str:
    """COBOT2_ROOT → 지금 폴더 · 이 파일 위치에서 위로 data/ontology/packing.ttl 이 있는 폴더. 없으면 ""."""
    if os.environ.get("COBOT2_ROOT"):
        return os.path.expanduser(os.environ["COBOT2_ROOT"])
    for start in (Path.cwd(), Path(__file__).resolve()):
        for d in [start, *start.parents]:
            if (d / "data" / "ontology" / "packing.ttl").is_file():
                return str(d)
    return ""


def runs_dir(repo_root: str | Path | None) -> Path | None:
    if not repo_root:
        return None
    d = Path(repo_root) / "ws" / "src" / "plan-agents" / "test" / "runs"
    return d if d.is_dir() else None


def list_agent_runs(repo_root) -> list[dict]:
    d = runs_dir(repo_root)
    if d is None:
        return []
    out = []
    for f in sorted(d.glob("*/report.json"), reverse=True):
        try:
            j = json.loads(f.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        res = j.get("result") or {}
        calls = res.get("tool_calls") or []
        out.append({"name": f.parent.name, "mode": j.get("mode", ""), "box_id": j.get("box_id"),
                    "finished": j.get("finished"), "n_tool_calls": len(calls),
                    "seconds": res.get("seconds"), "llm": bool(calls)})
    return out


# session 기록(events) kind → tool 이름 (규칙 정책 baseline 은 tool_calls 가 없어 기록으로 다시 보여 줌)
EVENT_TOOL = {"observe_table": "observe_table", "try_pack": "try_pack", "optimize_motion": "optimize_motion",
              "pack_most": "pack_most", "commit": "commit_plan", "optimize_route": "optimize_route",
              "execute": "execute_next_step", "verify": "verify_step", "retry": "retry_step", "accept": "accept_step",
              "replan": "replan_remaining", "final_check": "final_check", "start_next_box": "start_next_box",
              "abort": "abort"}


def _steps(calls: list, events: list) -> list[dict]:
    """tool 호출마다 같은 tool 의 session 기록을 순서대로 짝지음. 호출이 없으면(규칙 정책) 기록만."""
    evs = [(EVENT_TOOL.get(e.get("kind")), e) for e in events]
    if not calls:
        return [{"tool": t, "input": "", "event": e} for t, e in evs if t]
    out, k = [], 0
    for c in calls:
        ev = None
        for j in range(k, len(evs)):
            if evs[j][0] == c.get("tool"):
                ev, k = evs[j][1], j + 1
                break
        out.append({"tool": c.get("tool"), "input": c.get("input", ""), "event": ev})
    return out


def load_agent_run(repo_root, name: str) -> dict:
    d = runs_dir(repo_root)
    if d is None or "/" in name or "\\" in name or name.startswith("."):
        raise FileNotFoundError(name)
    f = d / name / "report.json"
    j = json.loads(f.read_text(encoding="utf-8"))
    res = j.get("result") or {}
    return {"name": name, "mode": j.get("mode", ""), "box_id": j.get("box_id"), "box_name": j.get("box_name"),
            "tried": j.get("tried"), "faults": j.get("faults"),
            "steps": _steps(res.get("tool_calls") or [], j.get("events", [])),
            "llm": bool(res.get("tool_calls")), "final": res.get("final_json"),
            "seconds": res.get("seconds"), "tokens": res.get("tokens")}
