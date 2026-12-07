"""S5 baseline(규칙만) vs LLM 비교표 (설계 6장 S5).

같은 가상 상황을 지휘(Conductor)에 판단자만 바꿔 돌리고 성공률 · LLM 호출 수 · 토큰 · 판단 시간 · 주문 시간을 표로 낸다.
판단자
  none      규칙만 (LLM 없음 → 코드 규칙으로 못 풀면 안전 기본값 ask_human)
  scripted  가짜 LLM: 허용 목록에서 미리 정한 순서로 고름 (네트워크 없음, 시험 · 기준용)
  openai    실제 LLM (OPENAI_API_KEY 필요, 요금 · 외부 전송 있음 → 사람이 직접 켬)

python3 -m pack_core.eval.compare                       # 규칙만 vs 가짜 LLM, 전 상황
python3 -m pack_core.eval.compare --deciders none openai --seeds 1 2 3 --json out.json
pack_sim 이 필요하다 (가상 세계). 실물 비교는 S7 이후 같은 표 형식으로.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from typing import Callable

from ..orchestrator.conductor import Conductor, ConductorConfig
from ..orchestrator.harness import LLMDecider

# 가짜 LLM 이 고르는 순서 (안전하고 일이 진행되는 쪽 먼저, ask_human 은 마지막)
PREFER = ("skip_item", "reobserve_all", "alt_grasp", "replan_remaining", "accept", "wait_more",
          "track_as_obstacle", "confirm_user", "ask_human")
NAME = {"none": "규칙만", "scripted": "가짜 LLM", "openai": "LLM (gpt-4o)"}


def scripted_complete(prompt: str) -> str:
    state = json.loads(prompt.partition("\n상태:\n")[2] or "{}")
    allowed = state.get("allowed") or ["ask_human"]
    pick = next((a for a in PREFER if a in allowed), allowed[0])
    return json.dumps({"action": pick, "reason": "가짜 LLM 순서 규칙"}, ensure_ascii=False)


def _openai() -> LLMDecider:
    if not os.environ.get("OPENAI_API_KEY"):
        raise RuntimeError("OPENAI_API_KEY 가 없음 → openai 비교는 키를 넣고 사람이 직접 켠다")
    from ..orchestrator.harness import openai_complete
    return LLMDecider(openai_complete())


DECIDERS: dict[str, Callable[[], LLMDecider | None]] = {
    "none": lambda: None,
    "scripted": lambda: LLMDecider(scripted_complete),
    "openai": _openai,
}


def run_one(scenario: str, decider: str, seed: int = 1, cfg: ConductorConfig | None = None) -> dict:
    from pack_sim.field import SimField
    from pack_sim.scenarios import build

    sc = build(scenario, seed)
    fld = SimField(sc.world)
    fld.robot.place_errors = list(sc.place_errors)
    c = Conductor(fld, sc.catalog, sc.boxes, sc.box_at, cfg or ConductorConfig(), decider=DECIDERS[decider]())
    t0 = time.monotonic()
    r = c.run(sc.order)
    wall = time.monotonic() - t0
    decs = r.decisions
    return {"scenario": scenario, "decider": decider, "seed": seed, "success": bool(r.success), "reason": r.reason,
            "order_s": float(r.t), "wall_s": round(wall, 2),
            "llm_calls": int(c.h.llm_calls),          # 하네스가 실제로 LLM 을 부른 수 (실패한 호출 포함)
            "prompt_tokens": int(sum(d.get("prompt_tokens", 0) for d in decs)),
            "decide_s": round(sum(d.get("latency_s", 0.0) for d in decs), 3),
            "decisions": {k: sum(1 for d in decs if d["by"] == k) for k in ("code", "llm", "fallback")},
            "fixes": sum(1 for e in r.events if e["kind"] == "PLACE_FIX"),
            "versions": len(r.versions), "skipped": list(r.skipped)}


def compare(scenarios=None, deciders=("none", "scripted"), seeds=(1,), cfg: ConductorConfig | None = None) -> list[dict]:
    from pack_sim.scenarios import SCENARIOS
    rows = []
    for name in scenarios or list(SCENARIOS):
        for dec in deciders:
            for s in seeds:
                rows.append(run_one(name, dec, s, cfg))
    return rows


def table_md(rows: list[dict]) -> str:
    """상황 × 판단자 표 + 판단자별 합계 (성공률 · LLM 호출 · 토큰 · 판단 시간 · 주문 시간)."""
    from pack_sim.scenarios import SCENARIOS
    decs = list(dict.fromkeys(r["decider"] for r in rows))
    out = ["| 상황 | " + " | ".join(NAME.get(d, d) for d in decs) + " |", "|---|" + "---|" * len(decs)]
    for name in dict.fromkeys(r["scenario"] for r in rows):
        cells = []
        for d in decs:
            rs = [r for r in rows if r["scenario"] == name and r["decider"] == d]
            ok = sum(r["success"] for r in rs)
            calls = sum(r["llm_calls"] for r in rs)
            t = sum(r["order_s"] for r in rs) / max(1, len(rs))
            cells.append(f"{'성공' if ok == len(rs) else ('멈춤' if ok == 0 else f'{ok}/{len(rs)}')} · LLM {calls} · {t:.0f}s")
        out.append(f"| {SCENARIOS.get(name, {}).get('name', name)} | " + " | ".join(cells) + " |")
    out += ["", "| 합계 | 성공률 | LLM 호출 | 토큰(어림) | 판단 시간 (s) | 평균 주문 시간 (s) |", "|---|---|---|---|---|---|"]
    for d in decs:
        rs = [r for r in rows if r["decider"] == d]
        n = max(1, len(rs))
        out.append(f"| {NAME.get(d, d)} | {sum(r['success'] for r in rs) / n:.0%} | {sum(r['llm_calls'] for r in rs)} | "
                   f"{sum(r['prompt_tokens'] for r in rs)} | {sum(r['decide_s'] for r in rs):.2f} | "
                   f"{sum(r['order_s'] for r in rs) / n:.1f} |")
    return "\n".join(out)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="S5 baseline(규칙만) vs LLM 비교표 (가상)")
    ap.add_argument("--scenarios", nargs="*", default=None)
    ap.add_argument("--deciders", nargs="*", default=["none", "scripted"], choices=list(DECIDERS))
    ap.add_argument("--seeds", nargs="*", type=int, default=[1])
    ap.add_argument("--json", default="", help="결과 줄들을 이 파일에 저장")
    a = ap.parse_args(argv)
    rows = compare(a.scenarios, a.deciders, a.seeds)
    print(table_md(rows))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(rows, f, ensure_ascii=False, indent=1)
        print(f"\n저장: {a.json}")


if __name__ == "__main__":
    main()
