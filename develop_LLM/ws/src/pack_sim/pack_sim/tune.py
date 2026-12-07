"""가상에서 판정 숫자 찾기 + 실행 중 조정 흉내.

  python3 -m pack_sim.tune search --n 6 --random 8           # offline_search: 제약 통과 · 목적 최소
  python3 -m pack_sim.tune online --episodes 300 --batch 10    # OnlineTuner: 고장이 섞여 들어오는 '실행' 흉내
  python3 -m pack_sim.tune check  --n 10                      # 기본값으로 지표 · 제약 표만

(pack_core 가 경로에 있어야 함: colcon 빌드 뒤 또는 PYTHONPATH=../pack_core)
"""
from __future__ import annotations

import argparse
import json
from dataclasses import replace

import numpy as np

from pack_core.eval.constraints import DEFAULT_CONSTRAINTS, Objective, check, defaults, feasible
from pack_core.eval.metrics import EpisodeRecord, summarize
from pack_core.eval.tuner import OnlineTuner, fmt, offline_search, pareto
from pack_core.orchestrator.harness import HarnessConfig
from pack_core.world.residual import ResidualConfig
from pack_core.world.scene import Scene

from .bench import JELLY, KINDS, OREO, sample_fault
from .episode import EpisodeConfig, run_pick
from .world import SimWorld


def episode_config(p: dict, **kw) -> EpisodeConfig:
    """튜너 값 → 에피소드 설정 (나머지는 기본값)."""
    base = EpisodeConfig(**kw)
    res = replace(base.residual, kappa=p["kappa"], gone=p["gone"], moved=p["moved"], min_area_mm2=p["min_area_mm2"])
    har = replace(base.harness, eta=p["eta"])
    return replace(base, residual=res, harness=har, hold_s=p["hold_s"], closed_hz=p["closed_hz"])


def run_one(p: dict, kind: str, rng, seed: int) -> EpisodeRecord:
    fl = sample_fault(kind, rng)
    w = SimWorld(Scene(0.0, [OREO, JELLY]), fl, seed=seed)
    r = run_pick(w, Scene(0.0, [OREO, JELLY]), "OREO#1", episode_config(p))
    return EpisodeRecord.from_result(kind, r, p)


def evaluate(p: dict, n: int = 6, seed: int = 0, kinds=KINDS) -> dict:
    """고장마다 n 회 (같은 seed 면 같은 고장 → 값끼리 공정 비교)."""
    recs = []
    for kind in kinds:
        rng = np.random.default_rng(seed)
        for i in range(n):
            recs.append(run_one(p, kind, rng, seed + i))
    return summarize(recs)


def table(summary: dict, constraints=DEFAULT_CONSTRAINTS) -> str:
    rows = [f"{'제약':<16}{'종류':<9}{'지표':<28}{'값':>9}  목표      판정"]
    for ch in check(summary, constraints):
        c = ch.constraint
        v = "-" if ch.value is None else f"{ch.value:.3g}"
        rows.append(f"{c.name:<16}{c.kind:<9}{c.metric:<28}{v:>9}  {c.op} {c.target:<6g} {'O' if ch.ok else 'X'}")
    a = summary["all"]
    rows.append(f"목적 {Objective()(summary):.1f}  (인식 {a['frames_mean']:.1f} · 시간 {a['time_mean_s']:.2f}s · "
                f"YOLO {a['yolo_mean']:.2f} · LLM {a['llm_calls_mean']:.2f})")
    for f, b in summary["by_fault"].items():
        rows.append(f"  {f:<10} 바른 결과 {b['correct_rate']:.0%}  헛집기 {b['missed']}  인식 {b['frames_mean']:.1f}  "
                    f"시간 {b['time_mean_s']:.2f}s")
    return "\n".join(rows)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["search", "online", "check"])
    ap.add_argument("--n", type=int, default=6, help="고장마다 시행 수 (search · check)")
    ap.add_argument("--random", type=int, default=8)
    ap.add_argument("--refine", type=int, default=1)
    ap.add_argument("--episodes", type=int, default=300)
    ap.add_argument("--batch", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="", help="결과 JSON 경로 (비우면 저장 안 함)")
    a = ap.parse_args(argv)

    if a.cmd == "check":
        s = evaluate(defaults(), a.n, a.seed)
        print(table(s))
        out = {"params": defaults(), "summary": s}
    elif a.cmd == "search":
        res = offline_search(lambda p: evaluate(p, a.n, a.seed), n_random=a.random, n_refine=a.refine, seed=a.seed,
                             log=lambda m: print(m, flush=True))
        print("\n가장 좋은 값:", fmt(res.best))
        print(table(res.best_summary))
        print("\n앞줄 (오경보 ↔ 인식 횟수):")
        for h in pareto(res.history):
            print(f"  오경보 {h['summary']['all']['false_alarm_rate']:.0%}  인식 {h['summary']['all']['frames_mean']:.1f}"
                  f"  최저 바른 결과 {h['summary']['all']['min_correct_rate']:.0%}  ← {fmt(h['params'])}")
        out = {"best": res.best, "best_summary": res.best_summary, "history": res.history}
    else:
        tuner = OnlineTuner(batch=a.batch, seed=a.seed)
        rng = np.random.default_rng(a.seed + 100)
        mix = ["none"] * 5 + ["push", "remove", "hand", "late_push"]          # 실물처럼 고장 없는 경우가 많음
        for i in range(a.episodes):
            kind = str(rng.choice(mix))
            r = tuner.record(run_one(tuner.params(), kind, rng, a.seed + 1000 + i))
            if r in ("accept", "revert"):
                print(f"[{i + 1:>4}] {tuner.events[-1]}", flush=True)
        print("\n최종 값:", fmt(tuner.current))
        out = {"current": tuner.current, "history": tuner.history, "events": tuner.events}
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=1, default=float)
        print("저장:", a.out)


if __name__ == "__main__":
    main()
