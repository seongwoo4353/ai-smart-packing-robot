#!/usr/bin/env python3
"""학습 전후 정책 비교 (로봇 안 움직임, center_offset 끔). 학습에 안 쓴 주문을 모든 상자에서 푼다.

  ppo_compare.py --orders eval.jsonl 이름=모델.pt 무작위=uniform ...
기존 알고리즘으로 담을 수 있는 (주문, 상자)만 세고, 정책은 뽑기(여러 번)와 가장 좋은 선택(greedy)을 각각 본다.
"""
import argparse
import json
import sys
from math import prod
from time import monotonic
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ws/src/packing_planner"))
import torch                                                                                 # noqa: E402

from packing_planner.phase2 import (PackingEnv, PlanTimeout, envelope_extents, floor_cells, floor_distance,  # noqa: E402
                                    improvement, max_floor_cells)
from packing_planner.phase2_baseline import baseline_plan, reference_plan                                     # noqa: E402
from packing_planner.phase2_cli import load_orders, step_stats                                # noqa: E402
from packing_planner.phase2_ppo import TwoPolicy, load_policy, rollout                        # noqa: E402
from packing_planner.phase2_setup import real_setup                                           # noqa: E402


def measure(placed, items, box):
    return (floor_cells(placed) / max_floor_cells(items, box), floor_distance(placed), prod(envelope_extents(placed)) / box.volume)


def uniform_policy():
    """모든 후보를 똑같이 뽑는 정책 (무작위 평균과 비교)."""
    policy = TwoPolicy()
    for layer in (policy.actor_a, policy.actor_b):
        torch.nn.init.zeros_(layer.weight)
        torch.nn.init.zeros_(layer.bias)
    return policy


def order_rate(trace):
    kept = [r["order"] > 0 for r in trace if r["kept"]]
    return sum(kept) / len(kept) if kept else float("nan")


def mean(v):
    return sum(v) / len(v) if v else float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--orders", type=Path, required=True)
    ap.add_argument("--samples", type=int, default=20)
    ap.add_argument("--json", type=Path)
    ap.add_argument("models", nargs="+")
    a = ap.parse_args()
    torch.set_num_threads(1)
    setup = real_setup()
    cases = []
    for items in load_orders(a.orders):
        for box in setup.boxes:
            plan = reference_plan(items, box, setup.grip, setup.config, setup.accept(box))
            if plan:
                cases.append((items, box, measure(plan, items, box), plan, baseline_plan(items, box, setup.grip, setup.config, setup.accept(box)) is None))
    print(f"비교 {len(cases)}개 (주문 × 상자), 그중 쌓기 등 기존 알고리즘이 못 푸는 것 {sum(c[4] for c in cases)}개")
    out = {"기준 배치": {"success": 1.0, "floor": mean([c[2][0] for c in cases]), "distance": mean([c[2][1] for c in cases]),
                        "j4": mean([c[2][2] for c in cases])}}
    for spec in a.models:
        name, path = spec.split("=", 1)
        policy = uniform_policy() if path == "uniform" else load_policy(path)
        for how, count in (("뽑기", a.samples), ("greedy", 1)):
            torch.manual_seed(0)
            done, hard_done, rows, ent = 0, 0, [], []
            for items, box, _, plan, hard in cases:
                got = []
                for _ in range(count):
                    env = PackingEnv(items, box, setup.grip, setup.config, 5, accept=setup.accept(box))
                    env.objective, env.floor_first = "floor_j4", True
                    env.deadline = monotonic() + 5.0               # 5초 안에 못 담으면 실패로 셈
                    try:
                        history = rollout(env, policy, greedy=how == "greedy")
                    except PlanTimeout:
                        continue
                    if history:
                        ent.append(step_stats(policy, [history])[0])
                    if not env.remaining:
                        done += 1
                        got.append((*measure(env.placed, items, box), improvement(env.placed, plan, box), order_rate(env.trace)))
                        hard_done += hard
                rows.append([mean([g[k] for g in got]) for k in range(5)] if got else None)
            kept = [r for r in rows if r]
            out[f"{name} · {how}"] = {"success": done / (len(cases) * count), "floor": mean([r[0] for r in kept]),
                                     "distance": mean([r[1] for r in kept]), "j4": mean([r[2] for r in kept]), "improvement": mean([r[3] for r in kept]),
                                     "order": mean([r[4] for r in kept]), "hard": hard_done / max(1, count * sum(c[4] for c in cases)), "entropy": mean(ent)}
    print(f"{'':28s} 성공률  쌓기 성공  바닥(최대 대비)  XY 거리 mm   J4 비율  개선 점수  큰 것부터  엔트로피")
    for k, v in out.items():
        print(f"{k:24s} {v['success']:7.1%} {v.get('hard', float('nan')):8.1%} {v['floor']:12.4f} {v['distance']:12.2f} {v['j4']:10.4f} {v.get('improvement', 0.):9.3f} {v.get('order', float('nan')):8.1%} {v.get('entropy', float('nan')):8.3f}")
    base, rnd = out["기준 배치"], out.get("무작위 · 뽑기")
    for spec in a.models:
        name, path = spec.split("=", 1)
        if path == "uniform":
            continue
        g, s = out[f"{name} · greedy"], out[f"{name} · 뽑기"]
        checks = {"성공률이 기준 이상": g["success"] >= base["success"] - 1e-9,
                  "① 바닥이 기준보다 좋음": g["floor"] > base["floor"] + 1e-4, "② J4 가 기준보다 좋음": g["j4"] < base["j4"] - 1e-4}
        if rnd:
            checks.update({"엔트로피가 무작위의 80% 이하": s["entropy"] <= .8 * rnd["entropy"],
                           "① 바닥이 무작위 평균보다 좋음": g["floor"] > rnd["floor"] + 1e-4,
                           "② J4 가 무작위 평균보다 좋음": g["j4"] < rnd["j4"] - 1e-4})
        out[f"{name} · 판정"] = checks
        print(f"{name}: " + ("통과" if all(checks.values()) else "미통과 — " + ", ".join(k for k, v in checks.items() if not v)))
    if a.json:
        a.json.write_text(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
