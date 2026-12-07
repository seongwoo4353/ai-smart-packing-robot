"""학습한 일반 PPO 정책을 규칙 기준선과 같은 평가 seed 로 N 판 평가한다 (최종 비교용, 학습과 따로).

학습 중 평가는 70판이라 기준선(100판)과 판 수가 다르다. 이 도구로 같은 100판을 돌려
물건 · 자세별로 기준선 옆에 나란히 출력하고, --save 면 rl_results.sqlite 에 kind=eval 로 남긴다.

실행 (저장소 최상위):
  export PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=cgl
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/eval_approach_policy.py \
      --model ~/cobot2_rl_runs/2026-12-02_1159_ppo/best/best_model.zip --episodes 100 --save
  ... --baseline 2026-12-02_1103_rule_residual     # 나란히 볼 규칙 기준선 (기본: 맥 기준선)
"""

from __future__ import annotations

import argparse
import collections
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

from stable_baselines3 import PPO

from cobot2_sim.approach_config import PRESETS
from cobot2_sim.approach_eval import eval_seeds, run_episodes
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.rl_store import EpisodeRow, RunStore

MAC_BASELINE_RUN = "2026-12-02_1103_rule_residual"   # 맥 규칙 기준선 61 % (100판, 노트북 1016 과 같음)


def main() -> None:
    args = parse_args()
    model = PPO.load(args.model, device="cpu")
    rows = evaluate(model, args.preset, args.episodes)
    store = RunStore()
    try:
        report(rows, baseline_counts(store, args.baseline, args.episodes))
        if args.save:
            save(store, rows, model.num_timesteps, args)
    finally:
        store.close()


def evaluate(model: PPO, preset: str, episodes: int) -> list[EpisodeRow]:
    """평가 환경은 기본이 마지막 커리큘럼 단계(+100 mm) — 학습 중 평가 · 규칙 기준선과 같다."""
    env = ApproachGraspEnv(PRESETS[preset]())
    try:
        return run_episodes(env, lambda _env: _policy_actor(model), eval_seeds(episodes), "eval",
                            model.num_timesteps)
    finally:
        env.close()


def _policy_actor(model: PPO):
    return lambda obs: model.predict(obs, deterministic=True)[0]


def baseline_counts(store: RunStore, run_id: str, episodes: int) -> dict[tuple[str, str], tuple[int, int]]:
    """기준선 판은 seed 순서로 저장돼 있으므로 앞 episodes 판만 세면 같은 seed 끼리 비교된다."""
    rows = store.query("SELECT product_id, pose, success FROM episodes WHERE run_id = ? ORDER BY id",
                       (run_id,))[:episodes]
    counts: dict[tuple[str, str], list[int]] = collections.defaultdict(lambda: [0, 0])
    for product_id, pose, success in rows:
        counts[(product_id, pose)][0] += success
        counts[(product_id, pose)][1] += 1
    return {key: (wins, total) for key, (wins, total) in counts.items()}


def report(rows: list[EpisodeRow], baseline: dict[tuple[str, str], tuple[int, int]]) -> None:
    groups: dict[tuple[str, str], collections.Counter] = collections.defaultdict(collections.Counter)
    for row in rows:
        groups[(row.product_id, row.pose)][row.reason] += 1
    print(f"{'물건 자세':<16} {'정책':>7} {'규칙':>7}  끝난 이유 (정책)")
    for key, reasons in sorted(groups.items()):
        print(f"{key[0]} {key[1]:<10} {reasons['success']:>3}/{sum(reasons.values()):<3} "
              f"{_fraction(baseline.get(key))}  {dict(reasons.most_common())}")
    total = collections.Counter(row.reason for row in rows)
    rule_wins, rule_total = map(sum, zip(*baseline.values())) if baseline else (0, 0)
    print(f"전체 정책 {total['success']}/{len(rows)} ({100 * total['success'] / len(rows):.0f} %) · "
          f"규칙 {rule_wins}/{rule_total}  {dict(total.most_common())}")


def _fraction(counts: tuple[int, int] | None) -> str:
    return f"{counts[0]:>3}/{counts[1]:<3}" if counts else "    -  "


def save(store: RunStore, rows: list[EpisodeRow], timesteps: int, args: argparse.Namespace) -> None:
    run_id = datetime.now().strftime("%Y-%m-%d_%H%M") + "_eval_ppo"
    settings = {"env": asdict(PRESETS[args.preset]()), "model": str(args.model), "preset": args.preset}
    store.start_run(run_id, "eval", settings, 0, str(args.model), args.note)
    store.add_eval(run_id, "eval", timesteps, rows)
    store.finish_run(run_id)
    print(f"저장: {run_id}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--model", type=Path, required=True, help="정책 zip (best/best_model.zip, model_*_steps.zip)")
    parser.add_argument("--episodes", type=int, default=100, help="평가 seed 수 (기준선과 같게 100)")
    parser.add_argument("--preset", choices=sorted(PRESETS), default="ppo", help="학습 때와 같은 설정")
    parser.add_argument("--baseline", default=MAC_BASELINE_RUN, help="나란히 볼 규칙 기준선 run_id")
    parser.add_argument("--save", action="store_true", help="rl_results.sqlite 에 kind=eval 로 저장")
    parser.add_argument("--note", default="")
    return parser.parse_args()


if __name__ == "__main__":
    main()
