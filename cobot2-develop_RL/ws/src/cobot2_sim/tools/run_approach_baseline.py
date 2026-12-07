"""접근 · 파지 규칙 기준선 (규칙은 cobot2_sim.approach_rule). 물건 · 자세별 성공률을 출력한다.

--preset residual(기본, 3종) · residual7(7종 + 누운 초코비 +30°) · ppo(3종, 기울기 끔 · 스텝 5 mm)
--workers N 이면 seed 를 N 묶음으로 나눠 동시에 돌린다 (판 순서 = seed 순서 그대로 저장 → 짝 비교 가능).

실행 (저장소 최상위):
  PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=egl \\
    ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/run_approach_baseline.py --episodes 100 --save
  ... --preset residual7 --episodes 300 --workers 8      (맥: MUJOCO_GL=cgl, 노트북은 메모리 때문에 --workers 2 까지)
  ... --rule-table residual_v1   (잔차 RL 이 찾은 보정을 넣은 규칙, cobot2_sim.rule_tables)
  ... --preset residual7 --episodes 300 --model <잔차 모델 zip>   (잔차 정책 평가, 12-02 23:45 추가:
      같은 seed 순서로 kind=policy 저장 → 기준선과 짝 비교. 판 시작 관측으로 보정 1번 → 규칙이 끝까지)
"""

from __future__ import annotations

import argparse
import collections
from dataclasses import asdict
from datetime import datetime
import multiprocessing
import sys

from cobot2_sim.approach_config import ApproachConfig, PRESETS, ResidualRanges
from cobot2_sim.approach_eval import eval_seeds, run_episodes
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.approach_rule import RULE_SETTINGS, RuleController
from cobot2_sim.gym_residual import offsets_from_action
from cobot2_sim.rl_store import RunStore
from cobot2_sim.rule_tables import RULE_TABLES, RuleTable, offsets_for


def main() -> None:
    args = parse_args()
    config = PRESETS[args.preset]()
    rows = run_split(args.preset, args.rule_table, eval_seeds(args.episodes), args.workers, args.model)
    report(rows)
    if args.save:
        save(rows, args, config)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--episodes", type=int, default=70, help="평가 seed 수 (학습 평가와 같은 seed)")
    parser.add_argument("--save", action="store_true", help="rl_results.sqlite 에 kind=rule 로 저장")
    parser.add_argument("--note", default="")
    parser.add_argument("--preset", choices=sorted(PRESETS), default="residual")
    parser.add_argument("--rule-table", choices=sorted(RULE_TABLES), default="none",
                        help="규칙 보정표 (none = 공통 기준선)")
    parser.add_argument("--workers", type=int, default=1, help="동시에 돌릴 시뮬 수")
    parser.add_argument("--model", default=None, help="잔차 정책 zip (주면 규칙표 대신 정책이 판마다 보정)")
    return parser.parse_args()


def run_split(preset: str, table_name: str, seeds: list[int], workers: int, model: str | None = None) -> list:
    """seed 를 연속 묶음으로 나눠 돌리고 순서대로 이어 붙인다 (판 순서가 seed 순서와 같아야 짝 비교가 됨)."""
    if workers <= 1:
        return run_chunk(preset, table_name, seeds, model)
    size = -(-len(seeds) // workers)
    chunks = [seeds[k:k + size] for k in range(0, len(seeds), size)]
    method = "spawn" if sys.platform == "darwin" else "fork"   # 맥은 fork 계열에서 MuJoCo 자식이 죽음 (12-02)
    with multiprocessing.get_context(method).Pool(len(chunks)) as pool:
        parts = pool.starmap(run_chunk, [(preset, table_name, chunk, model) for chunk in chunks])
    return [row for part in parts for row in part]


def run_chunk(preset: str, table_name: str, seeds: list[int], model: str | None = None) -> list:
    env = ApproachGraspEnv(PRESETS[preset]())
    actor, kind = (_policy_actor(model), "policy") if model else (_rule_actor(RULE_TABLES[table_name]), "rule")
    try:
        return run_episodes(env, actor, seeds, kind)
    finally:
        env.close()


def _rule_actor(table: RuleTable):
    """에피소드마다 (물건, 잰 자세)에 맞는 보정으로 규칙을 만든다 (reset 뒤에 불림)."""
    def make(env: ApproachGraspEnv):
        rule = RuleController(env, offsets_for(table, env.product_id, env.seen_pose))
        return lambda _obs: rule.action()
    return make


def _policy_actor(model_path: str):
    """판 첫 관측(reset 직후)으로 정책이 보정을 1번 고르고, 그 보정으로 규칙이 끝까지 (gym_residual 과 같음)."""
    from stable_baselines3 import PPO   # 정책 평가 때만 필요
    model = PPO.load(model_path, device="cpu")

    def make(env: ApproachGraspEnv):
        rule = None

        def act(obs):
            nonlocal rule
            if rule is None:
                action = model.predict(obs, deterministic=True)[0]
                rule = RuleController(env, offsets_from_action(action, ResidualRanges()))
            return rule.action()
        return act
    return make


def save(rows, args: argparse.Namespace, config: ApproachConfig) -> None:
    kind = "policy" if args.model else "rule"
    suffix = "" if args.rule_table == "none" or args.model else f"_{args.rule_table}"
    run_id = datetime.now().strftime("%Y-%m-%d_%H%M") + f"_{kind}_{args.preset}{suffix}"
    settings = {"env": asdict(config), "rule": RULE_SETTINGS, "preset": args.preset, "model": args.model,
                "ranges": asdict(ResidualRanges()) if args.model else None,
                "rule_table": {f"{pid}/{pose}": asdict(o) for (pid, pose), o in RULE_TABLES[args.rule_table].items()}}
    store = RunStore()
    store.start_run(run_id, kind, settings, 0, None, args.note)
    store.add_eval(run_id, kind, 0, rows)
    store.finish_run(run_id)
    store.close()
    print(f"저장: {run_id}")


def report(rows) -> None:
    groups = collections.defaultdict(collections.Counter)
    for row in rows:
        groups[(row.product_id, row.pose)][row.reason] += 1
    for (pid, pose), reasons in sorted(groups.items()):
        print(f"{pid} {pose:<9} 성공 {reasons['success']}/{sum(reasons.values())}  {dict(reasons)}")
    total = collections.Counter(row.reason for row in rows)
    print(f"전체 성공 {total['success']}/{len(rows)} ({100 * total['success'] / len(rows):.0f} %)  {dict(total)}")


if __name__ == "__main__":
    main()
