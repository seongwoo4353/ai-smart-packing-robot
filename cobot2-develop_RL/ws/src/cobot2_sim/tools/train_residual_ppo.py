"""잔차 RL 학습 (PPO, 한 판에 결정 1번: 규칙 목표 보정값). 일반 PPO(train_approach_ppo.py) 와 설정 · 모델 따로.

실행 (저장소 최상위, 화면 없음):
  export PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=egl
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/train_residual_ppo.py --timesteps 20000 --envs 6 --note "..."
  2차 (12-03 00:20, 7종 · 기준선 v1.6): ... --preset residual7 --timesteps 6000 --envs 10 --seed 0 --note "잔차 2차 seed 0"
  최종 평가 (같은 seed 300판, 기준선과 짝 비교): run_approach_baseline.py --preset residual7 --episodes 300 --model <zip> --save
결과: ~/cobot2_rl_runs/<날짜_시각>_residual/ (config.json, episodes.jsonl, model_*.zip, best/, tb/)
      평가는 규칙 기준선(run_approach_baseline.py --preset residual)과 같은 seed. 행동 0 = 규칙.
"""

from __future__ import annotations

import argparse
import collections
from dataclasses import asdict
from datetime import datetime
import importlib.util
import json
import math
from pathlib import Path

import numpy as np

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from cobot2_sim.approach_config import PRESETS, ResidualRanges
from cobot2_sim.approach_eval import eval_seeds, success_rate
from cobot2_sim.gym_residual import ResidualGraspGym, offsets_from_action, run_rule_episode
from cobot2_sim.rl_store import RUNS_DIR, EpisodeRow, RunStore
from train_approach_ppo import VEC_ENV_KWARGS, EpisodeRecorder

# 한 판 = 결정 1번이라 미래 보상이 없음 (gamma 는 의미 없음). 판이 길어(규칙이 수십 스텝) n_steps 를 작게
# 2차 (12-03 00:20, 사용자 OK): n_steps 64 → 16. 64 × 환경 10 = 640판마다 1번 고침 → 2,560판에 4번뿐 · std 0.98 [확인됨]
#   → 16 × 10 = 160판마다 (batch 80 = 160 의 절반). 처음 탐색 폭 std 1.0 → 0.5: 1.0 이면 보정이 자주 ±1 끝까지 튐,
#   잔차는 규칙 근처를 고치는 것 [추정]. 이어서 학습(--resume)은 저장된 모델의 설정을 씀
PPO_SETTINGS = dict(n_steps=16, batch_size=80, n_epochs=10, learning_rate=3e-4, gamma=0.99,
                    gae_lambda=0.95, ent_coef=0.0,
                    policy_kwargs=dict(net_arch=[128, 128], log_std_init=math.log(0.5)))


class ResidualEval(BaseCallback):
    """every 결정마다 같은 seed 로 평가 → 물건 · 자세별 저장, 최고 성공률 모델 저장."""

    def __init__(self, store: RunStore, run_id: str, folder: Path, args: argparse.Namespace):
        super().__init__()
        self.store, self.run_id, self.folder = store, run_id, folder
        self.every, self.seeds = args.eval_every, eval_seeds(args.eval_episodes)
        self.gym, self.best = ResidualGraspGym(PRESETS[args.preset](), ResidualRanges()), -1.0

    def _on_training_start(self) -> None:
        self._next = (self.num_timesteps // self.every + 1) * self.every

    def _on_step(self) -> bool:
        if self.num_timesteps >= self._next:
            self._next += self.every
            self.evaluate()
        return True

    def evaluate(self) -> None:
        results = [self._episode(seed) for seed in self.seeds]
        rows = [row for row, _ in results]
        self.store.add_eval(self.run_id, "eval", self.num_timesteps, rows)
        rate = success_rate(rows)
        self.logger.record("eval/success_rate", rate)
        print(f"[평가] 결정 {self.num_timesteps}: 성공 {rate:.0%} ({len(rows)} 회, 규칙 기준선과 같은 seed)", flush=True)
        self._report_offsets(results)
        if rate > self.best:
            self.best = rate
            self.model.save(self.folder / "best" / "best_model")

    def _episode(self, seed: int) -> tuple[EpisodeRow, object]:
        obs, _ = self.gym.env.reset(seed=seed)
        action = self.model.predict(obs, deterministic=True)[0]
        offsets = offsets_from_action(action, self.gym.ranges)
        total, steps, info = run_rule_episode(self.gym.env, offsets)
        return EpisodeRow.from_info("eval", self.num_timesteps, info, total, steps), offsets

    def _report_offsets(self, results) -> None:
        """물건 · 자세별 성공 수와 정책이 고른 보정 평균 (방향이 이상하면 여기서 보임). eval_offsets.jsonl 에도 씀."""
        groups = collections.defaultdict(list)
        for row, offsets in results:
            groups[(row.product_id, row.pose)].append((row.reason == "success", offsets))
        lines = []
        for (pid, pose), items in sorted(groups.items()):
            wins = sum(ok for ok, _ in items)
            mean = {key: float(np.mean([getattr(o, key) for _, o in items]))
                    for key in ("depth_m", "side_m", "tilt_rad", "force_shift")}
            lines.append({"timesteps": self.num_timesteps, "product_id": pid, "pose": pose,
                          "successes": wins, "episodes": len(items), **mean})
            print(f"    {pid} {pose:<9} 성공 {wins}/{len(items)} | 깊이 {mean['depth_m'] * 1000:+5.1f} mm "
                  f"옆 {mean['side_m'] * 1000:+4.1f} mm 기울기 {np.degrees(mean['tilt_rad']):+4.1f}° "
                  f"힘 비율 {mean['force_shift']:+.2f}", flush=True)
        with (self.folder / "eval_offsets.jsonl").open("a", encoding="utf-8") as out:
            out.writelines(json.dumps(line, ensure_ascii=False) + "\n" for line in lines)

    def _on_training_end(self) -> None:
        self.gym.close()


def main() -> None:
    args = parse_args()
    config, ranges = PRESETS[args.preset](), ResidualRanges()
    run_id = datetime.now().strftime("%Y-%m-%d_%H%M") + f"_{args.preset}"   # residual · residual7
    folder = RUNS_DIR / run_id
    folder.mkdir(parents=True, exist_ok=False)
    settings = {"env": asdict(config), "ranges": asdict(ranges), "ppo": PPO_SETTINGS, "args": vars(args)}
    (folder / "config.json").write_text(json.dumps(settings, indent=2, default=str), encoding="utf-8")
    store = RunStore()
    store.start_run(run_id, "train", settings, args.seed, str(args.resume) if args.resume else None, args.note)

    train_env = make_vec_env(ResidualGraspGym, n_envs=args.envs, seed=args.seed, vec_env_cls=SubprocVecEnv,
                             env_kwargs={"config": config, "ranges": ranges}, vec_env_kwargs=VEC_ENV_KWARGS)
    model = load_or_make_model(train_env, args, folder)
    callbacks = [EpisodeRecorder(store, run_id, folder),
                 ResidualEval(store, run_id, folder, args),
                 CheckpointCallback(save_freq=max(1, args.save_every // args.envs), save_path=str(folder),
                                    name_prefix="model")]
    print(f"[시작] {run_id} (결정 {model.num_timesteps} 부터, 환경 {args.envs} 개)", flush=True)
    try:
        model.learn(total_timesteps=args.timesteps, callback=callbacks, progress_bar=False,
                    reset_num_timesteps=args.resume is None)
    finally:
        model.save(folder / "model_last")
        train_env.close()
        store.finish_run(run_id)
        store.close()
    print(f"저장 위치: {folder}")


def load_or_make_model(env, args, folder: Path) -> PPO:
    tb = str(folder / "tb") if importlib.util.find_spec("tensorboard") else None
    if args.resume is not None:
        return PPO.load(args.resume, env=env, seed=args.seed, tensorboard_log=tb)
    return PPO("MlpPolicy", env, seed=args.seed, verbose=1, tensorboard_log=tb, **PPO_SETTINGS)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--timesteps", type=int, default=20_000, help="결정 수 (= 판 수)")
    parser.add_argument("--preset", choices=("residual", "residual7"), default="residual7",
                        help="residual = 3종 (1차) · residual7 = 7종 (2차, 기본)")
    parser.add_argument("--envs", type=int, default=6)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--eval-every", type=int, default=2_000)
    parser.add_argument("--eval-episodes", type=int, default=100)
    # 체크포인트 간격 (판). 평가와 따로: watch_approach_policy.py --residual 로 중간 모습을 자주 보려고 (12-02 23:59)
    parser.add_argument("--save-every", type=int, default=500)
    parser.add_argument("--resume", type=Path, default=None, help="이어서 학습할 모델 zip")
    parser.add_argument("--note", default="")
    return parser.parse_args()


if __name__ == "__main__":
    main()
