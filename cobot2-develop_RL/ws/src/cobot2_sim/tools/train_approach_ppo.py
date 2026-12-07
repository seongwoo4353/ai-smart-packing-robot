"""일반 PPO 학습 (정책이 매 스텝 움직임, --preset ppo 기본: 3종 · 기울기 끔 · 스텝 5 mm · 시작 높이 커리큘럼).

잔차 RL 은 tools/train_residual_ppo.py (설정 · 모델 따로). 결과는 폴더 + SQLite 에 저장.

실행 (저장소 최상위, 화면 없음):
  export PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=egl
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/train_approach_ppo.py --timesteps 1000000 \
      --note "1차" 2>&1 | tee train.log
이어서 학습 (관측 · 행동 모양이 같을 때만):
  ... train_approach_ppo.py --resume ~/cobot2_rl_runs/<폴더>/model_500000_steps.zip --timesteps 500000
결과: ~/cobot2_rl_runs/<날짜_시각>_<preset>/ (config.json, episodes.jsonl, model_*.zip, best/, tb/)
      ~/cobot2_rl_runs/rl_results.sqlite (runs · episodes · evals 표, tools/rl_report.py 로 보기)
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict
from datetime import datetime
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from cobot2_sim.approach_config import PRESETS, ApproachConfig, Curriculum
from cobot2_sim.approach_eval import eval_seeds, run_episodes, success_rate
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.gym_approach import ApproachGraspGym
from cobot2_sim.rl_store import RUNS_DIR, EpisodeRow, RunStore, append_jsonl

PPO_SETTINGS = dict(n_steps=512, batch_size=256, n_epochs=10, learning_rate=3e-4, gamma=0.99,
                    gae_lambda=0.95, ent_coef=0.0, policy_kwargs=dict(net_arch=[256, 256]))
FLUSH_EVERY = 100


# 맥은 SB3 기본 forkserver 에서 자식 프로세스가 죽음 (맥 기록 12-02), spawn 은 정상.
# 우분투는 fork 그대로 (spawn 은 프로세스마다 다시 불러와 메모리를 더 씀, 노트북 7.6 GB)
VEC_ENV_KWARGS = {"start_method": "spawn"} if sys.platform == "darwin" else {}

class EpisodeRecorder(BaseCallback):
    """학습 에피소드를 모아 FLUSH_EVERY 개마다 SQLite · episodes.jsonl 에 쓴다."""

    def __init__(self, store: RunStore, run_id: str, folder: Path):
        super().__init__()
        self.store, self.run_id, self.jsonl = store, run_id, folder / "episodes.jsonl"
        self._buffer: list[EpisodeRow] = []

    def _on_training_start(self) -> None:
        self._reward = np.zeros(self.training_env.num_envs)
        self._steps = np.zeros(self.training_env.num_envs, dtype=int)

    def _on_step(self) -> bool:
        self._reward += self.locals["rewards"]
        self._steps += 1
        for index, (done, info) in enumerate(zip(self.locals["dones"], self.locals["infos"])):
            if done:
                self._buffer.append(EpisodeRow.from_info("train", self.num_timesteps, info,
                                                         float(self._reward[index]), int(self._steps[index])))
                self._reward[index], self._steps[index] = 0.0, 0
        if len(self._buffer) >= FLUSH_EVERY:
            self._flush()
        return True

    def _on_training_end(self) -> None:
        self._flush()

    def _flush(self) -> None:
        if self._buffer:
            self.store.add_episodes(self.run_id, self._buffer)
            append_jsonl(self.jsonl, self._buffer)
            self.logger.record("train/success_rate", success_rate(self._buffer))
            self._buffer = []


class StartLevelCurriculum(BaseCallback):
    """학습 에피소드 성공률(최근 window 판)이 기준을 넘으면 모든 학습 환경의 시작 높이 단계를 올린다."""

    def __init__(self, curriculum: Curriculum, last_level: int, start_level: int, folder: Path):
        super().__init__()
        self.curriculum, self.last_level, self.level = curriculum, last_level, start_level
        self.log_path = folder / "curriculum.txt"
        self._results: deque[bool] = deque(maxlen=curriculum.window)

    def _on_training_start(self) -> None:
        self._apply()

    def _on_step(self) -> bool:
        for done, info in zip(self.locals["dones"], self.locals["infos"]):
            if done:
                self._results.append(bool(info.get("is_success", False)))
        if self._ready_to_promote():
            self.level += 1
            self._results.clear()
            self._apply()
        return True

    def _ready_to_promote(self) -> bool:
        full = len(self._results) == self._results.maxlen
        return full and self.level < self.last_level and np.mean(self._results) >= self.curriculum.promote_success

    def _apply(self) -> None:
        self.training_env.env_method("set_level", self.level)
        self.logger.record("train/start_level", self.level)
        line = f"결정 {self.num_timesteps}: 시작 높이 단계 {self.level}"
        with self.log_path.open("a", encoding="utf-8") as log:
            log.write(line + "\n")
        print(f"[커리큘럼] {line}", flush=True)


class PerItemEval(BaseCallback):
    """every 결정마다 같은 seed 로 평가 → 물건 · 자세별 성공률 저장, 최고 성공률 모델 저장."""

    def __init__(self, store: RunStore, run_id: str, folder: Path, every: int, episodes: int,
                 config: ApproachConfig):
        super().__init__()
        self.store, self.run_id, self.folder = store, run_id, folder
        self.every, self.seeds = every, eval_seeds(episodes)
        self.env, self.best = ApproachGraspEnv(config), -1.0

    def _on_training_start(self) -> None:
        self._next = (self.num_timesteps // self.every + 1) * self.every

    def _on_step(self) -> bool:
        if self.num_timesteps >= self._next:
            self._next += self.every
            self.evaluate()
        return True

    def evaluate(self) -> None:
        rows = run_episodes(self.env, self._policy_actor, self.seeds, "eval", self.num_timesteps)
        self.store.add_eval(self.run_id, "eval", self.num_timesteps, rows)
        rate = success_rate(rows)
        self.logger.record("eval/success_rate", rate)
        print(f"[평가] 결정 {self.num_timesteps}: 성공 {rate:.0%} ({len(rows)} 회)", flush=True)
        if rate > self.best:
            self.best = rate
            self.model.save(self.folder / "best" / "best_model")

    def _policy_actor(self, _env: ApproachGraspEnv):
        return lambda obs: self.model.predict(obs, deterministic=True)[0]

    def _on_training_end(self) -> None:
        self.env.close()


def main() -> None:
    args = parse_args()
    config = PRESETS[args.preset]()
    run_id = datetime.now().strftime("%Y-%m-%d_%H%M") + f"_{args.preset}"
    folder = RUNS_DIR / run_id
    folder.mkdir(parents=True, exist_ok=False)
    settings = {"env": asdict(config), "ppo": PPO_SETTINGS, "args": vars(args)}
    (folder / "config.json").write_text(json.dumps(settings, indent=2, default=str), encoding="utf-8")
    store = RunStore()
    store.start_run(run_id, "train", settings, args.seed, str(args.resume) if args.resume else None, args.note)

    train_env = make_vec_env(ApproachGraspGym, n_envs=args.envs, seed=args.seed, vec_env_cls=SubprocVecEnv,
                             env_kwargs={"config": config}, vec_env_kwargs=VEC_ENV_KWARGS)
    model = load_or_make_model(train_env, args, folder)
    per_env = max(1, args.eval_every // args.envs)
    callbacks = [EpisodeRecorder(store, run_id, folder),
                 StartLevelCurriculum(Curriculum(), len(config.start.above_grasp_levels_m) - 1,
                                      args.start_level, folder),
                 PerItemEval(store, run_id, folder, args.eval_every, args.eval_episodes, config),
                 CheckpointCallback(save_freq=per_env, save_path=str(folder), name_prefix="model")]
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
    parser.add_argument("--timesteps", type=int, default=1_000_000, help="학습할 스텝 수 (이어 학습이면 추가분)")
    parser.add_argument("--envs", type=int, default=4)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--eval-every", type=int, default=50_000)
    parser.add_argument("--eval-episodes", type=int, default=70)
    parser.add_argument("--resume", type=Path, default=None, help="이어서 학습할 모델 zip")
    parser.add_argument("--preset", choices=sorted(PRESETS), default="ppo", help="설정 묶음 (approach_config.PRESETS)")
    parser.add_argument("--start-level", type=int, default=0, help="커리큘럼 시작 단계 (이어 학습 때 지난 단계)")
    parser.add_argument("--note", default="", help="runs 표에 남길 메모 (예: 확인용)")
    return parser.parse_args()


if __name__ == "__main__":
    main()
