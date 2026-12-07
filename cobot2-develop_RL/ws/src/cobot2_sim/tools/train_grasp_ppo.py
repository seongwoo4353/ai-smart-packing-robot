"""다이제 파지 PPO 학습. 환경 4개 병렬, 중간 저장 · 최고 모델 저장 · CSV 기록.

실행 (저장소 최상위):
  PYTHONPATH=ws/src/cobot2_sim ~/cobot2_sim_venv/bin/python \
    ws/src/cobot2_sim/tools/train_grasp_ppo.py --decisions 10000
이어서 학습 (같은 환경일 때만. 관측 · 행동 모양이 바뀌면 불러오기 실패):
  ... train_grasp_ppo.py --resume ~/cobot2_rl_runs/<폴더>/model_6000_steps.zip --decisions 4000
  → 새 폴더에 저장, 결정 수는 6000 부터 이어서 셈 (model_7000_steps.zip ...), resumed_from.txt 에 출처 기록
결과: ~/cobot2_rl_runs/<날짜_시각>/  (model_*.zip, best/best_model.zip, video_*.mp4, monitor CSV, evaluations.npz)
영상은 MUJOCO_GL=egl 로 화면 없이 찍는다.
"""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path

from contextlib import ExitStack

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback, EvalCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from cobot2_sim.digestive_grasp_env import DigestiveGraspEnv
from cobot2_sim.grasp_video import VideoRecorder
from cobot2_sim.gym_grasp import DigestiveGraspGym

RUNS = Path.home() / "cobot2_rl_runs"
VIDEO_SEEDS = (10_001, 10_002)   # 매번 같은 다이제 조건으로 찍어 비교


class PolicyVideoCallback(BaseCallback):
    """결정 every 개마다 지금 정책(결정적)으로 에피소드를 찍어 video_<결정수>.mp4 로 저장."""

    def __init__(self, every: int, folder: Path):
        super().__init__()
        self.every, self.folder, self._next = every, folder, every
        self.env = DigestiveGraspEnv()

    def _on_training_start(self) -> None:
        """이어서 학습하면 결정 수가 0 이 아닌 곳에서 시작하므로 다음 촬영 시점을 거기에 맞춘다."""
        self._next = (self.num_timesteps // self.every + 1) * self.every

    def _on_step(self) -> bool:
        if self.num_timesteps >= self._next:
            self._next += self.every
            self.record(self.num_timesteps)
        return True

    def record(self, label: int) -> None:
        path = self.folder / f"video_{label:06d}.mp4"
        reasons = []
        with ExitStack() as stack:
            recorder = VideoRecorder(self.env, path, stack)
            self.env.observers = [recorder]
            for seed in VIDEO_SEEDS:
                reasons.append(self._play(seed))
            recorder.finish()
        self.env.observers = []
        print(f"[영상] 결정 {label}: {path.name}  결과 {reasons}", flush=True)

    def _play(self, seed: int) -> str:
        obs, _ = self.env.reset(seed=seed)
        while True:
            action, _ = self.model.predict(obs, deterministic=True)
            obs, _, terminated, truncated, info = self.env.step(action)
            if terminated or truncated:
                return info["reason"]


def make_model(env, seed: int) -> PPO:
    """결정이 에피소드당 2 ~ 6 번뿐이라 할인율을 높게 두고, 한 번에 모으는 양은 작게."""
    return PPO("MlpPolicy", env, n_steps=128, batch_size=128, n_epochs=10, learning_rate=3e-4,
               gamma=0.99, gae_lambda=0.95, ent_coef=0.0, seed=seed, verbose=1)


def load_or_make_model(env, seed: int, resume: Path | None) -> PPO:
    if resume is None:
        return make_model(env, seed)
    return PPO.load(resume, env=env, seed=seed)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--decisions", type=int, default=10000, help="학습할 결정(step) 수")
    parser.add_argument("--envs", type=int, default=4)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--eval-every", type=int, default=1000, help="결정 수 기준 평가 · 저장 간격")
    parser.add_argument("--video-every", type=int, default=1000, help="결정 수 기준 영상 간격 (0 이면 안 찍음)")
    parser.add_argument("--eval-episodes", type=int, default=20)
    parser.add_argument("--resume", type=Path, default=None,
                        help="이어서 학습할 모델 zip (예: model_6000_steps.zip, model_last.zip)")
    args = parser.parse_args()

    run = RUNS / datetime.now().strftime("%Y-%m-%d_%H%M")
    run.mkdir(parents=True, exist_ok=False)
    train_env = make_vec_env(DigestiveGraspGym, n_envs=args.envs, seed=args.seed,
                             vec_env_cls=SubprocVecEnv, monitor_dir=str(run / "monitor"))
    eval_env = make_vec_env(DigestiveGraspGym, n_envs=1, seed=args.seed + 10_000)
    every = max(1, args.eval_every // args.envs)
    callbacks = [
        CheckpointCallback(save_freq=every, save_path=str(run), name_prefix="model"),
        EvalCallback(eval_env, n_eval_episodes=args.eval_episodes, eval_freq=every,
                     best_model_save_path=str(run / "best"), log_path=str(run), deterministic=True),
    ]
    if args.video_every:
        callbacks.append(PolicyVideoCallback(args.video_every, run))
    model = load_or_make_model(train_env, args.seed, args.resume)
    if args.resume is not None:
        (run / "resumed_from.txt").write_text(f"{args.resume.resolve()}\n결정 {model.num_timesteps} 부터\n")
        print(f"[이어서] {args.resume} (결정 {model.num_timesteps} 부터)", flush=True)
    try:
        model.learn(total_timesteps=args.decisions, callback=callbacks, progress_bar=False,
                    reset_num_timesteps=args.resume is None)
    finally:
        model.save(run / "model_last")
        train_env.close()
        eval_env.close()
    print(f"저장 위치: {run}")


if __name__ == "__main__":
    main()
