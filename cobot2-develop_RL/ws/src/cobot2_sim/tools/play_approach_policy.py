"""접근 · 파지 정책(또는 규칙)을 평가 seed 로 몇 판 돌려 MP4 로 저장한다 (화면 없음, 학습 중에도 가능).

실행 (저장소 최상위):
  export PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=egl
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/play_approach_policy.py \
      --model ~/cobot2_rl_runs/<폴더>/model_99996_steps.zip --episodes 5 --video ~/approach_100k.mp4
  ... --rule --video ~/approach_rule.mp4        # 규칙 기준선 (같은 seed 라 비교 가능)
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO

from cobot2_sim.approach_config import PRESETS
from cobot2_sim.approach_eval import eval_seeds
from cobot2_sim.approach_grasp_env import ApproachGraspEnv
from cobot2_sim.grasp_video import VideoRecorder

from cobot2_sim.approach_rule import RuleController


def look_at_target(camera, env: ApproachGraspEnv) -> None:
    """물건과 손끝 가운데를 비스듬히 본다 (reset 중 물건 안정 단계엔 물건 위치가 아직 없어 손끝만)."""
    tcp = env.arm.tcp()
    center = (getattr(env, "start_center", tcp) + tcp) / 2
    camera.lookat[:] = center
    camera.distance, camera.azimuth, camera.elevation = 0.75, 135, -25


def main() -> None:
    args = parse_args()
    model = None if args.rule else PPO.load(args.model, device="cpu")
    env = ApproachGraspEnv(PRESETS[args.preset]())
    try:
        with ExitStack() as stack:
            recorder = VideoRecorder(env, args.video, stack, look=look_at_target)
            env.observers = [recorder]
            for seed in eval_seeds(args.episodes):
                obs, info = env.reset(seed=seed)
                act = _actor(env, model)
                while True:
                    obs, _, terminated, truncated, info = env.step(act(obs))
                    if terminated or truncated:
                        break
                print(f"seed {seed}: {info['product_id']} {info['pose']:<9} → {info['reason']}", flush=True)
            recorder.finish()
    finally:
        env.close()
    print(f"영상: {args.video}")


def _actor(env: ApproachGraspEnv, model):
    if model is None:
        rule = RuleController(env)
        return lambda _obs: rule.action()
    return lambda obs: model.predict(obs, deterministic=True)[0]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--model", type=Path, help="정책 zip (model_*_steps.zip, best/best_model.zip)")
    choice.add_argument("--rule", action="store_true", help="규칙 기준선")
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--preset", choices=sorted(PRESETS), default="ppo", help="학습 때와 같은 설정")
    parser.add_argument("--video", type=Path, default=Path.home() / "approach_policy.mp4")
    return parser.parse_args()


if __name__ == "__main__":
    np.set_printoptions(precision=3)
    main()
