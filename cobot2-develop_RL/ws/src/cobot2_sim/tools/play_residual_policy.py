"""잔차 RL 정책(또는 규칙)을 평가 seed 로 몇 판 돌려 MP4 로 저장한다 (화면 없음). 판마다 고른 보정값도 출력.

실행 (저장소 최상위):
  export PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=egl
  ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/play_residual_policy.py \
      --model ~/cobot2_rl_runs/<폴더>/model_2000_steps.zip --episodes 5 --video ~/residual_2000.mp4
  ... --rule --video ~/residual_rule.mp4        # 규칙 기준선 (보정 0, 같은 seed)
  ... --preset residual   # 1차 (3종) 모델. 기본은 residual7 (2차, 12-02 23:59)
학습 중에 만들면 메모리(7.8 GB)가 빠듯하니 --episodes 를 작게.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO

from cobot2_sim.approach_config import PRESETS
from cobot2_sim.approach_eval import eval_seeds
from cobot2_sim.approach_rule import RuleOffsets
from cobot2_sim.grasp_video import VideoRecorder
from cobot2_sim.gym_residual import ResidualGraspGym, offsets_from_action, run_rule_episode


def look_at_target(camera, env) -> None:
    """물건과 손끝 가운데를 비스듬히 본다 (reset 중에는 물건 위치가 아직 없어 손끝만)."""
    tcp = env.arm.tcp()
    center = (getattr(env, "start_center", tcp) + tcp) / 2
    camera.lookat[:] = center
    camera.distance, camera.azimuth, camera.elevation = 0.75, 135, -25


def main() -> None:
    args = parse_args()
    model = None if args.rule else PPO.load(args.model, device="cpu")
    gym = ResidualGraspGym(PRESETS[args.preset]())
    env = gym.env
    try:
        with ExitStack() as stack:
            recorder = VideoRecorder(env, args.video, stack, look=look_at_target)
            env.observers = [recorder]
            for seed in eval_seeds(args.episodes):
                obs, _ = env.reset(seed=seed)
                offsets = RuleOffsets() if model is None else offsets_from_action(
                    model.predict(obs, deterministic=True)[0], gym.ranges)
                _, _, info = run_rule_episode(env, offsets)
                print(f"seed {seed}: {info['product_id']} {info['pose']:<9} 깊이 {offsets.depth_m * 1000:+5.1f} mm "
                      f"옆 {offsets.side_m * 1000:+4.1f} mm 기울기 {np.degrees(offsets.tilt_rad):+4.1f}° "
                      f"힘 비율 {offsets.force_shift:+.2f} → {info['reason']}", flush=True)
            recorder.finish()
    finally:
        gym.close()
    print(f"영상: {args.video}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--model", type=Path, help="정책 zip (model_*_steps.zip, best/best_model.zip)")
    choice.add_argument("--rule", action="store_true", help="규칙 기준선 (보정 0)")
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--preset", choices=("residual", "residual7"), default="residual7", help="학습 때와 같은 물건")
    parser.add_argument("--video", type=Path, default=Path.home() / "residual_policy.mp4")
    return parser.parse_args()


if __name__ == "__main__":
    main()
