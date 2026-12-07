"""다이제 파지 환경에서 규칙 기본값(깊이 0.5 H · 폭 D − 2 · 힘 10 N · 유지)을 여러 번 돌린다.

RL 학습 전에 환경이 제대로 동작하는지, 규칙만으로 성공률이 얼마인지(비교 기준) 본다.

실행 (저장소 최상위):
  PYTHONPATH=ws/src/cobot2_sim ~/cobot2_sim_venv/bin/python \
    ws/src/cobot2_sim/tools/run_grasp_baseline.py --episodes 20
  # 랜덤화 끄기: --no-random,  고정 행동 시험: --action 0 0.33 -0.62
  # 영상 저장 (화면 없이): MUJOCO_GL=egl ... --episodes 2 --video ~/grasp_baseline.mp4
  # 3D 창 실시간 (데스크톱 터미널): MUJOCO_GL=glfw ... --episodes 3 --viewer
"""

from __future__ import annotations

import argparse
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
import time

import numpy as np

from cobot2_sim.digestive_grasp_env import DigestiveGraspEnv, GraspConfig
from cobot2_sim.grasp_video import VideoRecorder, look_at_item


def run_episode(env: DigestiveGraspEnv, seed: int, fixed_action=None) -> dict:
    env.reset(seed=seed)
    total, info, done = 0.0, {}, False
    while not done:
        action = fixed_action if fixed_action is not None and env.phase == 0 else env.baseline_action()
        _, reward, terminated, truncated, info = env.step(action)
        total += reward
        done = terminated or truncated
    actual = info["actual"]
    return {"seed": seed, "reward": total, "reason": info["reason"],
            "friction": actual.friction, "mass_g": actual.mass_kg * 1000,
            "diameter_mm": actual.radius_m * 2000}


class LiveViewer:
    """3D 창에 실제 시간 속도로 보여 준다. 창을 닫으면 멈춘다."""

    def __init__(self, env: DigestiveGraspEnv, stack: ExitStack):
        import mujoco.viewer
        self.env = env
        self.viewer = stack.enter_context(mujoco.viewer.launch_passive(env.model, env.data))
        with self.viewer.lock():
            look_at_item(self.viewer.cam, env)

    def __call__(self, dt: float) -> None:
        if not self.viewer.is_running():
            raise KeyboardInterrupt("뷰어 창이 닫힘")
        start = time.monotonic()
        self.viewer.sync()
        time.sleep(max(0.0, dt - (time.monotonic() - start)))


def print_summary(rows: list[dict], seconds: float) -> None:
    for row in rows:
        print(f"seed {row['seed']:3d}  보상 {row['reward']:6.2f}  {row['reason']:12s}  "
              f"지름 {row['diameter_mm']:5.1f} mm  마찰 {row['friction']:.2f}  질량 {row['mass_g']:5.1f} g")
    reasons = Counter(r["reason"] for r in rows)
    success = reasons.get("success", 0)
    print(f"성공 {success}/{len(rows)} ({100 * success / len(rows):.0f} %)  결과 {dict(reasons)}  "
          f"평균 보상 {np.mean([r['reward'] for r in rows]):.2f}  에피소드당 {seconds / len(rows):.2f} 초")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--no-random", action="store_true")
    parser.add_argument("--action", type=float, nargs=3, help="결정 1 행동을 고정 (각 -1 ~ 1)")
    parser.add_argument("--video", type=Path, help="MP4 로 저장 (MUJOCO_GL=egl)")
    parser.add_argument("--viewer", action="store_true", help="3D 창으로 보기 (MUJOCO_GL=glfw, 데스크톱)")
    args = parser.parse_args()
    env = DigestiveGraspEnv(GraspConfig(randomization=None) if args.no_random else GraspConfig())
    fixed = None if args.action is None else np.asarray(args.action)
    start, rows = time.time(), []
    with ExitStack() as stack:
        recorder = VideoRecorder(env, args.video.expanduser(), stack) if args.video else None
        observers = [o for o in (recorder, LiveViewer(env, stack) if args.viewer else None) if o]
        env.observers = observers
        try:
            for k in range(args.episodes):
                rows.append(run_episode(env, args.seed + k, fixed))
                print(f"에피소드 {k + 1}/{args.episodes}: {rows[-1]['reason']}", flush=True)
        except KeyboardInterrupt:
            print("중단됨")
        if recorder:
            recorder.finish()
            print(f"영상 저장: {args.video.expanduser()}")
    if rows:
        print_summary(rows, time.time() - start)


if __name__ == "__main__":
    main()
