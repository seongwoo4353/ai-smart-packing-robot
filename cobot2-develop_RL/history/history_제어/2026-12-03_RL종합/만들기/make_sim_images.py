"""시뮬(MuJoCo) 화면 렌더링: 한 판의 동작 순서 프레임 · 손목 카메라 시점 · 물건 7종.

시뮬 코드는 바꾸지 않는다. 모든 물리 스텝이 지나가는 mujoco.mj_step 을 이 스크립트 안에서만 감싸서
일정 시간마다 프레임을 저장한다.

실행 (화면 없이):
  cd ~/ws_cobot2_pjt/cobot2/ws/src/cobot2_sim
  MUJOCO_GL=egl ~/cobot2_sim_venv/bin/python <이 파일> --seed 100103
출력: ../그림/sim_frames/<seed>/frame_*.png, ../그림/sim_wrist_<seed>.png, ../그림/sim_items_7.png
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

SIM_ROOT = Path.home() / "ws_cobot2_pjt/cobot2/ws/src/cobot2_sim"
sys.path[:0] = [str(SIM_ROOT), str(SIM_ROOT.parent / "robot_control")]

from cobot2_sim.approach_config import residual7_config  # noqa: E402
from cobot2_sim.approach_grasp_env import ApproachGraspEnv  # noqa: E402
from cobot2_sim.approach_config import ResidualRanges  # noqa: E402
from cobot2_sim.approach_rule import RuleController, RuleOffsets  # noqa: E402
from cobot2_sim.gym_residual import offsets_from_action  # noqa: E402

FIG_DIR = Path(__file__).resolve().parents[1] / "그림"
FRAME_EVERY_S = 0.1
WIDTH, HEIGHT = 960, 720


class FrameRecorder:
    """mujoco.mj_step 을 감싸 FRAME_EVERY_S 마다 자유 카메라 프레임을 모은다."""

    def __init__(self, model, data, camera: mujoco.MjvCamera):
        self.model, self.data, self.camera = model, data, camera
        self.renderer = mujoco.Renderer(model, HEIGHT, WIDTH)
        self.frames: list[tuple[float, np.ndarray]] = []
        self._next_time = 0.0
        self._original_step = mujoco.mj_step

    def __enter__(self):
        def recording_step(model, data, *args):
            self._original_step(model, data, *args)
            if data is self.data and data.time >= self._next_time:
                self.frames.append((data.time, self.snapshot()))
                self._next_time = data.time + FRAME_EVERY_S
        mujoco.mj_step = recording_step
        return self

    def __exit__(self, *exc):
        mujoco.mj_step = self._original_step

    def snapshot(self) -> np.ndarray:
        self.renderer.update_scene(self.data, self.camera)
        return self.renderer.render().copy()


def free_camera(lookat, distance: float, azimuth: float, elevation: float) -> mujoco.MjvCamera:
    camera = mujoco.MjvCamera()
    camera.lookat[:] = lookat
    camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
    return camera


def render_named_camera(model, data, name: str) -> np.ndarray:
    renderer = mujoco.Renderer(model, 480, 640)
    renderer.update_scene(data, camera=name)
    return renderer.render().copy()


def policy_offsets(model_path: str | None, obs) -> RuleOffsets:
    """모델이 없으면 규칙 그대로 (보정 0). 있으면 잔차 정책이 고른 보정값."""
    if model_path is None:
        return RuleOffsets()
    from stable_baselines3 import PPO
    action = PPO.load(model_path, device="cpu").predict(obs, deterministic=True)[0]
    return offsets_from_action(action, ResidualRanges())


def record_episode(seed: int, camera_args: tuple[float, float, float], model_path: str | None) -> None:
    azimuth, elevation, distance = camera_args
    env = ApproachGraspEnv(residual7_config())
    obs, _ = env.reset(seed=seed)
    offsets = policy_offsets(model_path, obs)
    item = active_item_position(env)
    Image.fromarray(render_named_camera(env.model, env.data, "wrist_rgbd")).save(FIG_DIR / f"sim_wrist_{seed}.png")
    camera = free_camera(item + [0, 0, 0.12], distance=distance, azimuth=azimuth, elevation=elevation)
    out_dir = FIG_DIR / "sim_frames" / f"{seed}_{'policy' if model_path else 'rule'}"
    out_dir.mkdir(parents=True, exist_ok=True)
    rule = RuleController(env, offsets)
    with FrameRecorder(env.model, env.data, camera) as recorder:
        while True:
            *_, terminated, truncated, info = env.step(rule.action())
            if terminated or truncated:
                break
    for i, (time_s, frame) in enumerate(recorder.frames):
        Image.fromarray(frame).save(out_dir / f"frame_{i:03d}_{time_s:05.2f}s.png")
    print(f"seed {seed} {offsets}: {info['product_id']} {info['pose']} → {info['reason']}, 프레임 {len(recorder.frames)}장")


def active_item_position(env) -> np.ndarray:
    """작업대 위(y > −1)에 있는 물건 = 이번 판 물건. 나머지는 y = −2 줄에 세워 둔다."""
    for i in range(1, 8):
        position = env.data.body(f"item_P00{i}").xpos
        if position[1] > -1:
            return position.copy()
    raise RuntimeError("작업대 위 물건을 못 찾음")


def render_item_gallery(seed: int) -> None:
    """물건 7종을 하나씩 가까이서 찍어 한 줄로 붙인다 (이번 판 물건은 작업대 위, 나머지는 y = −2 줄)."""
    env = ApproachGraspEnv(residual7_config())
    env.reset(seed=seed)
    env.model.vis.headlight.ambient[:] = 0.5   # 렌더링용 조명만 (메모리 안 모델, 파일은 그대로)
    env.model.vis.headlight.diffuse[:] = 0.6
    renderer = mujoco.Renderer(env.model, 360, 300)
    tiles = []
    for i in range(1, 8):
        position = env.data.body(f"item_P00{i}").xpos
        renderer.update_scene(env.data, free_camera(position + [0, 0, 0.03], distance=0.30, azimuth=150, elevation=-30))
        tiles.append(renderer.render().copy())
    Image.fromarray(np.hstack(tiles)).save(FIG_DIR / "sim_items_7.png")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=100103)
    parser.add_argument("--lineup", action="store_true", help="물건 7종 사진만")
    parser.add_argument("--azimuth", type=float, default=200)
    parser.add_argument("--elevation", type=float, default=-22)
    parser.add_argument("--distance", type=float, default=0.85)
    parser.add_argument("--model", help="잔차 정책 zip (없으면 규칙만)")
    args = parser.parse_args()
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    if args.lineup:
        render_item_gallery(args.seed)
    else:
        record_episode(args.seed, (args.azimuth, args.elevation, args.distance), args.model)


if __name__ == "__main__":
    main()
