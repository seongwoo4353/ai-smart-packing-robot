"""Run a checkpoint adapter against the packing MuJoCo scene.

Example: PYTHONPATH=ws/src/cobot2_sim MUJOCO_GL=egl \\
  ~/cobot2_sim_venv/bin/python -m cobot2_sim.run --policy probe --steps 20
"""

from __future__ import annotations

import argparse
from contextlib import nullcontext
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from .environment import ACT_HOME, DEFAULT_PRODUCTS, HOME, PackingEnv, REPO, viewer_reset_to_zero
from .policy import load_policy


def sync_viewer(viewer, wrist_rgb=None):
    if wrist_rgb is not None:
        viewport = viewer.viewport
        if viewport is not None and viewport.width >= 12 and viewport.height >= 12:
            h, w = wrist_rgb.shape[:2]
            scale = min(1.0, viewport.width / (3 * w), viewport.height / (2 * h))
            width, height = max(1, int(w * scale)), max(1, int(h * scale))
            preview = wrist_rgb
            if (width, height) != (w, h):
                import cv2
                preview = cv2.resize(wrist_rgb, (width, height), interpolation=cv2.INTER_AREA)
            margin = min(8, viewport.width - width, viewport.height - height)
            rect = mujoco.MjrRect(viewport.left + viewport.width - width - margin,
                                  viewport.bottom + viewport.height - height - margin,
                                  width, height)
            viewer.set_images((rect, preview))
        else:
            viewer.clear_images()
    viewer.sync()


def main() -> None:
    p = argparse.ArgumentParser(description="M0609/RG2 MuJoCo policy adapter")
    p.add_argument("--policy", default="hold", help="hold, probe, act, or module:factory")
    p.add_argument("--checkpoint", help="Passed unchanged to the model adapter factory")
    p.add_argument("--box", metavar="BOX_ID", help="작업대에 놓을 상자 ID (기본 B002)")
    scene = p.add_mutually_exclusive_group()
    scene.add_argument("--plan", type=Path, help="PackingPlan JSON (box_id selects the box)")
    scene.add_argument("--products", default=",".join(DEFAULT_PRODUCTS), help="Comma-separated product IDs")
    p.add_argument("--target", help="Instance ID for the placement goal (default: first instance)")
    p.add_argument("--steps", type=int, help="Control steps (ACT default: 450; other policies: 20)")
    p.add_argument("--image-size", type=int, default=128)
    p.add_argument("--viewer", action="store_true", help="Show and update a native 3D MuJoCo window")
    p.add_argument("--start", choices=("home", "demo"), default="home",
                   help="Initialize at robot home or the Oreo demonstration start pose")
    p.add_argument("--output", type=Path, help="Optional compressed RGB-D/robot rollout .npz")
    a = p.parse_args()
    steps = a.steps if a.steps is not None else (450 if a.policy == "act" else 20)
    if steps < 0:
        p.error("--steps must be >= 0")
    ids = tuple(s.strip() for s in a.products.split(",") if s.strip())
    if not ids:
        p.error("--products must contain at least one product ID")
    plan = json.loads(a.plan.read_text()) if a.plan else None
    checkpoint = a.checkpoint or (str(REPO / "모방학습") if a.policy == "act" else None)
    policy = load_policy(a.policy, checkpoint)
    env = PackingEnv(ids, a.target, (240, 320) if a.policy == "act" else
                     (a.image_size, a.image_size),
                     control_dt=1 / 15 if a.policy == "act" else .05,
                     home=ACT_HOME if a.start == "demo" else HOME,
                     grip_home=-.558505 if a.policy == "act" else 0.0, plan=plan, box_id=a.box)
    if callable(getattr(policy, "bind", None)):
        policy.bind(env)
    frames = []
    try:
        obs = env.reset()
        if a.viewer:
            import mujoco.viewer
            show_panels = a.policy != "act"
            viewer_context = mujoco.viewer.launch_passive(
                env.model, env.data, show_left_ui=show_panels, show_right_ui=show_panels)
        else:
            viewer_context = nullcontext(None)
        with viewer_context as viewer:
            if viewer is not None:
                with viewer.lock():
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                    if a.policy == "act":
                        viewer.cam.lookat[:] = [.25, 0, .30]
                        viewer.cam.distance = 1.5
                        viewer.cam.azimuth = 65
                        viewer.cam.elevation = -22
                    else:
                        viewer.cam.lookat[:] = [.43, .02, .16]
                        viewer.cam.distance = 1.15
                        viewer.cam.azimuth = 115
                        viewer.cam.elevation = -42
                if a.policy == "act":
                    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL,
                                      mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      f"ACT | {a.start} start", ""))
                sync_viewer(viewer, obs["rgb"] if a.policy == "act" else None)
            for step in range(steps):
                if viewer is not None and not viewer.is_running():
                    break
                if viewer is not None and viewer_reset_to_zero(env.model, env.data):
                    obs = env.reset()
                    if callable(getattr(policy, "bind", None)):
                        policy.bind(env)
                    sync_viewer(viewer, obs["rgb"] if a.policy == "act" else None)
                tick = time.monotonic()
                action = policy.act(obs)
                if a.output:
                    frames.append((obs["rgb"], obs["depth_m"], obs["joint_pos_rad"],
                                   np.asarray(action["arm_joint_targets_rad"]),
                                   float(action["rg2_target_rad"]), obs["time_s"]))
                obs = env.step(action)
                if viewer is not None:
                    sync_viewer(viewer, obs["rgb"] if a.policy == "act" else None)
                if a.policy == "act" and (step + 1) % 15 == 0:
                    print(f"ACT {step + 1}/{steps}: TCP={np.round(obs['tcp_pos_base_m'] * 1000).astype(int).tolist()} mm", flush=True)
                if viewer is not None:
                    time.sleep(max(0.0, env.control_dt - (time.monotonic() - tick)))
            result = {"time_s": obs["time_s"], "box_id": env.box_id,
                      "box_inner_mm": (env.box_inner_m * 1000).tolist(), "box_pose_base_m_rad": env.box_pose,
                      "target_product_id": obs["target_product_id"],
                      "target_instance_id": obs["target_instance_id"], "metrics": env.metrics(),
                      "rgb_shape": obs["rgb"].shape, "depth_shape": obs["depth_m"].shape}
            print(json.dumps(result, ensure_ascii=False, indent=2))
            if a.output:
                a.output.parent.mkdir(parents=True, exist_ok=True)
                np.savez_compressed(a.output,
                                    rgb=np.stack([f[0] for f in frames]) if frames else obs["rgb"][None],
                                    depth_m=np.stack([f[1] for f in frames]) if frames else obs["depth_m"][None],
                                    joint_pos_rad=np.stack([f[2] for f in frames]) if frames else obs["joint_pos_rad"][None],
                                    arm_joint_targets_rad=np.stack([f[3] for f in frames]) if frames else np.empty((0, 6)),
                                    rg2_target_rad=np.array([f[4] for f in frames]),
                                    time_s=np.array([f[5] for f in frames]),
                                    final_rgb=obs["rgb"], final_depth_m=obs["depth_m"],
                                    info_json=json.dumps(result, ensure_ascii=False))
                print(f"Saved {a.output}")
            if viewer is not None and viewer.is_running():
                print("Simulation complete. Close the 3D window to exit.", flush=True)
                while viewer.is_running():
                    if viewer_reset_to_zero(env.model, env.data):
                        obs = env.reset()
                    sync_viewer(viewer, obs["rgb"] if a.policy == "act" else None)
                    time.sleep(.05)
    finally:
        env.close()


if __name__ == "__main__":
    main()
