"""Interactive MuJoCo viewer for the packing scene.

The window remains open until closed by the user. This viewer is independent
of the RGB-D policy runner so it does not create a second OpenGL context.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import math
import threading
import time

import mujoco
import mujoco.viewer
from .environment import DEFAULT_PRODUCTS, HOME, scene_xml, restore_home_after_viewer_reset, step_arm_servo


def main() -> None:
    parser = argparse.ArgumentParser(description="View the M0609/RG2 packing scene")
    parser.add_argument("--box", metavar="BOX_ID", help="작업대에 놓을 상자 ID (기본 B002)")
    scene = parser.add_mutually_exclusive_group()
    scene.add_argument("--plan", type=Path, help="PackingPlan JSON (box_id selects the box)")
    scene.add_argument("--products", default=",".join(DEFAULT_PRODUCTS),
                        help="Comma-separated product IDs")
    parser.add_argument("--probe", action="store_true",
                        help="Move joint 6 and RG2 slightly to show the scene is live")
    parser.add_argument("--seconds", type=float, default=0,
                        help="Close automatically after N seconds (0: wait for window close)")
    args = parser.parse_args()
    if args.seconds < 0:
        parser.error("--seconds must be >= 0")

    product_ids = tuple(s.strip() for s in args.products.split(",") if s.strip())
    plan = json.loads(args.plan.read_text()) if args.plan else None
    xml, _, _ = scene_xml(product_ids, plan=plan, box_id=args.box)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    joint_addrs = [model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
    arm_dofs = [model.joint(f"joint_{i}").dofadr[0] for i in range(1, 7)]
    data.qpos[joint_addrs] = HOME
    data.ctrl[:6] = HOME
    data.ctrl[model.actuator("rg2").id] = 0.0
    mujoco.mj_forward(model, data)

    paused = False

    def on_key(keycode: int) -> None:
        nonlocal paused
        if keycode == 32:  # Space
            paused = not paused

    print("3D viewer: drag to rotate, scroll to zoom, Space to pause, close window to exit.", flush=True)
    start = time.monotonic()
    existing_threads = set(threading.enumerate())
    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        # launch_passive returns before its render thread tears down GLFW.
        viewer_threads = set(threading.enumerate()) - existing_threads
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.lookat[:] = [.40, -.02, .16]
            viewer.cam.distance = 1.15
            viewer.cam.azimuth = 115
            viewer.cam.elevation = -42
        viewer.sync()
        while viewer.is_running():
            if args.seconds and time.monotonic() - start >= args.seconds:
                break
            tick = time.monotonic()
            with viewer.lock():
                restore_home_after_viewer_reset(model, data)
            if not paused:
                if args.probe:
                    data.ctrl[5] = .12 * math.sin(2 * data.time)
                    data.ctrl[model.actuator("rg2").id] = .2 if data.time < 1.0 else 0.0
                step_arm_servo(model, data, arm_dofs, 50)
                viewer.sync()
            time.sleep(max(0.0, .05 - (time.monotonic() - tick)))
    for thread in viewer_threads:
        thread.join()
    print("Viewer closed.")


if __name__ == "__main__":
    main()
