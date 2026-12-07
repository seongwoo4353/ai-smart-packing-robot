"""기존 ACT 실행 경로로 홈·시연 시작 자세를 평가하고 영상과 명령 로그를 저장한다."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import subprocess

import cv2
import mujoco
import numpy as np

from cobot2_sim.act_oreo import ActOreoPolicy
from cobot2_sim.environment import ACT_HOME, HOME, PackingEnv, REPO

FPS = 15


def sample(env, obs):
    data, model = env.data, env.model
    item = data.body("item_P002")
    finger_contacts = set()
    other_contacts = set()
    geom = model.geom("item_P002_geom").id
    for contact in data.contact:
        if geom not in contact.geom or contact.dist > 0:
            continue
        other = next(g for g in contact.geom if g != geom)
        body = model.body(model.geom_bodyid[other]).name
        other_contacts.add(model.geom(other).name or body)
        if body.startswith("rg2_"):
            finger_contacts.add(body)
    return dict(time_s=obs["time_s"], tcp_mm=(obs["tcp_pos_base_m"] * 1000).tolist(),
                item_mm=(item.xpos * 1000).tolist(), q_rad=obs["joint_pos_rad"].tolist(),
                dq_rad_s=obs["joint_vel_rad_s"].tolist(), rg2_rad=obs["gripper_joint_rad"],
                item_contacts=sorted(other_contacts), item_rg2_contacts=sorted(finger_contacts),
                item_center_in_box_xy=env.metrics()["in_box_center"])


def video_frame(scene, cam, env, obs, label, status):
    scene.update_scene(env.data, camera=cam)
    frame = np.zeros((360, 800, 3), np.uint8)
    frame[:320, :480] = scene.render()
    frame[40:280, 480:] = obs["rgb"]
    for text, origin in [(label + "  |  MuJoCo", (12, 25)), ("ACT wrist RGB", (490, 26)),
                         (f'{obs["time_s"]:.2f} s   {status}', (12, 347))]:
        cv2.putText(frame, text, origin, cv2.FONT_HERSHEY_SIMPLEX, .58,
                    (240, 240, 240), 1, cv2.LINE_AA)
    return frame


def record(label, start, output, policy, limit):
    with ExitStack() as stack:
        env = PackingEnv(home=start, grip_home=-.558505, image_size=(240, 320), control_dt=1/FPS)
        stack.callback(env.close)
        obs = env.reset()
        policy.bind(env)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [.31, .01, .20]
        camera.distance, camera.azimuth, camera.elevation = 1.08, 67, -23
        scene = stack.enter_context(mujoco.Renderer(env.model, height=320, width=480))
        log = stack.enter_context((output / f"{label}.jsonl").open("x", buffering=1))
        encoder = stack.enter_context(subprocess.Popen([
            "ffmpeg", "-nostdin", "-v", "error", "-n", "-f", "rawvideo",
            "-pix_fmt", "rgb24", "-s", "800x360", "-r", str(FPS), "-i", "pipe:0",
            "-c:v", "libx264", "-threads", "2", "-preset", "veryfast", "-crf", "20",
            "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output / f"{label}.mp4")
        ], stdin=subprocess.PIPE))
        for step in range(limit + 1):
            row = dict(step=step, **sample(env, obs))
            action = None
            status = "Step limit"
            if step < limit:
                policy.last_raw_action = None
                try:
                    action = policy.act(obs)
                except ValueError as error:
                    row["rejected"] = str(error)
                    status = "Policy command rejected"
                row["raw_action"] = policy.last_raw_action
                if action is not None:
                    row["q_target_rad"] = action["arm_joint_targets_rad"].tolist()
                    row["rg2_target_rad"] = action["rg2_target_rad"]
                    row["close_cmd"] = bool(policy.grip_command)
                    status = "RG2 close command" if policy.grip_command else "RG2 open command"
            frame = video_frame(scene, camera, env, obs, label, status)
            encoder.stdin.write(frame.tobytes())
            if action is not None:
                obs = env.step(action)
                row["applied_ctrl_rad"] = env.data.ctrl.tolist()
            print(json.dumps(row, allow_nan=False), file=log)
            if action is None:
                print(label, step, status, row.get("rejected", ""), flush=True)
                break
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError(f"{label}: ffmpeg 영상 저장 실패")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="결과를 저장할 새 폴더")
    parser.add_argument("--steps", type=int, default=450)
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    args.output.mkdir(parents=True, exist_ok=False)
    policy = ActOreoPolicy(str(REPO / "모방학습"))
    for label, start in [("home", HOME), ("demo", ACT_HOME)]:
        record(label, start, args.output, policy, args.steps)


if __name__ == "__main__":
    main()
