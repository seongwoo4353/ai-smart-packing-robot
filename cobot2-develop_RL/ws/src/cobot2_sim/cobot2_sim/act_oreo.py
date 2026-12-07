"""Run the local LeRobot ACT Oreo checkpoint in the MuJoCo scene."""

from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np


def _angle_error(target: float, current: float) -> float:
    return math.atan2(math.sin(target - current), math.cos(target - current))


class ActOreoPolicy:
    """ACT image/state inference followed by bounded TCP-to-joint conversion."""

    def __init__(self, checkpoint_path: str | None):
        if not checkpoint_path:
            raise ValueError("ACT requires --checkpoint pointing to the pretrained_model directory")
        path = Path(checkpoint_path).expanduser().resolve()
        required = ("config.json", "model.safetensors", "policy_preprocessor.json",
                    "policy_postprocessor.json")
        missing = [name for name in required if not (path / name).is_file()]
        if missing:
            raise FileNotFoundError(f"ACT checkpoint is missing: {', '.join(missing)}")
        config_json = json.loads((path / "config.json").read_text(encoding="utf-8"))
        if (config_json.get("type") != "act" or
                config_json.get("input_features", {}).get("observation.images.wrist", {}).get("shape") != [3, 240, 320] or
                config_json.get("input_features", {}).get("observation.state", {}).get("shape") != [7] or
                config_json.get("output_features", {}).get("action", {}).get("shape") != [6]):
            raise ValueError("Checkpoint does not match the Oreo ACT image/state/action contract")

        try:
            import cv2
            import torch
            from lerobot.configs.policies import PreTrainedConfig
            from lerobot.policies import make_pre_post_processors
            from lerobot.policies.act.modeling_act import ACTPolicy
        except ImportError as exc:
            raise RuntimeError("ACT needs torch, lerobot==0.7.0 and opencv-python in this Python environment") from exc

        self.cv2 = cv2
        self.torch = torch
        device = "cuda" if torch.cuda.is_available() else "cpu"
        cfg = PreTrainedConfig.from_pretrained(path, local_files_only=True)
        cfg.device = device
        cfg.n_action_steps = 10
        self.model = ACTPolicy.from_pretrained(path, config=cfg, local_files_only=True,
                                               strict=True)
        self.preprocessor, self.postprocessor = make_pre_post_processors(
            policy_cfg=cfg, pretrained_path=path,
            preprocessor_overrides={"device_processor": {"device": device}})
        self.model.reset()
        self.env = None
        self.grip_command = 0.0

    def bind(self, env) -> None:
        self.env = env
        self.model.reset()
        self.grip_command = 0.0
        self._calibrate_gripper()

    def _calibrate_gripper(self) -> None:
        """Estimate the jaw opening from the inner-finger center separation."""
        env = self.env
        model = env.model
        data = mujoco.MjData(model)
        names = ("rg2_finger_joint", "rg2_left_inner_knuckle_joint",
                 "rg2_left_inner_finger_joint", "rg2_right_outer_knuckle_joint",
                 "rg2_right_inner_knuckle_joint", "rg2_right_inner_finger_joint")
        addresses = [model.joint(name).qposadr[0] for name in names]
        left = model.body("rg2_left_inner_finger").id
        right = model.body("rg2_right_inner_finger").id
        lo, hi = model.jnt_range[model.joint(names[0]).id]
        self.grip_angles = np.linspace(lo, hi, 101)
        widths = []
        for q in self.grip_angles:
            data.qpos[:] = env.data.qpos
            data.qpos[addresses] = [q, -q, q, -q, -q, q]
            mujoco.mj_forward(model, data)
            # Approximate pad thickness: 32 mm total, from the RG2 mesh geometry.
            widths.append(1000.0 * np.linalg.norm(data.xpos[left] - data.xpos[right]) - 32.0)
        self.grip_widths_mm = np.asarray(widths)

    def _grip_width_mm(self, q: float) -> float:
        return float(np.interp(q, self.grip_angles, self.grip_widths_mm))

    def _grip_angle(self, width_mm: float) -> float:
        return float(np.interp(width_mm, self.grip_widths_mm[::-1], self.grip_angles[::-1]))

    def _joint_target(self, xyz: np.ndarray, yaw: float) -> np.ndarray:
        env = self.env
        model = env.model
        trial = mujoco.MjData(model)
        trial.qpos[:] = env.data.qpos
        body = model.body("link_6").id
        dofs = [model.jnt_dofadr[j] for j in env.joint_ids]
        q = trial.qpos[env.qpos_addr].copy()
        lower, upper = model.jnt_range[env.joint_ids].T
        for _ in range(5):
            trial.qpos[env.qpos_addr] = q
            mujoco.mj_forward(model, trial)
            rotation = trial.xmat[body].reshape(3, 3)
            tcp = trial.xpos[body] + rotation @ np.array([0.0, 0.0, .206])
            current_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            error = np.r_[xyz - tcp, _angle_error(yaw, current_yaw)]
            jacp = np.zeros((3, model.nv))
            jacr = np.zeros((3, model.nv))
            mujoco.mj_jac(model, trial, jacp, jacr, tcp, body)
            jac = np.vstack((jacp[:, dofs], jacr[2, dofs]))
            delta = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(4), error)
            q = np.clip(q + np.clip(delta, -.05, .05), lower, upper)
        return q

    def act(self, observation: dict) -> dict:
        if self.env is None:
            raise RuntimeError("Call policy.bind(env) before act()")
        rgb = observation["rgb"]
        if rgb.shape != (240, 320, 3):
            rgb = self.cv2.resize(rgb, (320, 240), interpolation=self.cv2.INTER_AREA)
        image = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32) / 255.0
        tcp = np.asarray(observation["tcp_pos_base_m"], dtype=np.float32) * 1000.0
        yaw = float(observation["tcp_yaw_base_rad"])
        state = np.array([*tcp, math.sin(yaw), math.cos(yaw),
                          self._grip_width_mm(observation["gripper_joint_rad"]),
                          self.grip_command], dtype=np.float32)
        inputs = {"observation.images.wrist": self.torch.from_numpy(image),
                  "observation.state": self.torch.from_numpy(state)}
        with self.torch.inference_mode():
            processed = self.preprocessor(inputs)
            raw_action = self.model.select_action(processed)
            output = self.postprocessor(raw_action)
        action = np.asarray(output.detach().cpu().numpy(), dtype=float).reshape(-1)
        if action.shape != (6,) or not np.all(np.isfinite(action)):
            raise ValueError("ACT returned a non-finite or incorrectly shaped action")
        self.last_raw_action = action.tolist()
        if np.linalg.norm(action[3:5]) < .1:
            raise ValueError("ACT yaw vector is too small")
        target_xyz = action[:3] / 1000.0
        if not (.15 <= target_xyz[0] <= .75 and -.4 <= target_xyz[1] <= .4 and
                .04 <= target_xyz[2] <= .55):
            raise ValueError(f"ACT target outside the simulated work area: {target_xyz}")
        current_xyz = np.asarray(observation["tcp_pos_base_m"], dtype=float)
        displacement = target_xyz - current_xyz
        distance = np.linalg.norm(displacement)
        if distance > .004:
            target_xyz = current_xyz + displacement * (.004 / distance)
        target_yaw = math.atan2(action[3], action[4])
        target_yaw = yaw + np.clip(_angle_error(target_yaw, yaw),
                                   -math.radians(2), math.radians(2))
        if action[5] > .6:
            self.grip_command = 1.0
        elif action[5] < .3:
            self.grip_command = 0.0
        grip = self._grip_angle(42.0 if self.grip_command else 110.0)
        return {"arm_joint_targets_rad": self._joint_target(target_xyz, target_yaw),
                "rg2_target_rad": grip}
