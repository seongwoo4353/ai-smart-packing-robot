"""시뮬 M0609 TCP 직선 이동 (두산 movel 과 비슷한 역할).

IK 는 act_oreo.ActOreoPolicy._joint_target 의 감쇠 최소제곱 방식을 복사해 고쳤다.
실물 movel 처럼 TCP 위치 3개 + 자세 3개를 모두 맞춘다: 공구 축은 정확히 아래, yaw 는 시작 값.
(위치 + yaw 만 맞추면 깊이 내려갈수록 그리퍼가 최대 7.7° 기울어 한쪽 손끝만 닿았다, 12-01 측정)
"""

from __future__ import annotations

import math
from typing import Callable

import mujoco
import numpy as np

from .environment import step_arm_servo

TCP_OFFSET_M = 0.206
ARM_JOINTS = tuple(f"joint_{i}" for i in range(1, 7))


def tool_down_rotation(yaw: float) -> np.ndarray:
    """공구 z 축이 정확히 아래(-Z)를 보고, x 축이 수평으로 yaw 방향인 회전 행렬."""
    x_axis = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    z_axis = np.array([0.0, 0.0, -1.0])
    return np.column_stack((x_axis, np.cross(z_axis, x_axis), z_axis))


def _rotation_error(target: np.ndarray, current: np.ndarray) -> np.ndarray:
    """current 를 target 으로 돌리는 회전 벡터 (world 기준, rad)."""
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, (target @ current.T).flatten())
    error = np.zeros(3)
    mujoco.mju_quat2Vel(error, quat, 1.0)
    return error


def _rotate(rotation: np.ndarray, rotvec: np.ndarray) -> np.ndarray:
    """world 기준 회전 벡터만큼 rotation 을 돌린다."""
    angle = float(np.linalg.norm(rotvec))
    if angle < 1e-12:
        return rotation.copy()
    quat, delta = np.zeros(4), np.zeros(9)
    mujoco.mju_axisAngle2Quat(quat, rotvec / angle, angle)
    mujoco.mju_quat2Mat(delta, quat)
    return delta.reshape(3, 3) @ rotation


class ArmMover:
    """TCP 목표로 팔을 움직인다. 매 제어 주기마다 tick_hooks 를 부른다 (그리퍼 · 감시)."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, control_dt: float,
                 settle_s: float = 0.2):
        self.model, self.data, self.control_dt = model, data, control_dt
        self.settle_s = settle_s
        joints = [model.joint(name) for name in ARM_JOINTS]
        self._qpos = np.array([j.qposadr[0] for j in joints])
        self._dofs = np.array([j.dofadr[0] for j in joints])
        self._lower, self._upper = model.jnt_range[[j.id for j in joints]].T
        self._link = model.body("link_6").id
        self._steps = max(1, round(control_dt / model.opt.timestep))
        self._scratch = mujoco.MjData(model)
        self.tick_hooks: list[Callable[[float], None]] = []
        self.target_rotation = tool_down_rotation(self.tcp_yaw())

    def tcp(self) -> np.ndarray:
        rotation = self.data.xmat[self._link].reshape(3, 3)
        return self.data.xpos[self._link] + rotation @ np.array([0, 0, TCP_OFFSET_M])

    def tcp_yaw(self) -> float:
        rotation = self.data.xmat[self._link].reshape(3, 3)
        return math.atan2(rotation[1, 0], rotation[0, 0])

    def teleport(self, xyz: np.ndarray) -> None:
        """reset 전용: 물리 없이 그 자세로 옮긴다."""
        q = self.solve(xyz, iterations=200)
        self.data.qpos[self._qpos] = q
        self.data.qvel[self._dofs] = 0
        self.data.ctrl[:6] = q
        mujoco.mj_forward(self.model, self.data)

    def move_linear(self, xyz: np.ndarray, speed_m_s: float) -> None:
        """직선 보간 뒤 settle_s 동안 기다린다 (실물 movel 이 도착 후 반환하는 것과 같게)."""
        start = self.tcp().copy()
        distance = float(np.linalg.norm(xyz - start))
        ticks = max(1, math.ceil(distance / (speed_m_s * self.control_dt)))
        for k in range(1, ticks + 1):
            self._command(start + (xyz - start) * (k / ticks))
            self.tick()
        self.hold(self.settle_s)

    def move_linear_for(self, xyz: np.ndarray, seconds: float) -> None:
        """정해진 시간 동안 위치 · 자세(target_rotation 까지)를 함께 보간 (RL 한 스텝용, 끝난 뒤 기다리지 않음).

        자세를 한 번에 바꾸면 손목 힘 센서에 관성 힘이 70 N 넘게 튄다 (12-01 측정) → 실물 movel 처럼 나눠 돌린다.
        """
        start = self.tcp().copy()
        start_rotation = self.data.xmat[self._link].reshape(3, 3).copy()
        end_rotation = self.target_rotation
        turn = _rotation_error(end_rotation, start_rotation)
        ticks = max(1, round(seconds / self.control_dt))
        for k in range(1, ticks + 1):
            self.target_rotation = _rotate(start_rotation, turn * (k / ticks))
            self._command(start + (xyz - start) * (k / ticks))
            self.tick()
        self.target_rotation = end_rotation

    def hold(self, seconds: float) -> None:
        for _ in range(max(1, round(seconds / self.control_dt))):
            self.tick()

    def tick(self) -> None:
        for hook in self.tick_hooks:
            hook(self.control_dt)
        step_arm_servo(self.model, self.data, self._dofs, self._steps)

    def solve(self, xyz: np.ndarray, iterations: int = 5) -> np.ndarray:
        trial = self._scratch
        trial.qpos[:] = self.data.qpos
        q = trial.qpos[self._qpos].copy()
        for _ in range(iterations):
            trial.qpos[self._qpos] = q
            mujoco.mj_kinematics(self.model, trial)
            mujoco.mj_comPos(self.model, trial)  # mj_jac 에 필요
            q = np.clip(q + self._ik_step(trial, xyz), self._lower, self._upper)
        return q

    def ik_error(self, xyz: np.ndarray, iterations: int = 30) -> tuple[float, float]:
        """xyz · target_rotation 을 IK 로 풀었을 때 남는 위치 오차(m) · 자세 오차(rad). 못 닿으면 크다."""
        q = self.solve(xyz, iterations)
        trial = self._scratch
        trial.qpos[self._qpos] = q
        mujoco.mj_kinematics(self.model, trial)
        rotation = trial.xmat[self._link].reshape(3, 3)
        tcp = trial.xpos[self._link] + rotation @ np.array([0, 0, TCP_OFFSET_M])
        return (float(np.linalg.norm(xyz - tcp)),
                float(np.linalg.norm(_rotation_error(self.target_rotation, rotation))))

    def _ik_step(self, trial: mujoco.MjData, xyz: np.ndarray) -> np.ndarray:
        rotation = trial.xmat[self._link].reshape(3, 3)
        tcp = trial.xpos[self._link] + rotation @ np.array([0, 0, TCP_OFFSET_M])
        error = np.r_[xyz - tcp, _rotation_error(self.target_rotation, rotation)]
        jacp, jacr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        mujoco.mj_jac(self.model, trial, jacp, jacr, tcp, self._link)
        jac = np.vstack((jacp[:, self._dofs], jacr[:, self._dofs]))
        delta = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error)
        return np.clip(delta, -.05, .05)

    def _command(self, xyz: np.ndarray) -> None:
        self.data.ctrl[:6] = self.solve(xyz)
