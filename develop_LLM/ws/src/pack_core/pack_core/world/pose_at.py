"""찍은 순간 카메라 자세 (설계 1장 ① 센서 · 시각 맞춤). ROS 무관.

    T_base_cam(t) = FK(q(t − Δt)) · T_flange_cam
q(t) 는 joint_states (100 Hz, 관절 속도 q̇ 포함) 를 시각으로 보간한다. 마지막 샘플보다 뒤면
q̇ 로 외삽한다 (위치를 시간으로 미분하지 않는다 — q̇ 는 제어기가 준 값).
카메라 속도 v 는 FK 의 방향 미분: v ≈ (FK(q + ε q̇) − FK(q)) / ε 의 위치 부분 (측정 잡음 R(v) 에 씀).
Δt = 카메라 시계 − 로봇 시계 차이 (자가 측정 calib 이 잼).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Sequence

import numpy as np

FK = Callable[[np.ndarray], np.ndarray]      # q → 4×4 (BASE ← flange), 위치 mm


@dataclass(frozen=True)
class JointSample:
    t: float
    q: np.ndarray
    qd: np.ndarray | None = None


@dataclass(frozen=True)
class CamPose:
    T: np.ndarray            # 4×4 BASE ← cam
    q: np.ndarray
    speed_mm_s: float
    extrapolated_s: float    # 마지막 샘플에서 얼마나 외삽했나 (0 이면 보간)


def q_at(samples: Sequence[JointSample], t: float, max_extrap_s: float = 0.05) -> tuple[np.ndarray, np.ndarray, float]:
    """시각 t 의 (q, q̇, 외삽 s). 샘플은 시각 오름차순."""
    if not samples:
        raise ValueError("joint_states 없음")
    ts = np.array([s.t for s in samples])
    i = int(np.searchsorted(ts, t))
    if i == 0:
        s = samples[0]
        return s.q.copy(), _qd(samples, 0), 0.0
    if i >= len(samples):
        s = samples[-1]
        qd = _qd(samples, len(samples) - 1)
        dt = t - s.t
        if dt > max_extrap_s:
            raise ValueError(f"joint_states 가 {dt * 1000:.0f} ms 늦음 (한도 {max_extrap_s * 1000:.0f} ms)")
        return s.q + qd * dt, qd, dt
    a, b = samples[i - 1], samples[i]
    w = (t - a.t) / (b.t - a.t) if b.t > a.t else 0.0
    q = (1 - w) * a.q + w * b.q
    qd = (1 - w) * _qd(samples, i - 1) + w * _qd(samples, i)
    return q, qd, 0.0


def _qd(samples: Sequence[JointSample], i: int) -> np.ndarray:
    s = samples[i]
    if s.qd is not None:
        return np.asarray(s.qd, dtype=float)
    return np.zeros_like(s.q)        # 속도가 안 오면 0 (미분으로 만들지 않음)


def cam_pose_at(samples: Sequence[JointSample], t_capture: float, fk: FK, T_flange_cam: np.ndarray,
                clock_offset_s: float = 0.0, max_extrap_s: float = 0.05, eps: float = 1e-3) -> CamPose:
    q, qd, ex = q_at(samples, t_capture - clock_offset_s, max_extrap_s)
    T_f = fk(q)
    T = T_f @ T_flange_cam
    T2 = fk(q + eps * qd) @ T_flange_cam
    speed = float(np.linalg.norm(T2[:3, 3] - T[:3, 3]) / eps)
    return CamPose(T, q, speed, ex)
