"""카메라 내부값 · 자세 (설계 4.1).

좌표 약속 (RealSense · OpenCV 와 같음)
  카메라 광학 좌표: x = 영상 오른쪽, y = 영상 아래, z = 앞(보는 방향). 깊이 = 카메라 z (mm)
  T_base_cam: 카메라 → BASE 4×4 (위치 mm)
움직이면서 찍은 영상은 찍은 시각의 관절값으로 T_base_cam 을 만든다 (pose_at_stamp).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def scaled(self, s: float) -> "Intrinsics":
        """해상도를 s 배로 (렌더를 가볍게: 1/2 · 1/4)."""
        return Intrinsics(self.fx * s, self.fy * s, (self.cx + 0.5) * s - 0.5, (self.cy + 0.5) * s - 0.5,
                          int(round(self.width * s)), int(round(self.height * s)))

    def rays(self, pixels=None) -> np.ndarray:
        """픽셀마다 카메라 좌표 광선 (z = 1 로 맞춤 → 광선 길이 변수 = 깊이). 반환 (N, 3)."""
        vs, us = pixel_grid(self) if pixels is None else pixels
        us = np.asarray(us, dtype=float).ravel()
        vs = np.asarray(vs, dtype=float).ravel()
        return np.stack([(us - self.cx) / self.fx, (vs - self.cy) / self.fy, np.ones_like(us)], axis=1)


def pixel_grid(intr: Intrinsics):
    vs, us = np.mgrid[0:intr.height, 0:intr.width]
    return vs.ravel(), us.ravel()


def look_down(x: float, y: float, z: float, yaw: float = 0.0) -> np.ndarray:
    """BASE (x, y, z) 에서 바로 아래(−z)를 보는 카메라. yaw = 영상 오른쪽(카메라 x)이 BASE x 에서 돈 각."""
    c, s = np.cos(yaw), np.sin(yaw)
    xc = np.array([c, s, 0.0])
    zc = np.array([0.0, 0.0, -1.0])
    yc = np.cross(zc, xc)
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = xc, yc, zc, (x, y, z)
    return t


def interp_joints(stamp: float, t0: float, q0, t1: float, q1) -> np.ndarray:
    """설계 4.1: 영상 시각 stamp 의 관절값 = joint_states 두 개 사이 선형 보간 (밖이면 가까운 쪽)."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    if t1 <= t0:
        return q1.copy()
    a = min(max((stamp - t0) / (t1 - t0), 0.0), 1.0)
    return q0 + a * (q1 - q0)


def pose_at_stamp(stamp: float, t0: float, q0, t1: float, q1, fk, t_tcp_cam: np.ndarray) -> np.ndarray:
    """T_base_cam(t_I) = FK(q(t_I)) · T_tcp_cam. fk = 관절값 → T_base_tcp 4×4 (실물: URDF 정기구학)."""
    return np.asarray(fk(interp_joints(stamp, t0, q0, t1, q1)), float) @ np.asarray(t_tcp_cam, float)
