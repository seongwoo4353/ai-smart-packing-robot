"""좌표 변환 · 깊이 도우미 (무게측정 · 다각도촬영 공용).

- 로봇 자세 posx = [x, y, z, rx, ry, rz] (mm, deg, Doosan ZYZ 오일러)
- 보정 행렬 T_gripper2camera.npy: 그리퍼(플랜지 · TCP) 좌표계 → 카메라 좌표계 (mm)
  원본: ~/corecode/Calibration_Tutorial/T_gripper2camera.npy (2026-11-24 보정)
"""
import os

import numpy as np
from scipy.spatial.transform import Rotation

COMMON_DIR = os.path.dirname(os.path.abspath(__file__))
CALIB_PATH = os.path.join(COMMON_DIR, "T_gripper2camera.npy")


def load_gripper2cam(path=CALIB_PATH):
    return np.load(path)


def posx_to_matrix(pos):
    """posx [x, y, z, rx, ry, rz] → 4x4 동차 행렬 (base 기준)."""
    x, y, z, rx, ry, rz = pos[:6]
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    T[:3, 3] = [x, y, z]
    return T


def matrix_to_posx(T):
    """4x4 동차 행렬 → posx [x, y, z, rx, ry, rz]."""
    rx, ry, rz = Rotation.from_matrix(T[:3, :3]).as_euler("ZYZ", degrees=True)
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), float(rx), float(ry), float(rz)]


def pixel_to_camera(u, v, depth_mm, intrinsics):
    """픽셀 (u, v) + 깊이(mm) → 카메라 좌표 (mm)."""
    x = (u - intrinsics["ppx"]) * depth_mm / intrinsics["fx"]
    y = (v - intrinsics["ppy"]) * depth_mm / intrinsics["fy"]
    return np.array([x, y, depth_mm], dtype=float)


def camera_to_base(cam_xyz, robot_posx, gripper2cam):
    """카메라 좌표 (mm) → 로봇 base 좌표 (mm). robot_posx는 사진을 찍은 순간의 자세."""
    base2cam = posx_to_matrix(robot_posx) @ gripper2cam
    return (base2cam @ np.append(cam_xyz, 1.0))[:3]


def median_depth(depth_frame, u, v, win=5):
    """(u, v) 주변 (2*win+1)^2 픽셀 중 0이 아닌 깊이의 중앙값(mm). 없으면 None."""
    h, w = depth_frame.shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return None
    patch = depth_frame[max(0, v - win):min(h, v + win + 1), max(0, u - win):min(w, u + win + 1)]
    valid = patch[patch > 0]
    if valid.size == 0:
        return None
    return float(np.median(valid))
