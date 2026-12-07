"""잰 값(RealSense) + 물건 정보(DB 크기 · 모양 표)로 자세 · 쥐는 높이 · 기울기를 정한다 (실물과 같은 정보만 씀).

규칙표 (사용자 12-02 07시):
  자세: 잰 윗면 높이가 DB 크기로 계산한 자세별 높이 중 가장 가까운 것
  쥐는 깊이: 누운 원기둥 · 원뿔대 = 중심 높이 (둥근 면을 위쪽에서 쥐면 손가락이 비스듬히 닿아 굴림)
            나머지 = 윗면에서 min(20 mm, 0.6 h) (robot_control grasp_geometry)
  기울기: 누운 육각(초코비) = +30° (평평한 면이 바닥이면 수직인 면이 없음, 0° 는 꼭짓점을 쥠. 시험 8/8,
          −30° 는 팔이 못 가는 자세가 많아 +30°), 나머지 0°
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from .grasp_items import GraspItem

LYING_ROUND_SHAPES = ("cylinder", "frustum")
LYING_HEX_TILT_RAD = math.radians(30.0)
FRUSTUM_BOTTOM_RATIO = 39 / 65    # 초코픽 아랫지름 / 윗지름 (사용자 실측 65 · 39 mm, 메시와 같음)


def estimate_pose(item: GraspItem, measured_height_m: float) -> str:
    """잰 높이(윗면 − 작업대)에 가장 가까운 자세 이름."""
    heights = pose_heights(item)
    return min(heights, key=lambda pose: abs(heights[pose] - measured_height_m))


def pose_heights(item: GraspItem) -> dict[str, float]:
    """자세별 물건 높이 (m), DB 크기 기준."""
    return {pose: float(2 * _rotated_half(item, quat)[2]) for pose, quat in item.poses.items()}


def top_view_is_square(item: GraspItem, pose: str, tolerance_m: float = 0.001) -> bool:
    """위에서 본 두 변이 같은지 (세운 오레오 52 × 52 등)."""
    half = _rotated_half(item, item.poses[pose])
    return abs(half[0] - half[1]) < tolerance_m


def top_view_size_m(item: GraspItem, pose: str) -> tuple[float, float]:
    """그 자세에서 위에서 본 (긴 변, 짧은 변) (m), DB 크기 기준. 잰 윤곽과 비교할 때 쓴다."""
    half = _rotated_half(item, item.poses[pose])
    return float(2 * max(half[0], half[1])), float(2 * min(half[0], half[1]))


def grip_width_m(item: GraspItem, pose: str) -> float:
    """DB 크기로 정한 쥐는 폭 (m): 그 자세에서 위에서 본 짧은 변 (계획 Item.grip_width 와 같은 생각)."""
    half = _rotated_half(item, item.poses[pose])
    return float(2 * min(half[0], half[1]))


def grip_width_at_m(item: GraspItem, pose: str, height_m: float, depth_m: float, tilted: bool) -> float:
    """쥐는 높이(윗면에서 depth_m 아래)에서 손가락이 닫히는 방향의 물건 폭 (m), DB 크기 · 모양으로 계산.

    12-02: "DB 쥐는 폭 − 2 mm" 로 닫으면 둥근 · 원뿔 물건은 쥐는 높이의 폭이 더 좁아 손가락이 목표까지 닫혀도
    안 닿음 (누운 다이제: 20 mm 아래 폭 약 63 < 목표 68) → 시간 초과 64/100. 모양별로 그 높이의 폭을 쓴다.
    """
    hx, hy, hz = item.half_extents_m()
    if item.shape == "box" or (item.shape == "cylinder" and pose == "standing"):
        return grip_width_m(item, pose)
    if item.shape == "hex":
        if pose == "standing" or tilted:
            return 2 * hy                                    # 평평한 면 사이
        above_table = height_m - depth_m                     # 누움: 평평한 면이 바닥, 가운데 높이에서 꼭짓점 폭
        return 2 * hx - hx * abs(above_table - hy) / hy
    if item.shape == "frustum":
        top_d = 2 * hx
        if pose == "standing":
            return top_d - top_d * (1 - FRUSTUM_BOTTOM_RATIO) * depth_m / (2 * hz)
        return _chord(top_d * (1 + FRUSTUM_BOTTOM_RATIO) / 4, depth_m)   # 누움: 평균 지름의 원
    return _chord(hx, depth_m)                               # 누운 원기둥


def _chord(radius_m: float, depth_m: float) -> float:
    """원의 맨 위에서 depth 아래를 가로지르는 현의 길이."""
    d = min(depth_m, radius_m)
    return 2 * math.sqrt(radius_m ** 2 - (radius_m - d) ** 2)


def grasp_depth_m(item: GraspItem, pose: str, height_m: float,
                  max_depth_m: float, depth_ratio: float, lying_round_center: bool = True) -> float:
    """윗면에서 손끝(TCP)까지 내려갈 깊이 (m). lying_round_center=False 면 팀 방식 (모두 min(최대, 비율 × h))."""
    if lying_round_center and pose == "lying" and item.shape in LYING_ROUND_SHAPES:
        return height_m / 2
    return min(max_depth_m, depth_ratio * height_m)


def grasp_tilt_rad(item: GraspItem, pose: str, lying_hex_tilt: bool = True) -> float:
    return LYING_HEX_TILT_RAD if (lying_hex_tilt and pose == "lying" and item.shape == "hex") else 0.0


def _rotated_half(item: GraspItem, quat) -> np.ndarray:
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, np.asarray(quat, dtype=float))
    return np.abs(rotation.reshape(3, 3)) @ item.half_extents_m()
