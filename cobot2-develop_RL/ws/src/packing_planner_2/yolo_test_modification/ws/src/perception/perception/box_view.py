"""상자 위 촬영 자세를 좌표로 자동 계산 (2026-12-01). ROS 없이 동작.

상자 자리(계획 box_pose) · 안쪽 크기 · Hand-Eye · 카메라 내부값 → 카메라 광축이 상자 바닥 가운데를 지나고
바닥 네 모서리가 화면에 다 들어오는 가장 낮은 TCP 자세. 자세마다 제어와 같은 안전 검사를 한다.
이동은 관절 직선(movej)이라 중간 손끝 높이를 fkin 으로 검사한다 (joint_path_min_z). 팔 전체의 충돌은 검사하지 못한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

TIP_CLEARANCE_MM = 60.0      # 손끝이 상자 벽 윗면보다 이만큼은 위 [제안: 실물 확인]
PATH_CLEARANCE_MM = 40.0     # 이동 중에도 상자 벽 윗면보다 이만큼은 위 [제안: 실물 확인]
IMAGE_MARGIN_PX = 20         # 바닥 모서리가 화면 가장자리에서 이만큼 안쪽
MIN_CAMERA_MM = 300.0        # 카메라 ~ 상자 바닥 최소 거리 (깊이 최소 거리 여유)
PATH_STEPS = 24
Z_STEP_MM, Z_SPAN_MM = 5.0, 300.0


@dataclass(frozen=True)
class ViewPose:
    posx: list[float]
    camera_to_floor_mm: float
    corners_px: list[tuple[float, float]]


def box_corners(origin_mm, yaw_rad, inner_mm, z_mm):
    """상자 안쪽 네 모서리 (BASE, 높이 z_mm)."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    w, d = float(inner_mm[0]), float(inner_mm[1])
    return np.array([[origin_mm[0] + c * x - s * y, origin_mm[1] + s * x + c * y, z_mm]
                     for x, y in ((0, 0), (w, 0), (w, d), (0, d))])


def _wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def view_poses(origin_mm, yaw_rad, inner_mm, vcfg, limits, intr, image_wh) -> tuple[list[ViewPose], str]:
    """(쓸 수 있는 자세들 — 관찰 자세 손목(A 180)에 가까운 순, 없을 때 이유)."""
    from robot_control.dsr_safe import pose_problems
    from robot_control.transforms import posx_to_matrix
    floor_z, top_z = float(origin_mm[2]), float(origin_mm[2]) + float(inner_mm[2])
    floor = box_corners(origin_mm, yaw_rad, inner_mm, floor_z)
    center = floor.mean(axis=0)
    w, h = image_wh
    out, why = [], "화면에 상자 바닥이 다 들어오지 않음"
    for turn in (0.0, 90.0, 180.0, 270.0):
        a = _wrap(math.degrees(yaw_rad) + turn)
        for z in np.arange(top_z + TIP_CLEARANCE_MM, top_z + TIP_CLEARANCE_MM + Z_SPAN_MM, Z_STEP_MM):
            posx = [0.0, 0.0, float(z), a, 180.0, 0.0]
            cam = posx_to_matrix(posx) @ vcfg.tcp_to_camera
            eye, axis = cam[:3, 3], cam[:3, 2]
            if axis[2] > -0.9:
                why = "카메라가 아래를 보지 않음 (Hand-Eye 확인)"
                break
            hit = eye + axis * (floor_z - eye[2]) / axis[2]
            posx[0], posx[1] = float(center[0] - hit[0]), float(center[1] - hit[1])
            eye = eye + [posx[0], posx[1], 0.0]
            dist = float(eye[2] - floor_z)
            if dist < MIN_CAMERA_MM:
                continue
            p = (floor - eye) @ cam[:3, :3]                      # 카메라 좌표계
            if not (p[:, 2] > 0).all():
                continue
            u, v = intr.fx * p[:, 0] / p[:, 2] + intr.ppx, intr.fy * p[:, 1] / p[:, 2] + intr.ppy
            m = IMAGE_MARGIN_PX
            if u.min() < m or v.min() < m or u.max() > w - m or v.max() > h - m:
                continue
            bad = pose_problems(posx, limits)
            if bad:
                why = bad[0][1]
                break                                            # 더 높이면 거리 · 팔 높이가 더 나빠진다
            out.append(ViewPose([round(x, 1) for x in posx], round(dist, 1),
                                [(round(float(i)), round(float(j))) for i, j in zip(u, v)]))
            break
    out.sort(key=lambda q: abs(_wrap(q.posx[3] - 180.0)))
    return out, "" if out else why


def joint_path_min_z(start_j, goal_j, fkin, steps: int = PATH_STEPS) -> float:
    """관절을 똑같은 비율로 움직일 때(movej) 지나는 TCP 의 가장 낮은 높이 (mm)."""
    a, b = np.asarray(start_j, dtype=float), np.asarray(goal_j, dtype=float)
    return min(float(fkin([float(x) for x in a + (b - a) * k / steps])[2]) for k in range(steps + 1))


def choose_joint_goal(poses, start_j, top_z_mm, ikin, fkin, round_trip_ok):
    """역기구학 왕복과 이동 중 높이가 맞는 자세 중 관절을 가장 적게 움직이는 것. (ViewPose, posj) 또는 (None, 이유)."""
    best, why = None, "쓸 자세 없음"
    for v in poses:
        if not round_trip_ok(v.posx, ikin, fkin):
            why = f"역기구학 검사 실패 {v.posx}"
            continue
        goal = [float(x) for x in ikin(v.posx)]
        low = joint_path_min_z(start_j, goal, fkin)
        if low < top_z_mm + PATH_CLEARANCE_MM:
            why = f"이동 중 손끝 높이 {low:.0f} < {top_z_mm + PATH_CLEARANCE_MM:.0f} mm"
            continue
        travel = max(abs(g - s) for g, s in zip(goal, start_j))
        if best is None or travel < best[0]:
            best = (travel, v, goal)
    return (best[1], best[2]) if best else (None, why)
