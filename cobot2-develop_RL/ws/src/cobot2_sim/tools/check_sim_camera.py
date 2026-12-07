"""관찰 자세(robot.yaml camera_scan.observe_posx)에서 시뮬 RealSense 로 물건 7종을 재고 참값과 비교한다.

실행 (저장소 최상위, 화면 없음):
  PYTHONPATH=ws/src/cobot2_sim:ws/src/robot_control MUJOCO_GL=egl \
    ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/check_sim_camera.py
출력: 물건 · 자세 · yaw 별 중심 오차(mm) · yaw 오차(°) · 윗면 높이 오차(mm), 잡음 없음 / 있음.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from cobot2_sim.arm_motion import ArmMover, tool_down_rotation
from cobot2_sim.environment import HOME
from cobot2_sim.multi_item_scene import ItemPhysics, MultiItemScene
from cobot2_sim.sim_realsense import NO_NOISE, CameraNoise, SimRealSense

OBSERVE_TCP_M = np.array([0.5682, -0.1083, 0.2876])   # observe_posx [568.2, −108.3, 287.6, 180, 180, 0]
OBSERVE_YAW = 0.0                                     # 시뮬 yaw 0 에서 카메라가 (590, −171) 위 = 실물 설명과 같음
ITEM_XY_M = (0.60, -0.185)
YAWS_DEG = (0, 45, 90)
SETTLE_S = 0.5
ROUND_SHAPES = ("cylinder", "frustum")                # 세우면 방향이 없는 모양


def main() -> None:
    scene = MultiItemScene()
    data = mujoco.MjData(scene.model)
    camera = SimRealSense(scene.model)
    rng = np.random.default_rng(0)
    print(f"{'물건':<6}{'자세':<10}{'yaw':>4} | {'중심':>6}{'yaw':>6}{'윗면':>6} (잡음 없음) | "
          f"{'중심':>6}{'yaw':>6}{'윗면':>6} (잡음)")
    try:
        for pid, item in scene.items.items():
            for pose in item.poses:
                for yaw in YAWS_DEG:
                    place(scene, data, pid, pose, math.radians(yaw))
                    clean = errors(scene, data, camera, pid, rng, NO_NOISE)
                    noisy = errors(scene, data, camera, pid, rng, CameraNoise())
                    print(f"{pid:<6}{pose:<10}{yaw:>4} | {clean} | {noisy}")
    finally:
        camera.close()


def place(scene: MultiItemScene, data: mujoco.MjData, pid: str, pose: str, yaw_rad: float) -> None:
    mujoco.mj_resetData(scene.model, data)
    data.qpos[:6] = HOME
    data.ctrl[:6] = HOME
    item = scene.items[pid]
    scene.activate(data, pid, ItemPhysics(1.0, item.mass_kg, 0.8), ITEM_XY_M, yaw_rad, pose)
    arm = ArmMover(scene.model, data, 0.02)
    arm.target_rotation = tool_down_rotation(OBSERVE_YAW)
    arm.teleport(OBSERVE_TCP_M)
    for _ in range(round(SETTLE_S / scene.model.opt.timestep)):
        mujoco.mj_step(scene.model, data)


def errors(scene, data, camera, pid, rng, noise) -> str:
    result = camera.measure(data, scene.item_geoms(pid), rng, noise)
    if result is None:
        return f"{'못 잼':>18}"
    center, quat = scene.pose_of(data, pid)
    top_mm = (center[2] + scene.half_extents_world(pid, quat)[2]) * 1000
    center_err = math.dist(result.center_mm, center[:2] * 1000)
    yaw_err = yaw_error_deg(scene, pid, quat, result.yaw_deg)
    yaw_text = "  -" if yaw_err is None else f"{yaw_err:6.1f}"
    return f"{center_err:6.1f}{yaw_text:>6}{result.top_z_mm - top_mm:6.1f}"


def yaw_error_deg(scene, pid, quat, measured_deg: float) -> float | None:
    """위에서 본 긴 변 방향과 비교 (180° 주기). 세운 원기둥 · 원뿔대는 방향이 없어 None."""
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, quat)
    rotation = rotation.reshape(3, 3)
    half = scene.items[pid].half_extents_m()
    horizontal = [half[k] * np.linalg.norm(rotation[:2, k]) for k in range(3)]
    footprint = sorted(horizontal, reverse=True)
    if scene.items[pid].shape in ROUND_SHAPES and abs(footprint[0] - footprint[1]) < 1e-3:
        return None
    axis = rotation[:2, int(np.argmax(horizontal))]
    truth = math.degrees(math.atan2(axis[1], axis[0]))
    return abs((measured_deg - truth + 90) % 180 - 90)


if __name__ == "__main__":
    main()
