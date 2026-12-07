"""물건 7종 × 안정 자세 × yaw 를 작업대에 놓고 1 초 뒤 그대로 있는지 확인한다 (화면 없음).

실행 (저장소 최상위):
  PYTHONPATH=ws/src/cobot2_sim ~/cobot2_sim_venv/bin/python ws/src/cobot2_sim/tools/check_item_poses.py
판정: 위치 변화 ≤ 5 mm, 자세 변화 ≤ 8° 이면 OK (원뿔대 눕힘은 약 6° 기울어 멈추는 것이 정상).
"""

from __future__ import annotations

import mujoco
import numpy as np

from cobot2_sim.environment import HOME
from cobot2_sim.multi_item_scene import ItemPhysics, MultiItemScene, orientation_change_deg

ITEM_XY_M = (0.60, -0.185)     # 관찰 자세 카메라 가운데 아래 (robot.yaml camera_scan)
YAWS_DEG = (0, 45, 90)
SETTLE_S = 1.0
MAX_MOVE_MM, MAX_TURN_DEG = 5.0, 8.0


def main() -> None:
    scene = MultiItemScene()
    data = mujoco.MjData(scene.model)
    print(f"{'물건':<6}{'자세':<10}{'yaw':>5}{'이동 mm':>9}{'회전 °':>8}  판정")
    failures = 0
    for pid, item in scene.items.items():
        for pose in item.poses:
            for yaw in YAWS_DEG:
                move_mm, turn_deg = settle_once(scene, data, pid, pose, np.radians(yaw))
                ok = move_mm <= MAX_MOVE_MM and turn_deg <= MAX_TURN_DEG
                failures += not ok
                print(f"{pid:<6}{pose:<10}{yaw:>5}{move_mm:>9.1f}{turn_deg:>8.1f}  {'OK' if ok else '확인'}")
    print(f"확인 필요 {failures} 건")


def settle_once(scene: MultiItemScene, data: mujoco.MjData, pid: str, pose: str,
                yaw_rad: float) -> tuple[float, float]:
    mujoco.mj_resetData(scene.model, data)
    data.qpos[:6] = HOME
    data.ctrl[:6] = HOME
    item = scene.items[pid]
    quat = scene.activate(data, pid, ItemPhysics(1.0, item.mass_kg, 0.8), ITEM_XY_M, yaw_rad, pose)
    mujoco.mj_forward(scene.model, data)
    start, _ = scene.pose_of(data, pid)
    for _ in range(round(SETTLE_S / scene.model.opt.timestep)):
        mujoco.mj_step(scene.model, data)
    end, end_quat = scene.pose_of(data, pid)
    move_mm = float(np.linalg.norm((end - start)[:2]) * 1000)
    return move_mm, orientation_change_deg(quat, end_quat)


if __name__ == "__main__":
    main()
