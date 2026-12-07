"""물건 7종을 한 모델에 넣고, 에피소드마다 하나만 작업대에 놓는 장면.

매 에피소드 모델을 다시 만들면 느리므로 7종을 한 번만 컴파일한다. 쓰지 않는 물건은 작업대에서
멀리 떨어진 주차대(PARK) 위에 둔다. 물건 하나를 고르면 크기 · 질량 · 마찰을 바꾸고 위치 · yaw · 자세로 놓는다.
크기 바꾸기는 상자 · 원기둥만 된다 (육각 · 원뿔대는 메시라 실행 중 크기를 바꾸지 않는다).
"""

from __future__ import annotations

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .environment import TABLE_Z, scene_xml
from .grasp_items import GraspItem, load_items
from .grasp_scene import add_wrist_force_sensor, hold_static_friction, tip_geoms
from .gripper_fit import fit_tip_length, shift_gripper
from .real_grasp import REAL_GRASP

PARK_Y_M = -2.0            # 주차대 위치 (작업대 y −0.325 ~ 0.325 와 충분히 떨어짐)
PARK_SPACING_M = 0.4
DROP_GAP_M = 0.002         # 놓을 때 바닥에서 띄우는 높이 (겹침 방지)
# 둥근 물건은 구름 마찰을 켠다 (condim 6). condim 4 에선 구름 마찰이 계산되지 않아, 누운 다이제가 놓을 때 생긴
# 흔들림으로 로봇이 안 건드려도 2 초에 최대 24.5 mm 굴러감 → "밀었음" 오판 (12-02 06시 확인)
ROUND_SHAPES = ("cylinder", "frustum", "hex")
ROLLING_CONDIM = 6
DEFAULT_ROLLING_M = 0.0035 # [추정] 비닐 · 종이 포장. 무작위화 범위의 가운데
DEFAULT_TORSION_M = 0.0125 # 비틀림 마찰 (m) [추정] 0.005 ~ 0.02 무작위화의 가운데 (12-02 비교: 0.02 → 0.005 에서 규칙 61 → 56 %)


@dataclass(frozen=True)
class ItemPhysics:
    """시뮬에만 넣는 실제 값 (정책은 모름). scale 은 상자 · 원기둥 크기 배율."""

    scale: float
    mass_kg: float
    friction: float
    rolling_m: float = DEFAULT_ROLLING_M   # 구름 마찰 (m). 둥근 물건에만 씀
    torsion_m: float = DEFAULT_TORSION_M   # 비틀림 마찰 (m). 손끝은 0.005, MuJoCo 는 큰 쪽을 씀


@dataclass(frozen=True)
class _ItemIds:
    body: int
    geom: int
    qpos: int
    dof: int


class MultiItemScene:
    """7종 장면. activate() 로 물건 하나를 작업대에 놓고 나머지는 주차대로 보낸다."""

    def __init__(self) -> None:
        self.items: dict[str, GraspItem] = load_items()
        self.model = _build_model(tuple(self.items))
        self.tip_length_m = REAL_GRASP.finger_length_closed_mm / 1000
        self.gripper_shift_m = fit_tip_length(self.model, self.tip_length_m)
        self._ids = {pid: self._lookup(pid) for pid in self.items}
        self._base_size = {pid: self.model.geom_size[i.geom].copy() for pid, i in self._ids.items()}
        self._base_mass = {pid: float(self.model.body_mass[i.body]) for pid, i in self._ids.items()}
        self._base_inertia = {pid: self.model.body_inertia[i.body].copy() for pid, i in self._ids.items()}
        self._base_condim = {pid: int(self.model.geom_condim[i.geom]) for pid, i in self._ids.items()}
        self._tips = tip_geoms(self.model)

    def activate(self, data: mujoco.MjData, pid: str, physics: ItemPhysics,
                 xy_m, yaw_rad: float, pose: str) -> np.ndarray:
        """pid 를 작업대 xy 에 yaw · 자세로 놓는다. 놓은 자세의 쿼터니언(w, x, y, z)을 돌려준다."""
        self.park_all(data)
        self._apply_physics(pid, physics)
        quat = world_quat(yaw_rad, self.items[pid].poses[pose])
        z = TABLE_Z + self.half_extents_world(pid, quat, physics.scale)[2] + DROP_GAP_M
        self._set_free_pose(data, pid, (xy_m[0], xy_m[1], z), quat)
        return quat

    def set_tip_length(self, tip_length_m: float) -> None:
        """닫힌 손끝 길이(장착면 → 손끝)를 바꾼다. 무작위화용: 실물 값을 모름 (TP 206 · 자 215 ~ 220 mm)."""
        shift_gripper(self.model, self.tip_length_m - tip_length_m)
        self.tip_length_m = tip_length_m

    def park_all(self, data: mujoco.MjData) -> None:
        for index, pid in enumerate(self.items):
            z = self.items[pid].half_extents_m()[2] * 1.2 + DROP_GAP_M
            self._set_free_pose(data, pid, (index * PARK_SPACING_M, PARK_Y_M, z), (1, 0, 0, 0))

    def pose_of(self, data: mujoco.MjData, pid: str) -> tuple[np.ndarray, np.ndarray]:
        """물건 중심 위치(m)와 쿼터니언(w, x, y, z)."""
        body = self._ids[pid].body
        return data.xpos[body].copy(), data.xquat[body].copy()

    def half_extents_world(self, pid: str, quat, scale: float = 1.0) -> np.ndarray:
        """그 자세로 놓였을 때 BASE x · y · z 방향 반폭 (m)."""
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, np.asarray(quat, dtype=float))
        half = self.items[pid].half_extents_m() * (scale if self._scalable(pid) else 1.0)
        return np.abs(rotation.reshape(3, 3)) @ half

    def fingers_touch(self, data: mujoco.MjData, pid: str) -> bool:
        """RG2 손끝이 pid 물건에 닿아 있는지 (MuJoCo 접촉 목록)."""
        item, tips = self.item_geoms(pid), set(self._tips)
        for contact in data.contact[:data.ncon]:
            pair = {int(contact.geom1), int(contact.geom2)}
            if pair & tips and pair & item:
                return True
        return False

    def speed_of(self, data: mujoco.MjData, pid: str) -> tuple[float, float]:
        """물건의 직선 속도 (m/s) · 회전 속도 (rad/s)."""
        dof = self._ids[pid].dof
        velocity = data.qvel[dof:dof + 6]
        return float(np.linalg.norm(velocity[:3])), float(np.linalg.norm(velocity[3:]))

    def item_geom(self, pid: str) -> int:
        return self._ids[pid].geom

    def item_geoms(self, pid: str) -> set[int]:
        """충돌 · 겉모양 geom 전부 (카메라 분할 마스크용)."""
        body = self._ids[pid].body
        return {g for g in range(self.model.ngeom) if self.model.geom_bodyid[g] == body}

    # ---- 내부 ---------------------------------------------------------------------
    def _lookup(self, pid: str) -> _ItemIds:
        joint = self.model.joint(f"item_{pid}_free")
        return _ItemIds(self.model.body(f"item_{pid}").id, self.model.geom(f"item_{pid}_geom").id,
                        int(joint.qposadr[0]), int(joint.dofadr[0]))

    def _scalable(self, pid: str) -> bool:
        return self.items[pid].shape in ("box", "cylinder")

    def _apply_physics(self, pid: str, physics: ItemPhysics) -> None:
        ids = self._ids[pid]
        scale = physics.scale if self._scalable(pid) else 1.0
        self.model.geom_size[ids.geom] = self._base_size[pid] * scale
        half = self.items[pid].half_extents_m() * scale
        self.model.geom_rbound[ids.geom] = float(np.linalg.norm(half))
        self.model.geom_aabb[ids.geom] = (0, 0, 0, *half)
        mass_ratio = physics.mass_kg / self._base_mass[pid]
        self.model.body_mass[ids.body] = physics.mass_kg
        self.model.body_inertia[ids.body] = self._base_inertia[pid] * mass_ratio * scale ** 2
        for geom in (ids.geom, *self._tips):
            self.model.geom_friction[geom, 0] = physics.friction   # 손끝도 같은 값 (MuJoCo 는 큰 쪽을 씀)
        self.model.geom_friction[ids.geom, 1] = physics.torsion_m
        self._apply_rolling(pid, physics.rolling_m)

    def _apply_rolling(self, pid: str, rolling_m: float) -> None:
        geom = self._ids[pid].geom
        if self.items[pid].shape in ROUND_SHAPES:
            self.model.geom_condim[geom] = ROLLING_CONDIM
            self.model.geom_friction[geom, 2] = rolling_m
        else:
            self.model.geom_condim[geom] = self._base_condim[pid]

    def _set_free_pose(self, data: mujoco.MjData, pid: str, xyz, quat) -> None:
        ids = self._ids[pid]
        data.qpos[ids.qpos:ids.qpos + 7] = [*xyz, *quat]
        data.qvel[ids.dof:ids.dof + 6] = 0


def world_quat(yaw_rad: float, pose_quat) -> np.ndarray:
    """BASE z 축 yaw 회전 × 물건 자세 회전."""
    yaw = np.array([np.cos(yaw_rad / 2), 0.0, 0.0, np.sin(yaw_rad / 2)])
    result = np.zeros(4)
    mujoco.mju_mulQuat(result, yaw, np.asarray(pose_quat, dtype=float))
    return result


def orientation_change_deg(quat_a, quat_b) -> float:
    """두 자세 사이 회전 각도 (도)."""
    dot = abs(float(np.dot(quat_a, quat_b)))
    return float(np.degrees(2 * np.arccos(np.clip(dot, -1.0, 1.0))))


def _build_model(product_ids: tuple[str, ...]) -> mujoco.MjModel:
    xml, _, _ = scene_xml(product_ids)
    root = ET.fromstring(xml)
    add_wrist_force_sensor(root)
    _add_parking_platform(root, len(product_ids))
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    hold_static_friction(model)
    return model


def _add_parking_platform(root: ET.Element, count: int) -> None:
    half_x = PARK_SPACING_M * count / 2 + 0.2
    world = root.find("worldbody")
    ET.SubElement(world, "geom", name="parking", type="box", rgba=".3 .3 .3 1",
                  pos=f"{half_x - 0.2:.3f} {PARK_Y_M} -0.02", size=f"{half_x:.3f} 0.3 0.02")
