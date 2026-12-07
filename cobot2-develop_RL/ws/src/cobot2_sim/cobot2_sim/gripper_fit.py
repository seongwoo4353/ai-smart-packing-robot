"""시뮬 RG2 를 실물 TCP 길이에 맞춘다: 닫힌 손끝이 장착면(link_6)에서 tip_length 에 오게 그리퍼 전체를 공구 축으로 옮긴다.

12-02 (사용자 결정: 206 mm 기준): 시뮬 모델의 닫힌 손끝은 장착면에서 약 234 mm, 실물 TP TCP 는 206 mm
(= robot.yaml gripper.finger_length_closed_mm). 시뮬 TCP 가 손끝보다 28 mm 위라 얇은 마이쮸(12 mm) 에서
손가락이 작업대에 먼저 닿아 못 잡았음 (실물은 잡음). 실행 중 모델 값만 바꾼다 (robot.xml 은 그대로).
"""

from __future__ import annotations

import mujoco
import numpy as np

from .rg2_sim import SimRG2

KNUCKLE_BODIES = ("rg2_left_outer_knuckle", "rg2_left_inner_knuckle",
                  "rg2_right_outer_knuckle", "rg2_right_inner_knuckle")   # link_6 에 직접 붙은 RG2 몸체들
FINGER_BODIES = ("rg2_left_inner_finger", "rg2_right_inner_finger")
BASE_MESHES = ("base_link", "rg2_visual_base_link")                       # link_6 에 붙은 RG2 본체 geom


def fit_tip_length(model: mujoco.MjModel, tip_length_m: float) -> float:
    """닫힌 손끝이 장착면에서 tip_length_m 에 오게 옮기고, 옮긴 거리(m, + = 장착면 쪽)를 돌려준다."""
    shift = closed_tip_length_m(model) - tip_length_m
    shift_gripper(model, shift)
    return shift


def shift_gripper(model: mujoco.MjModel, shift_m: float) -> None:
    """RG2 전체를 공구 축으로 shift_m 만큼 장착면 쪽으로 옮긴다 (음수면 멀어짐 = 손끝이 길어짐)."""
    for name in KNUCKLE_BODIES:
        model.body_pos[model.body(name).id][2] -= shift_m
    for geom in _base_geoms(model):
        model.geom_pos[geom][2] -= shift_m


def closed_tip_length_m(model: mujoco.MjModel) -> float:
    """손가락을 다 오므렸을 때 장착면(link_6 원점)에서 손가락 가장 아래 점까지 공구 축 거리 (m)."""
    data = mujoco.MjData(model)
    SimRG2(model, data).snap_to_width(0.0)
    mujoco.mj_forward(model, data)
    link = model.body("link_6").id
    rotation, origin = data.xmat[link].reshape(3, 3), data.xpos[link]
    return max(_farthest_along_tool(model, data, geom, rotation, origin) for geom in _finger_geoms(model))


def _farthest_along_tool(model, data, geom: int, rotation: np.ndarray, origin: np.ndarray) -> float:
    mesh = model.geom_dataid[geom]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    vertices = model.mesh_vert[start:start + count] @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
    return float(((vertices - origin) @ rotation)[:, 2].max())


def _finger_geoms(model: mujoco.MjModel) -> list[int]:
    bodies = {model.body(name).id for name in FINGER_BODIES}
    return [g for g in range(model.ngeom)
            if model.geom_bodyid[g] in bodies and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]


def _base_geoms(model: mujoco.MjModel) -> list[int]:
    link = model.body("link_6").id
    return [g for g in range(model.ngeom)
            if model.geom_bodyid[g] == link and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
            and model.mesh(model.geom_dataid[g]).name in BASE_MESHES]
