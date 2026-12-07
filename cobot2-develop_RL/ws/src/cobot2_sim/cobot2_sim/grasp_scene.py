"""다이제 파지 RL 용 장면: 손목 힘 센서 추가, 다이제 크기 · 질량 · 마찰 설정, 손끝 높이 표.

기존 environment.scene_xml 결과에 손목 힘 센서만 덧붙인다 (robot.xml 은 그대로).
"""

from __future__ import annotations

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .environment import TABLE_Z, scene_xml
from .rg2_sim import LEFT_TIP_BODY, RIGHT_TIP_BODY, set_finger_angle

PRODUCT = "P004"
DIGESTIVE_MASS_G = 225.0      # 사용자 실측 (12-01). DB mongo_seed.json 에 weight_g 가 없을 때 쓴다
WRIST_SENSOR = "wrist_force"


@dataclass(frozen=True)
class ItemSpec:
    """DB 값 (정책이 아는 값)."""

    diameter_m: float
    height_m: float
    mass_kg: float


@dataclass(frozen=True)
class ItemActual:
    """시뮬에 실제로 넣는 값 (랜덤화 결과, 정책은 모름)."""

    radius_m: float
    height_m: float
    mass_kg: float
    friction: float


def build_model() -> tuple[mujoco.MjModel, ItemSpec]:
    xml, products, _ = scene_xml((PRODUCT,))
    root = ET.fromstring(xml)
    add_wrist_force_sensor(root)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    hold_static_friction(model)
    return model, _item_spec(products[PRODUCT])


def apply_item(model: mujoco.MjModel, actual: ItemActual) -> None:
    """크기 · 질량 · 관성 · 마찰을 모델에 반영한다. 손끝 마찰도 같은 값 (MuJoCo 는 큰 쪽을 씀)."""
    geom = model.geom(f"item_{PRODUCT}_geom").id
    body = model.body(f"item_{PRODUCT}").id
    r, h = actual.radius_m, actual.height_m
    model.geom_size[geom, :2] = (r, h / 2)
    model.geom_rbound[geom] = float(np.hypot(r, h / 2))
    model.geom_aabb[geom] = (0, 0, 0, r, r, h / 2)
    model.body_mass[body] = actual.mass_kg
    model.body_inertia[body] = _cylinder_inertia(actual.mass_kg, r, h)
    model.body_ipos[body] = 0
    model.body_iquat[body] = (1, 0, 0, 0)
    for g in (geom, *tip_geoms(model)):
        model.geom_friction[g, 0] = actual.friction


def place_item(model: mujoco.MjModel, data: mujoco.MjData, xy_m, height_m: float) -> None:
    adr = model.joint(f"item_{PRODUCT}_free").qposadr[0]
    data.qpos[adr:adr + 7] = [xy_m[0], xy_m[1], TABLE_Z + height_m / 2, 1, 0, 0, 0]
    data.qvel[model.joint(f"item_{PRODUCT}_free").dofadr[0]:][:6] = 0


def item_pose(model: mujoco.MjModel, data: mujoco.MjData) -> tuple[np.ndarray, float]:
    """물체 중심 위치(m)와 세운 축이 수직에서 기운 각도(도)."""
    body = model.body(f"item_{PRODUCT}").id
    axis_z = data.xmat[body].reshape(3, 3)[:, 2]
    tilt = float(np.degrees(np.arccos(np.clip(abs(axis_z[2]), -1, 1))))
    return data.xpos[body].copy(), tilt


def wrist_force_n(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    adr = model.sensor(WRIST_SENSOR).adr[0]
    return data.sensordata[adr:adr + 3].copy()


def tip_bottom_table(model: mujoco.MjModel, angles: np.ndarray) -> np.ndarray:
    """손가락 각도별 '손끝 가장 낮은 점 z − TCP z' (m). 열수록 손끝이 올라간다."""
    data = mujoco.MjData(model)
    link = model.body("link_6").id
    offsets = []
    for angle in angles:
        set_finger_angle(model, data, angle)
        mujoco.mj_kinematics(model, data)
        tcp_z = (data.xpos[link] + data.xmat[link].reshape(3, 3) @ (0, 0, .206))[2]
        offsets.append(min(_lowest_z(model, data, g) for g in tip_geoms(model)) - tcp_z)
    return np.array(offsets)


def _lowest_z(model, data, geom: int) -> float:
    mesh = model.geom_dataid[geom]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    vertices = model.mesh_vert[start:start + count]
    world = data.geom_xpos[geom] + vertices @ data.geom_xmat[geom].reshape(3, 3).T
    return float(world[:, 2].min())


def tip_geoms(model: mujoco.MjModel) -> list[int]:
    bodies = {model.body(LEFT_TIP_BODY).id, model.body(RIGHT_TIP_BODY).id}
    return [g for g in range(model.ngeom) if model.geom_bodyid[g] in bodies and model.geom_contype[g]]


def hold_static_friction(model: mujoco.MjModel) -> None:
    """기본(pyramidal, impratio 1)은 쥔 채로 2 초에 다이제가 약 3° 미끄러지며 기운다 (12-01 측정).
    elliptic + impratio 10 이면 0.2° 에서 멈춘다. 이 장면에만 적용한다."""
    model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    model.opt.impratio = 10.0


def _cylinder_inertia(mass: float, r: float, h: float) -> tuple[float, float, float]:
    side = mass * (3 * r * r + h * h) / 12
    return side, side, mass * r * r / 2


def _item_spec(row: dict) -> ItemSpec:
    weight_g = float(row.get("weight_g") or DIGESTIVE_MASS_G)
    return ItemSpec(row["length"] / 1000, row["height"] / 1000, weight_g / 1000)


def add_wrist_force_sensor(root: ET.Element) -> None:
    """두산 get_tool_force 대신. link_6 (플랜지) 에 붙여 그리퍼 · 물체 무게와 접촉이 들어온다."""
    wrist = next(b for b in root.iter("body") if b.get("name") == "link_6")
    ET.SubElement(wrist, "site", name="wrist_site", pos="0 0 0", size=".005")
    sensor = root.find("sensor")
    if sensor is None:
        sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "force", name=WRIST_SENSOR, site="wrist_site")
