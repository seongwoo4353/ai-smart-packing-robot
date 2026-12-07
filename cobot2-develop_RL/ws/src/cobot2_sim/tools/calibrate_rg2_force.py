"""시뮬 RG2 의 설정 힘(N) 과 실제 손끝 접촉력(N) 을 비교한다.

고정된 다이제(P004, 원기둥) 를 홈 자세 손끝 사이에 두고, 설정 힘마다 닫은 뒤
왼손끝-원기둥 접촉의 법선 힘 합을 잰다. 결과의 비율로 RG2Params.torque_per_newton 을 고친다.

실행 (저장소 최상위):
  PYTHONPATH=ws/src/cobot2_sim ~/cobot2_sim_venv/bin/python \
    ws/src/cobot2_sim/tools/calibrate_rg2_force.py --forces 5 10 20 40
"""

from __future__ import annotations

import argparse
from dataclasses import replace
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from cobot2_sim.environment import HOME, scene_xml, step_arm_servo
from cobot2_sim.rg2_sim import LEFT_TIP_BODY, RIGHT_TIP_BODY, RG2Params, SimRG2, set_finger_angle

PRODUCT = "P004"
GRIP_DEPTH_M = 0.030          # 원기둥 윗면에서 손끝 접촉점까지 [RL 설계의 중간값 근처]
CONTACT_BELOW_TCP_M = 0.005   # 폭 70 mm 일 때 접촉점이 TCP 보다 약 5 mm 아래 (probe 측정)
CLOSE_SECONDS = 1.5
CONTROL_DT = 0.01


def fixed_cylinder_model() -> mujoco.MjModel:
    """다이제를 움직이지 않게 고정하고 홈 자세 손끝 사이에 놓은 모델."""
    tcp = _home_tcp(mujoco.MjModel.from_xml_string(scene_xml((PRODUCT,))[0]))
    xml, products, _ = scene_xml((PRODUCT,))
    root = ET.fromstring(xml)
    body = next(b for b in root.iter("body") if b.get("name") == f"item_{PRODUCT}")
    body.remove(body.find("freejoint"))
    height = products[PRODUCT]["height"] / 1000.0
    top = tcp[2] - CONTACT_BELOW_TCP_M + GRIP_DEPTH_M
    body.set("pos", f"{tcp[0]:.6f} {tcp[1]:.6f} {top - height / 2:.6f}")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def measure(model: mujoco.MjModel, force_n: float, width_mm: float,
            params: RG2Params) -> dict:
    data = _home_data(model)
    gripper = SimRG2(model, data, params)
    _open_fully(model, data, gripper)
    gripper.command(width_mm, force_n)
    _run(model, data, gripper, CLOSE_SECONDS)
    return {"set_n": force_n, "contact_n": _tip_contact_force(model, data),
            "width_mm": gripper.width_mm(), "gripped": gripper.gripped()}


def _home_tcp(model: mujoco.MjModel) -> np.ndarray:
    data = _home_data(model)
    link = model.body("link_6").id
    return data.xpos[link] + data.xmat[link].reshape(3, 3) @ np.array([0, 0, .206])


def _home_data(model: mujoco.MjModel) -> mujoco.MjData:
    data = mujoco.MjData(model)
    arm = [model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
    data.qpos[arm] = HOME
    data.ctrl[:6] = HOME
    mujoco.mj_forward(model, data)
    return data


def _open_fully(model, data, gripper: SimRG2) -> None:
    open_angle = gripper.angle_for_width(gripper.max_width_mm)
    set_finger_angle(model, data, open_angle)
    data.ctrl[model.actuator("rg2").id] = gripper.advance(0.0)
    mujoco.mj_forward(model, data)


def _run(model, data, gripper: SimRG2, seconds: float) -> None:
    arm_dofs = [model.joint(f"joint_{i}").dofadr[0] for i in range(1, 7)]
    steps = round(CONTROL_DT / model.opt.timestep)
    actuator = model.actuator("rg2").id
    for _ in range(round(seconds / CONTROL_DT)):
        data.ctrl[actuator] = gripper.advance(CONTROL_DT)
        step_arm_servo(model, data, arm_dofs, steps)


def _tip_contact_force(model, data) -> float:
    """두 손끝이 원기둥을 쥐는 방향(world x) 힘의 평균."""
    item = model.body(f"item_{PRODUCT}").id
    squeeze = [_squeeze_x(model, data, model.body(tip).id, item) for tip in (LEFT_TIP_BODY, RIGHT_TIP_BODY)]
    return float(np.mean(squeeze))


def _squeeze_x(model, data, tip: int, item: int) -> float:
    total, wrench = 0.0, np.zeros(6)
    for i in range(data.ncon):
        contact = data.contact[i]
        if {model.geom_bodyid[contact.geom1], model.geom_bodyid[contact.geom2]} == {tip, item}:
            mujoco.mj_contactForce(model, data, i, wrench)
            world = contact.frame.reshape(3, 3).T @ wrench[:3]
            total += abs(world[0])
    return total


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--forces", type=float, nargs="+", default=[3, 5, 10, 20, 40])
    parser.add_argument("--width-mm", type=float, default=64.0, help="목표 폭 (다이제 70 - 6)")
    parser.add_argument("--raw", action="store_true", help="보정 없이(토크 = 힘 × 0.055) 측정")
    args = parser.parse_args()
    params = replace(RG2Params(), torque_per_newton=.055, torque_offset_nm=0) if args.raw else RG2Params()
    model = fixed_cylinder_model()
    rows = [measure(model, f, args.width_mm, params) for f in args.forces]
    for row in rows:
        print(f"설정 {row['set_n']:5.1f} N  접촉 {row['contact_n']:6.2f} N  "
              f"오차 {100 * (row['contact_n'] / row['set_n'] - 1):+5.1f} %  "
              f"폭 {row['width_mm']:5.1f} mm  잡힘 {row['gripped']}")
    if len(rows) >= 2:
        print(_suggest(params, rows))


def _suggest(params: RG2Params, rows: list[dict]) -> str:
    """접촉 = a × 토크 + b 직선 맞춤으로 접촉 = 설정 이 되는 계수를 제안한다."""
    torque = [max(r["set_n"] * params.torque_per_newton - params.torque_offset_nm, 0) for r in rows]
    a, b = np.polyfit(torque, [r["contact_n"] for r in rows], 1)
    return f"제안: torque_per_newton {1 / a:.4f}, torque_offset_nm {b / a:.4f}"


if __name__ == "__main__":
    main()
