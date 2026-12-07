#!/usr/bin/env python3
"""v4 2단계 점검: 6종 물품을 정답 스크립트(규칙)로 잡아 5cm 들고 3초 유지할 수 있는가.

물품마다 N 판, 위치 · 방향 무작위. 정답 스크립트는 "진짜" 중심 · 방향을 씀 (인식 오차 없음 = 가장 쉬운 조건).
여기서 못 잡는 물품은 강화학습으로도 어렵다는 뜻 → 원인부터 봐야 함.
기록: 성공 · 손 안 미끄러짐 · 최대 기울기 · 쥐는 힘 · 손목 힘 변화(들기 전후, ≈ 무게).

실행: cd rl_stack && env -u PYTHONPATH ~/rl_venv/bin/python -m sim.check_products [--n 5] [--viewer]
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import mujoco
import numpy as np

from sim.robot import HOME, Robot, down_R
from sim.scene import (GRASP_PRODUCTS, MESH_ITEMS, TABLE_Z, TCP_Z, build_grasp_scene, load_products, park_all,
                       place_item)
from sim.tcp_controller import tcp_yaw

CALIB = Path(__file__).resolve().parents[1] / "assets/rg2_calib.json"
X_RANGE, Y_RANGE = (0.30, 0.60), (-0.25, 0.05)      # 물품 놓는 범위 (m, BASE)
GRASP_DEPTH = 0.030                                  # 손끝을 윗면에서 30mm 아래
TIP_CLEAR = 0.004                                    # 손끝은 작업대에서 최소 4mm 위
SQUEEZE_MM = 6.0                                     # 목표 폭 = 잡는 높이의 물품 폭 − 6mm
LIFT, HOLD_S = 0.050, 3.0
NAMES = {"P002": "오레오", "P003": "아이셔츄", "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}


class Calib:
    def __init__(self):
        c = json.loads(CALIB.read_text())
        self.gap = np.array(c["gap_mm"])[::-1]
        self.ang = np.array(c["angle_rad"])[::-1]
        self.tip = np.array(c["tip_len_mm"])[::-1]

    def angle(self, w_mm):
        return float(np.interp(w_mm, self.gap, self.ang))

    def tip_len(self, w_mm):
        return float(np.interp(w_mm, self.gap, self.tip)) / 1000


def grasp_width_mm(pid, spec, depth):
    """잡는 높이에서 손가락이 닿는 폭 (mm). 초코픽은 위가 넓은 원뿔대라 깊이에 따라 줄어듦."""
    if pid == "P007":
        top, bottom, h = 65.0, 39.0, spec["height"]
        return top - (top - bottom) * (depth * 1000) / h
    if pid == "P006":
        return 77.9                                   # 육각 면 사이 (메시 실측)
    return float(spec["width"])


def move(rb, pos, yaw, grip, sec, viewer=None):
    """TCP 를 직선으로 옮기며 매 구간 IK (손끝 아래, 방향 yaw). 최대 IK 위치 오차 반환."""
    p0, R0 = rb.tcp_pose()
    y0 = tcp_yaw(R0)
    dyaw = math.atan2(math.sin(yaw - y0), math.cos(yaw - y0))
    n = max(2, int(sec / 0.02))
    q, worst = rb.q(), 0.0
    for k in range(1, n + 1):
        q, ok, pe, _ = rb.ik(p0 + (pos - p0) * k / n, down_R(y0 + dyaw * k / n), q0=q)
        worst = max(worst, pe)
        rb.set_targets(q, grip)
        rb.step(sec / n)
        if viewer is not None:
            viewer.sync()
    return worst


def run_one(m, d, rb, cal, pid, spec, rng, viewer=None):
    h = spec["height"] / 1000
    x, y, yaw = rng.uniform(*X_RANGE), rng.uniform(*Y_RANGE), rng.uniform(-math.pi, math.pi)
    mujoco.mj_resetData(m, d)
    rb.reset_pose(HOME, grip=rb.rg2_range[0])
    park_all(m, d)
    place_item(m, d, pid, x, y, yaw)
    mujoco.mj_forward(m, d)
    rb.step(0.3)
    item = m.body(f"item_{pid}").id
    top = TABLE_Z + h
    depth = min(GRASP_DEPTH, h - TIP_CLEAR)
    w_contact = grasp_width_mm(pid, spec, depth)
    w_target = w_contact - SQUEEZE_MM
    tcp_grasp = top - depth + (cal.tip_len(w_contact) - TCP_Z)    # 닫았을 때 손끝 = 윗면 − depth
    # 손가락 닫히는 축(TCP x) = 물품 폭 방향(물품 y) → TCP yaw = 물품 yaw + 90°. 180° 대칭이라 가까운 쪽 선택
    _, R = rb.tcp_pose()
    cand = yaw + math.pi / 2
    k = round((tcp_yaw(R) - cand) / math.pi)
    tcp_yaw_goal = cand + k * math.pi
    c = d.xpos[item].copy()
    open_a = rb.rg2_range[0]
    move(rb, np.r_[c[:2], top + 0.03 + (cal.tip_len(104) - TCP_Z) + 0.02], tcp_yaw_goal, open_a, 2.0, viewer)
    move(rb, np.r_[c[:2], tcp_grasp], tcp_yaw_goal, open_a, 1.2, viewer)
    f0 = d.sensordata[m.sensor("wrist_force").adr[0]:m.sensor("wrist_force").adr[0] + 3].copy()
    rb.set_targets(grip=cal.angle(w_target))
    rb.step(0.8)
    tcp0, _ = rb.tcp_pose()
    rel0 = d.xpos[item] - tcp0
    z_item0 = d.xpos[item][2]
    move(rb, np.r_[c[:2], tcp_grasp + LIFT], tcp_yaw_goal, cal.angle(w_target), 1.0, viewer)
    ok, slip, tilt_max, forces = True, 0.0, 0.0, []
    t_end = time.time()
    for _ in range(int(HOLD_S / 0.05)):
        rb.step(0.05)
        tcp, _ = rb.tcp_pose()
        slip = max(slip, 1000 * float(np.linalg.norm((d.xpos[item] - tcp) - rel0)))
        tilt = math.degrees(math.acos(np.clip(d.xmat[item].reshape(3, 3)[2, 2], -1, 1)))
        tilt_max = max(tilt_max, tilt)
        lift = d.xpos[item][2] - z_item0
        if lift < 0.040:
            ok = False
        forces.append(rb.grip_width_mm())
        if viewer is not None:
            viewer.sync()
    f1 = d.sensordata[m.sensor("wrist_force").adr[0]:m.sensor("wrist_force").adr[0] + 3].copy()
    return dict(ok=ok, slip=slip, tilt=tilt_max, width=float(np.mean(forces)), target=w_target,
                contact=w_contact, depth=depth * 1000, dF=float(np.linalg.norm(f1 - f0)),
                weight_N=float(m.body_mass[item] * 9.81), lift_mm=1000 * (d.xpos[item][2] - z_item0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--viewer", action="store_true")
    args = ap.parse_args()
    xml, specs = build_grasp_scene()
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    rb = Robot(m, d)
    cal = Calib()
    rng = np.random.default_rng(args.seed)
    viewer = None
    if args.viewer:
        from mujoco import viewer as mjv
        viewer = mjv.launch_passive(m, d)
    print(f"{'물품':6s} {'성공':>5s} {'잡는깊이':>7s} {'닿는폭→목표폭':>13s} {'실제폭':>6s} {'미끄러짐(최대)':>12s} "
          f"{'기울기(최대)':>10s} {'들린높이':>7s} {'손목힘변화/무게':>14s}")
    for pid in GRASP_PRODUCTS:
        rs = [run_one(m, d, rb, cal, pid, specs[pid], rng, viewer) for _ in range(args.n)]
        r0 = rs[0]
        print(f"{NAMES[pid]:6s} {sum(r['ok'] for r in rs):2d}/{args.n:<2d} {r0['depth']:6.1f}mm "
              f"{r0['contact']:5.1f}→{r0['target']:5.1f}mm {np.mean([r['width'] for r in rs]):6.1f} "
              f"{np.mean([r['slip'] for r in rs]):5.1f} ({max(r['slip'] for r in rs):4.1f})mm "
              f"{np.mean([r['tilt'] for r in rs]):5.1f} ({max(r['tilt'] for r in rs):4.1f})° "
              f"{np.mean([r['lift_mm'] for r in rs]):6.1f}mm "
              f"{np.mean([r['dF'] for r in rs]):5.2f}/{r0['weight_N']:.2f}N")
    if viewer is not None:
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.05)


if __name__ == "__main__":
    main()
