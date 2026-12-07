#!/usr/bin/env python3
"""RG2 보정: rg2_finger_joint 각도(rad) ↔ 손가락 간격(mm), 손끝 길이(mm).

방법: 그리퍼 각도를 51 단계로 직접 넣고(운동학만) 두 inner_finger 충돌 메시 사이 최단거리(= 패드 간격)와
     가장 낮은 꼭짓점(= 손끝)을 잰다. 블록 방식은 위쪽 링크에 먼저 닿아 폭을 잘못 재므로 쓰지 않음.
검증
  ① 표에서 찾은 "70mm" 각도로 실제 명령 → 정지 후 간격이 70mm 인가 (동역학 · 등식구속 포함)
  ② 패드 높이의 낮은 70mm 블록(XML 로 생성)을 끝까지 쥐기 → 멈춘 각도가 표와 맞는가, 쥐는 힘
결과: assets/rg2_calib.json (선형 보간용 표)

실행: cd rl_stack && env -u PYTHONPATH ~/rl_venv/bin/python -m tools.calib_rg2
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from sim.robot import HOME, RG2_SIGNS, Robot
from sim.scene import TCP_Z, build_scene

OUT = Path(__file__).resolve().parents[1] / "assets/rg2_calib.json"
FINGERS = ("rg2_left_inner_finger", "rg2_right_inner_finger")
N_STEPS = 51
CHECK_MM = 70.0                       # 다이제 지름


def finger_geoms(m):
    return [g for g in range(m.ngeom)
            if m.body(m.geom_bodyid[g]).name in FINGERS and m.geom_contype[g]]


def tip_z(m, d):
    """두 inner_finger 충돌 메시의 가장 낮은 꼭짓점 z (world, m)."""
    zs = []
    for g in finger_geoms(m):
        mid = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
        zs.append((d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
    return min(zs)


def pad_gap(m, d):
    """두 inner_finger 충돌 메시(볼록 껍질) 사이 최단거리 (m). 겹치면 음수."""
    g1, g2 = finger_geoms(m)
    return mujoco.mj_geomDistance(m, d, g1, g2, 0.5, np.zeros(6))


def tip_len(rb, m, d):
    """플랜지 → 손끝 길이 (mm). TCP site = 플랜지 + TCP_Z, 손끝이 TCP 보다 아래면 길어짐."""
    tcp, _ = rb.tcp_pose()
    return 1000 * (TCP_Z + (tcp[2] - tip_z(m, d)))     # 홈 자세에서 TCP z 축 = 아래


def set_grip_kinematic(rb, d, a):
    for adr, s in zip(rb.rg2_qadr, RG2_SIGNS):
        d.qpos[adr] = s * a


def finger_forces(m, d, block):
    """블록과 왼/오른 손가락 사이 법선력 합 (N)."""
    f6, out = np.zeros(6), {"left": 0.0, "right": 0.0}
    for i, c in enumerate(d.contact[:d.ncon]):
        if block in (c.geom1, c.geom2):
            other = c.geom2 if c.geom1 == block else c.geom1
            name = m.body(m.geom_bodyid[other]).name
            if name.startswith("rg2_"):
                mujoco.mj_contactForce(m, d, i, f6)
                out["left" if "left" in name else "right"] += abs(f6[0])
    return out


def manual_tip_len(w):
    """OnRobot 매뉴얼 식 (팀 history): 닫힘 206 기준."""
    h = lambda x: math.sqrt(55 ** 2 - ((min(x, 110.0) - 4.6) / 2) ** 2)
    return 206.0 + h(w) - h(0)


def main():
    xml, _ = build_scene(a_id="P004", b_id=None)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    rb = Robot(m, d)
    rb.reset_pose(HOME)

    # ---- 운동학 스윕 ---------------------------------------------------------
    A, W, L = [], [], []
    for a in np.linspace(rb.rg2_range[0], rb.rg2_range[1], N_STEPS):
        set_grip_kinematic(rb, d, a)
        mujoco.mj_forward(m, d)
        A.append(float(a)); W.append(1000 * pad_gap(m, d)); L.append(tip_len(rb, m, d))
    A, W, L = map(np.array, (A, W, L))
    assert np.all(np.diff(W) < 0), "간격이 각도에 대해 단조감소가 아님 → 보간 불가"

    print(f"{'각도(rad)':>9s} {'간격(mm)':>8s} {'손끝길이(mm)':>12s} {'매뉴얼식(실제)':>14s}")
    for i in range(0, N_STEPS, 5):
        print(f"{A[i]:+9.3f} {W[i]:8.1f} {L[i]:12.1f} {manual_tip_len(max(W[i], 0)):14.1f}")
    # 간격이 줄어드는 방향(W 내림차순) → np.interp 용으로 뒤집음
    w2a = lambda w: float(np.interp(w, W[::-1], A[::-1]))
    a70 = w2a(CHECK_MM)
    l70 = float(np.interp(CHECK_MM, W[::-1], L[::-1]))
    print(f"\n최대 열림: 간격 {W[0]:.1f}mm (실제 RG2 110), 손끝 {L[0]:.1f}mm (실제 166.8)")
    print(f"닫힘     : 간격 {W[-1]:.1f}mm, 손끝 {L[-1]:.1f}mm (실제 206)")
    print(f"{CHECK_MM:.0f}mm   : 각도 {a70:+.3f}, 손끝 {l70:.1f}mm (실제 {manual_tip_len(CHECK_MM):.1f})")

    # ---- 검증 ① 표의 각도로 명령 → 정지 후 간격 -------------------------------
    rb.reset_pose(HOME)
    rb.set_targets(grip=a70)
    rb.step(1.5)
    gap_dyn = 1000 * pad_gap(m, d)
    ok1 = abs(gap_dyn - CHECK_MM) < 1.0
    print(f"\n① 각도 {a70:+.3f} 명령 → 정지 각도 {rb.grip_angle():+.3f}, 간격 {gap_dyn:.2f}mm "
          f"(기대 {CHECK_MM:.0f}) → {'통과' if ok1 else '실패'}")

    # ---- 검증 ② 패드 높이 70mm 블록 쥐기 --------------------------------------
    rb.reset_pose(HOME)
    tcp, _ = rb.tcp_pose()
    pad_z = tcp[2] - (l70 - 1000 * TCP_Z) / 1000 + 0.012     # 손끝에서 12mm 위가 블록 중심
    root = ET.fromstring(xml)
    ET.SubElement(root.find("worldbody"), "geom", name="calib_block", type="box",
                  size=f"{CHECK_MM / 2000} 0.01 0.008", pos=f"{tcp[0]} {tcp[1]} {pad_z}",
                  rgba="1 .5 0 1", friction="0.8 0.02 0.001")
    m2 = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d2 = mujoco.MjData(m2)
    rb2 = Robot(m2, d2)
    rb2.reset_pose(HOME)
    rb2.set_targets(grip=rb2.rg2_range[1])
    rb2.step(1.5)
    f = finger_forces(m2, d2, m2.geom("calib_block").id)
    gap_blk = rb2.grip_width_mm()
    drv = rb2.grip_angle()
    link_dev = max(abs(d2.qpos[adr] - s * drv) for adr, s in zip(rb2.rg2_qadr, RG2_SIGNS))
    # 기준: 파고든 양 < 3mm, 손가락 연결 어긋남 < 0.01rad, 양쪽 모두 접촉
    ok2 = abs(gap_blk - CHECK_MM) < 3.0 and link_dev < 0.01 and f["left"] > 0 and f["right"] > 0
    print(f"② 70mm 블록 끝까지 쥐기 → 실제 간격 {gap_blk:.1f}mm (파고든 양 {CHECK_MM - gap_blk:.1f}mm), "
          f"손가락 연결 어긋남 최대 {link_dev:.3f}rad, 모터 각도 {drv:+.3f} (표 {a70:+.3f})")
    print(f"   쥐는 힘 왼 {f['left']:.1f}N · 오른 {f['right']:.1f}N (실제 RG2 최대 40N) → {'통과' if ok2 else '실패'}")

    OUT.write_text(json.dumps({
        "angle_rad": A.tolist(), "gap_mm": W.tolist(), "tip_len_mm": L.tolist(),
        "open_angle": float(A[0]), "closed_angle": float(A[-1]),
        "note": "calib_rg2.py 운동학 스윕. gap = inner_finger 충돌메시 최단거리, tip_len = 플랜지→손끝. "
                "선형 보간으로 사용 (np.interp, gap 오름차순으로 뒤집어서)"}, indent=1))
    print(f"\n저장: {OUT}  (검증 {int(ok1) + int(ok2)}/2 통과)")


if __name__ == "__main__":
    main()
