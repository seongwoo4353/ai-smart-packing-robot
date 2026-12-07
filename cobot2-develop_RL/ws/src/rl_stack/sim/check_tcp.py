#!/usr/bin/env python3
"""3단계 점검: TcpController 가 행동대로 · 제한대로 움직이는가.

실행: cd rl_stack && env -u PYTHONPATH ~/rl_venv/bin/python -m sim.check_tcp
"""
from __future__ import annotations

import math
import time

import mujoco
import numpy as np

from sim.robot import HOME, Robot
from sim.scene import TABLE_Z, build_scene
from sim.tcp_controller import MAX_DPOS, MAX_DYAW, WS_HIGH, WS_LOW, TcpController, tcp_yaw


def fresh():
    xml, _ = build_scene()
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    rb = Robot(m, d)
    rb.reset_pose(HOME)
    rb.step(0.3)
    ctl = TcpController(rb)
    return m, d, rb, ctl


def run(ctl, action, n):
    infos = [ctl.step(action) for _ in range(n)]
    ctl.rb.step(0.5)                     # 마지막 명령까지 따라가도록 잠시 대기
    return infos


def table_contacts(m, d):
    """작업대와 로봇(rg2 · link) 사이 접촉 수."""
    bench = m.geom("workbench").id
    n = 0
    for c in d.contact[:d.ncon]:
        if bench in (c.geom1, c.geom2):
            other = c.geom2 if c.geom1 == bench else c.geom1
            name = m.body(m.geom_bodyid[other]).name
            if name.startswith(("rg2", "link")):
                n += 1
    return n


def main():
    results = []

    # ① +x 10 스텝 → 80mm
    m, d, rb, ctl = fresh()
    p0, _ = rb.tcp_pose()
    run(ctl, [1, 0, 0, 0, -1], 10)
    p1, _ = rb.tcp_pose()
    dx = 1000 * (p1 - p0)
    ok = abs(dx[0] - 10 * MAX_DPOS * 1000) < 2 and np.all(np.abs(dx[1:]) < 2)
    results.append(ok)
    print(f"① +x 10스텝: 이동 {np.round(dx, 2)} mm (기대 [80, 0, 0]) → {'통과' if ok else '실패'}")

    # ② 계속 −z → 작업대 위 5mm 에서 멈춤
    infos = run(ctl, [0, 0, -1, 0, -1], 40)
    p2, _ = rb.tcp_pose()
    ok = abs(p2[2] - WS_LOW[2]) < 0.002 and any(i.clipped_ws for i in infos) and table_contacts(m, d) == 0
    results.append(ok)
    print(f"② −z 40스텝: TCP z {1000*p2[2]:.1f}mm (하한 {1000*WS_LOW[2]:.1f}), 작업대 접촉 {table_contacts(m, d)} "
          f"→ {'통과' if ok else '실패'}")

    # ③ yaw ±10 스텝 → ±40° (홈 yaw 가 180° 근처라 ±180° 를 넘나듦 → 차이는 −180~180 으로 감싸서 계산)
    wrap = lambda deg: (deg + 180.0) % 360.0 - 180.0
    for sign in (+1, -1):
        m, d, rb, ctl = fresh()
        _, R0 = rb.tcp_pose()
        run(ctl, [0, 0, 0, sign, -1], 10)
        p3, R3 = rb.tcp_pose()
        dyaw = wrap(math.degrees(tcp_yaw(R3) - tcp_yaw(R0)))
        tilt = math.degrees(math.acos(np.clip(-R3[2, 2], -1, 1)))
        ok = abs(dyaw - sign * 10 * math.degrees(MAX_DYAW)) < 0.5 and tilt < 0.5
        results.append(ok)
        print(f"③ yaw {sign:+d} × 10스텝: 회전 {dyaw:+.2f}° (기대 {sign*40:+d}), 기울기 {tilt:.2f}°, "
              f"6번 관절 {math.degrees(rb.q()[5]):+.1f}° → {'통과' if ok else '실패'}")

    # ③-2 같은 방향으로 계속 돌리면 시작 ±180° 에서 멈추나 (50스텝 = 200° 명령)
    m, d, rb, ctl = fresh()
    _, R0 = rb.tcp_pose()
    run(ctl, [0, 0, 0, 1, -1], 50)
    _, R3 = rb.tcp_pose()
    total = math.degrees(ctl.target_yaw - ctl.yaw0)
    ok = abs(total - 180.0) < 0.5 and abs(abs(wrap(math.degrees(tcp_yaw(R3) - tcp_yaw(R0)))) - 180.0) < 1.0
    results.append(ok)
    print(f"③-2 yaw +50스텝(200° 명령): 목표 회전 {total:.1f}° (상한 180), 6번 관절 {math.degrees(rb.q()[5]):+.1f}° "
          f"→ {'통과' if ok else '실패'}")

    # ④ +y 계속 → 작업 공간 경계에서 멈춤
    m, d, rb, ctl = fresh()
    infos = run(ctl, [0, 1, 0, 0, -1], 100)
    p4, _ = rb.tcp_pose()
    ok = abs(p4[1] - WS_HIGH[1]) < 0.002
    results.append(ok)
    print(f"④ +y 100스텝: TCP y {1000*p4[1]:.1f}mm (상한 {1000*WS_HIGH[1]:.0f}), IK 실패 "
          f"{sum(not i.ik_ok for i in infos)}회, 관절속도 제한 {sum(i.joint_limited for i in infos)}회 "
          f"→ {'통과' if ok else '실패'}")

    # ⑤ 그리퍼
    m, d, rb, ctl = fresh()
    run(ctl, [0, 0, 0, 0, 1], 15)
    closed = rb.grip_angle()
    run(ctl, [0, 0, 0, 0, -1], 15)
    opened = rb.grip_angle()
    ok = closed > 0.5 and opened < -0.5
    results.append(ok)
    print(f"⑤ 그리퍼: 닫힘 각 {closed:+.3f}, 열림 각 {opened:+.3f} rad → {'통과' if ok else '실패'}")

    # ⑥ 무작위 300 스텝
    m, d, rb, ctl = fresh()
    rng = np.random.default_rng(0)
    t = time.time()
    infos, out_ws, bench_hits = [], 0, 0
    for _ in range(300):
        infos.append(ctl.step(rng.uniform(-1, 1, 5)))
        p, _ = rb.tcp_pose()
        out_ws += int(np.any(p < WS_LOW - 0.005) or np.any(p > WS_HIGH + 0.005))
        bench_hits += int(table_contacts(m, d) > 0)
    el = time.time() - t
    ok = out_ws == 0 and bench_hits == 0 and np.all(np.isfinite(d.qpos))
    results.append(ok)
    print(f"⑥ 무작위 300스텝: 작업공간 이탈 {out_ws}, 작업대 충돌 스텝 {bench_hits}, IK 실패 "
          f"{sum(not i.ik_ok for i in infos)}, 관절속도 제한 {sum(i.joint_limited for i in infos)}, "
          f"목표 당김 {sum(i.lag_reset for i in infos)}  → {'통과' if ok else '실패'}")
    print(f"   속도: {300/el:.0f} 스텝/s (= 실시간 {300/15/el:.1f}배, 1코어)")
    print(f"\n결과: {sum(results)}/{len(results)} 통과")


if __name__ == "__main__":
    main()
