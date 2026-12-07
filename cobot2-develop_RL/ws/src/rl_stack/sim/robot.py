"""M0609 + RG2 조작 헬퍼: TCP 읽기, 감쇠 최소제곱 IK, 관절 · 그리퍼 목표, 스텝.

TCP 자세 표현: 위치 m (BASE), 회전행렬 R (열 = TCP x · y · z 축). Doosan posx 의 ZYZ(A,B,C) 는 zyz_to_R 로 변환.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

HOME = np.deg2rad([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
ARM_JOINTS = [f"joint_{i}" for i in range(1, 7)]
RG2_JOINTS = ("rg2_finger_joint", "rg2_left_inner_knuckle_joint", "rg2_left_inner_finger_joint",
              "rg2_right_outer_knuckle_joint", "rg2_right_inner_knuckle_joint",
              "rg2_right_inner_finger_joint")
RG2_SIGNS = (1, -1, 1, -1, -1, 1)          # robot.xml equality polycoef 와 같음


def zyz_to_R(a, b, c):
    """Doosan posx 자세 (A, B, C) rad → 회전행렬 = Rz(A) Ry(B) Rz(C)."""
    def rz(t): return np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
    def ry(t): return np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    return rz(a) @ ry(b) @ rz(c)


def down_R(yaw):
    """TCP z 가 아래(−Z)를 보고, TCP x 가 BASE 평면에서 yaw 방향인 자세."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]])


class Robot:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.m, self.d = model, data
        self._d_ik = mujoco.MjData(model)               # IK 계산용 (본 시뮬레이션 상태를 건드리지 않음)
        jid = [model.joint(n).id for n in ARM_JOINTS]
        self.qadr = model.jnt_qposadr[jid].copy()
        self.vadr = model.jnt_dofadr[jid].copy()
        self.qlim = model.jnt_range[jid].copy()
        self.act_arm = np.array([model.actuator(f"arm_{i}").id for i in range(1, 7)])
        self.act_rg2 = model.actuator("rg2").id
        self.rg2_range = model.jnt_range[model.joint("rg2_finger_joint").id].copy()   # [열림, 닫힘]
        self.rg2_qadr = [model.joint(n).qposadr[0] for n in RG2_JOINTS]
        self.tcp = model.site("tcp").id
        # 손가락 패드(inner_finger 충돌 메시) — 실제 간격 측정용
        self.pad_geoms = [g for g in range(model.ngeom) if model.geom_contype[g] and model.body(
            model.geom_bodyid[g]).name in ("rg2_left_inner_finger", "rg2_right_inner_finger")]

    # ---- 상태 -------------------------------------------------------------
    def q(self):
        return self.d.qpos[self.qadr].copy()

    def tcp_pose(self, d=None):
        d = d or self.d
        return d.site_xpos[self.tcp].copy(), d.site_xmat[self.tcp].reshape(3, 3).copy()

    def grip_angle(self):
        """모터(구동) 관절 각도. 물건을 쥐면 실제 손가락 간격과 어긋날 수 있음 → grip_width_mm 사용."""
        return float(self.d.qpos[self.rg2_qadr[0]])

    def grip_width_mm(self):
        """두 손가락 패드 사이 실제 간격 (mm). 패드는 손끝~30mm 높이까지 평면 (calib 진단으로 확인)."""
        g1, g2 = self.pad_geoms
        return 1000.0 * mujoco.mj_geomDistance(self.m, self.d, g1, g2, 0.5, np.zeros(6))

    # ---- 초기화 ------------------------------------------------------------
    def reset_pose(self, q=HOME, grip=None):
        grip = self.rg2_range[0] if grip is None else grip
        self.d.qpos[self.qadr] = q
        self.d.qvel[self.vadr] = 0
        self.d.ctrl[self.act_arm] = q
        for adr, s in zip(self.rg2_qadr, RG2_SIGNS):
            self.d.qpos[adr] = s * grip
        self.d.ctrl[self.act_rg2] = grip
        mujoco.mj_forward(self.m, self.d)

    # ---- IK ---------------------------------------------------------------
    def ik(self, pos, R, q0=None, iters=100, tol=1e-6, damping=1e-4):
        """감쇠 최소제곱 IK. 반환 (q, 성공여부, 위치오차 m, 회전오차 rad). 관절 제한으로 자름."""
        d = self._d_ik
        d.qpos[:] = self.d.qpos
        q = (self.q() if q0 is None else np.asarray(q0, float)).copy()
        jp, jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))
        for _ in range(iters):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(self.m, d)
            mujoco.mj_comPos(self.m, d)
            p, Rc = self.tcp_pose(d)
            Re = R @ Rc.T
            e = np.r_[pos - p, 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])]
            if np.linalg.norm(e) < tol:
                break
            mujoco.mj_jacSite(self.m, d, jp, jr, self.tcp)
            J = np.r_[jp, jr][:, self.vadr]
            q = np.clip(q + J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e), *self.qlim.T)
        pe, re = float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))
        return q, (pe < 1e-4 and re < 1e-3), pe, re

    # ---- 명령 · 진행 --------------------------------------------------------
    def set_targets(self, q=None, grip=None):
        if q is not None:
            self.d.ctrl[self.act_arm] = np.clip(q, *self.qlim.T)
        if grip is not None:
            self.d.ctrl[self.act_rg2] = float(np.clip(grip, *self.rg2_range))

    def step(self, seconds):
        for _ in range(max(1, round(seconds / self.m.opt.timestep))):
            mujoco.mj_step(self.m, self.d)
