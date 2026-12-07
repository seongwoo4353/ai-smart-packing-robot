"""정책 행동 → 안전 제한 → IK → 관절 명령.

행동 (5, 각 −1 ~ 1): [Δx, Δy, Δz, Δyaw, gripper]
  - Δx · Δy · Δz × MAX_DPOS (m), Δyaw × MAX_DYAW (rad), BASE 좌표
  - gripper > 0 → 닫기, ≤ 0 → 열기 (이동과 따로 처리)
  - 손끝은 항상 아래를 봄 (roll · pitch 고정, yaw 만 바뀜)

안전 제한 (순서대로)
  1) 행동을 −1 ~ 1 로 자름
  2) 목표 TCP 를 작업 공간 상자 안으로 자름, yaw 는 시작 방향(reset 시점) ± YAW_LIMIT
     (절대각 ±180° 로 자르면 홈 yaw 가 이미 180° 라 + 쪽으로 못 돎 → 시작 기준으로 바꿈.
      평행 그리퍼는 180° 대칭이라 ±180° 면 어떤 방향의 물건이든 맞출 수 있음)
  3) IK 실패 → 팔 명령 그대로 (움직이지 않음)
  4) 관절 한 스텝 변화량 ≤ 두산 관절 최대속도 × JOINT_VEL_SCALE × dt
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.robot import Robot, down_R
from sim.scene import TABLE_Z

CONTROL_HZ = 15
MAX_DPOS = 0.008                          # m / 스텝 (팀원 ACT 4mm 의 2배)
MAX_DYAW = math.radians(4.0)              # rad / 스텝 (팀원 ACT 2° 의 2배)
WS_LOW = np.array([0.20, -0.35, TABLE_Z + 0.005])     # 작업 공간 (TCP, m)
WS_HIGH = np.array([0.70, 0.30, 0.45])
YAW_LIMIT = math.pi
JOINT_VEL_MAX = np.array([2.618, 2.618, 3.1416, 3.927, 3.927, 3.927])   # m0609.urdf (rad/s)
JOINT_VEL_SCALE = 0.5
MAX_TARGET_LAG = 0.02                     # 목표가 실제 TCP 에서 이만큼(m) 넘게 앞서면 목표를 끌어당김


def tcp_yaw(R) -> float:
    """아래를 보는 TCP 의 yaw = TCP x 축의 BASE 평면 방향."""
    return math.atan2(R[1, 0], R[0, 0])


@dataclass
class StepInfo:
    clipped_ws: bool        # 작업 공간 경계에 걸림
    ik_ok: bool
    joint_limited: bool     # 관절 속도 제한에 걸림
    lag_reset: bool         # 목표가 실제보다 너무 앞서 당겨옴 (막혔을 때)


class TcpController:
    def __init__(self, robot: Robot, ws_low=WS_LOW, ws_high=WS_HIGH):
        self.rb = robot
        self.dt = 1.0 / CONTROL_HZ
        # 작업 공간은 환경마다 다를 수 있음 (envs 에서 매 스텝 바꿔도 됨)
        self.ws_low = np.array(ws_low, dtype=float).copy()
        self.ws_high = np.array(ws_high, dtype=float).copy()
        self.reset()

    def reset(self):
        """현재 로봇 자세를 목표로 삼음 (에피소드 시작마다 호출)."""
        p, R = self.rb.tcp_pose()
        self.target_pos = np.clip(p, self.ws_low, self.ws_high)
        self.target_yaw = tcp_yaw(R)
        self.yaw0 = self.target_yaw        # 회전 제한 기준 (각도를 감지 않고 이어서 셈 → 6번 관절도 연속으로 돎)
        self.q_cmd = self.rb.q()

    def step(self, action, grip_angle=None) -> StepInfo:
        """grip_angle(rad) 를 주면 action[4] 대신 그 각도로 그리퍼 명령 (목표 폭 제어용)."""
        a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        if a.shape != (5,):
            raise ValueError(f"action 은 5개여야 함: {a.shape}")

        # 막혀서 못 따라가면 목표를 실제 위치 쪽으로 당김 (목표만 계속 멀어지는 것 방지)
        p_now, _ = self.rb.tcp_pose()
        lag = self.target_pos - p_now
        lag_reset = bool(np.linalg.norm(lag) > MAX_TARGET_LAG)
        if lag_reset:
            self.target_pos = p_now + lag / np.linalg.norm(lag) * MAX_TARGET_LAG

        raw = self.target_pos + a[:3] * MAX_DPOS
        self.target_pos = np.clip(raw, self.ws_low, self.ws_high)
        clipped = bool(np.any(raw != self.target_pos))
        self.target_yaw = float(np.clip(self.target_yaw + a[3] * MAX_DYAW,
                                        self.yaw0 - YAW_LIMIT, self.yaw0 + YAW_LIMIT))

        q, ok, _, _ = self.rb.ik(self.target_pos, down_R(self.target_yaw), q0=self.q_cmd)
        limited = False
        if ok:
            dq_max = JOINT_VEL_MAX * JOINT_VEL_SCALE * self.dt
            dq = q - self.q_cmd
            limited = bool(np.any(np.abs(dq) > dq_max))
            self.q_cmd = self.q_cmd + np.clip(dq, -dq_max, dq_max)

        if grip_angle is not None:
            grip = grip_angle
        else:
            grip = self.rb.rg2_range[1] if a[4] > 0 else self.rb.rg2_range[0]
        self.rb.set_targets(self.q_cmd, grip)
        self.rb.step(self.dt)
        return StepInfo(clipped, ok, limited, lag_reset)
