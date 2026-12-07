"""속도 벡터 다듬기: 스킬 실행기가 낸 TCP 속도 (vx, vy, vz mm/s, wz rad/s) → 로봇으로 보내기 직전.

스킬 실행기(skills.py)가 이미 하는 것: 목표까지 오차 벡터 → 방향 û, 구간 속도 v_seg, 끝 감속 √(2 a d),
  방향 회전 한도 ω_max, 도달 허용오차 arrive, 목표 추적(매 틱 트랙 위치 = 목표 보정), 속도 비율 scale(게이트).
여기서 더하는 것 (설계 5장 '속도 · 가속도 제한', 사용자 요구 2026-12-01):
  - 변화율 제한: 매 틱 |Δv| ≤ a · dt. 게이트가 1.0 → 0.3 → 0 으로 바뀌어도 속도가 튀지 않음
  - 정지 감속: 동작이 멈췄는데(정지 · 일시 정지 · 새 계획 전) 실행기가 더 이상 속도를 안 낼 때도 0 까지 a_stop 으로 줄여
    0 을 실제로 보냄. (전에는 마지막 속도가 그대로 남았음 — 가상 로봇은 그 속도로 계속 움직였다. 실물은 speedl time 만큼)
  - 즉시 정지(halt): 안전 정지는 감속 없이 바로 0 (실물은 SpeedlGuard.stop 이 따로, 더 먼저 한다)
  - 속도 크기 상한 v_max (실물은 SpeedlGuard 가 한 번 더, 작업공간 상자도 거기서)
단위 · 좌표: BASE mm · mm/s · rad/s. 실물 speedl 6 축 변환(deg/s) · 가속도 인자는 ros/robot_io.SpeedlGuard 에서.

수치는 전부 코드 기본값이고 팀 확정 · 실측 값이 아니다 (7장 '주기 · 속도 기준').
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ShaperConfig:
    a_lin: float = 300.0        # mm/s² 보통 가감속 (skills.SkillConfig.a_max 와 같은 값) [미정]
    a_stop: float = 600.0       # mm/s² 정지 감속 (일시 정지 · 모드 정지) [미정 · 실측 필요]
    a_rot: float = math.radians(180.0)   # rad/s² 손목 회전 변화율 [미정]
    v_max: float = 250.0        # mm/s 직선 속도 상한 (GuardConfig.v_max 와 같음) [미정]
    w_max: float = math.radians(60.0)    # rad/s 손목 회전 상한 (GuardConfig.w_max_deg 와 같음)
    zero_eps: float = 0.5       # mm/s 이하면 멈춘 것으로 봄


class VelocityShaper:
    def __init__(self, cfg: ShaperConfig = ShaperConfig()):
        self.cfg = cfg
        self.v = np.zeros(4)                 # 마지막으로 보낸 속도

    def shape(self, want, dt: float, stopping: bool = False) -> np.ndarray:
        c = self.cfg
        w = np.asarray(want, float).copy()
        n = float(np.linalg.norm(w[:3]))
        if n > c.v_max:
            w[:3] *= c.v_max / n
        w[3] = max(-c.w_max, min(c.w_max, w[3]))
        a = c.a_stop if (stopping or float(np.linalg.norm(w[:3])) < float(np.linalg.norm(self.v[:3]))) else c.a_lin
        d = w[:3] - self.v[:3]
        dn = float(np.linalg.norm(d))
        lim = a * max(dt, 0.0)
        if dn > lim > 0:
            d *= lim / dn
        dw = max(-c.a_rot * dt, min(c.a_rot * dt, w[3] - self.v[3]))
        self.v = np.r_[self.v[:3] + d, self.v[3] + dw]
        if float(np.linalg.norm(self.v[:3])) < c.zero_eps and float(np.linalg.norm(w[:3])) < c.zero_eps:
            self.v[:3] = 0.0
        if abs(self.v[3]) < 1e-3 and abs(w[3]) < 1e-3:
            self.v[3] = 0.0
        return self.v.copy()

    def halt(self) -> np.ndarray:
        self.v = np.zeros(4)
        return self.v.copy()

    @property
    def moving(self) -> bool:
        return bool(np.any(self.v != 0.0))


class ShapedRobot:
    """skills.Robot 을 감싸 speedl 만 다듬는다 (나머지는 그대로). SkillExecutor 는 이걸 로봇으로 쓴다."""

    def __init__(self, robot, shaper: VelocityShaper | None = None):
        self.r = robot
        self.shaper = shaper or VelocityShaper()
        self.dt = 0.02
        self.stopping = False

    def __getattr__(self, name):
        return getattr(self.r, name)

    def speedl(self, v, t: float) -> None:
        self.r.speedl(self.shaper.shape(v, self.dt, self.stopping), t)

    def coast_to_zero(self, dt: float, t: float) -> bool:
        """실행기가 속도를 안 낼 때: 0 쪽으로 감속한 값을 보냄. 멈췄으면 True."""
        if not self.shaper.moving:
            return True
        self.r.speedl(self.shaper.shape(np.zeros(4), dt, stopping=True), t)
        return not self.shaper.moving

    def halt(self, t: float) -> None:
        self.r.speedl(self.shaper.halt(), t)
