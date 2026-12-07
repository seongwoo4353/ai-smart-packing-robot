"""벡터 이동 · 커밋 (설계 4.5).

  e = p_g − p,  d = aᵀe (남은 접근 거리),  e⊥ = e − d a
  v_cmd = min(v_max, √(2 a_max (d − d_stop))) a  +  1[d > d_c] sat_{v⊥}(K⊥ e⊥)
  d_c = z_min − ℓ_cam + m_c   (손목 카메라가 목표를 못 보게 되는 거리)
  커밋 들어갈 때 ‖e⊥‖ > ε⊥ 이면 HOLD (접근 축 정지 + 옆 보정 계속, 오래 걸리면 상위가 사다리로).
  커밋 뒤에는 옆 방향 고정, 접근 축으로만.

출력 v_cmd 는 1차 구현에서 짧은 amovel 구간 목표로, 2차에서 speedl 속도로 그대로 쓴다 (실물 지연은 확인 필요).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def commit_distance(z_min_mm: float, l_cam_mm: float, margin_mm: float) -> float:
    return float(z_min_mm - l_cam_mm + margin_mm)


@dataclass(frozen=True)
class ApproachConfig:
    v_max: float = 100.0        # mm/s 접근 축 최대
    a_max: float = 400.0        # mm/s² 감속
    d_stop: float = 0.0         # 이 거리에서 속도 0 이 되게 (접촉 하강은 lower_until_contact 가 이어받음)
    d_commit: float = 40.0      # 커밋 거리 d_c
    k_perp: float = 4.0         # 1/s 옆 보정 이득
    v_perp_max: float = 40.0    # mm/s 옆 보정 최대
    eps_perp: float = 3.0       # mm 커밋 허용 옆 오차
    arrive_tol: float = 0.5     # mm
    v_min: float = 3.0          # mm/s 마지막에 멈춰 버리지 않게


@dataclass(frozen=True)
class Command:
    v: np.ndarray
    phase: str      # APPROACH · COMMIT · HOLD · ARRIVED
    d: float
    e_perp: float


def _sat(v: np.ndarray, vmax: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v if n <= vmax or n == 0 else v * (vmax / n)


class ApproachController:
    def __init__(self, cfg: ApproachConfig):
        self.cfg = cfg
        self.committed = False

    def reset(self) -> None:
        self.committed = False

    def step(self, p, p_g, axis) -> Command:
        c = self.cfg
        a = np.asarray(axis, float)
        a = a / np.linalg.norm(a)
        e = np.asarray(p_g, float) - np.asarray(p, float)
        d = float(a @ e)
        e_perp = e - d * a
        n_perp = float(np.linalg.norm(e_perp))
        zero = np.zeros(3)
        if d <= c.arrive_tol:
            return Command(zero, "ARRIVED", d, n_perp)
        if not self.committed and d <= c.d_commit:
            if n_perp > c.eps_perp:      # 접근 축은 멈추고 옆 보정만 → 오차가 ε⊥ 안으로 들어오면 커밋
                return Command(_sat(c.k_perp * e_perp, c.v_perp_max), "HOLD", d, n_perp)
            self.committed = True
        speed = min(c.v_max, max(c.v_min, float(np.sqrt(2.0 * c.a_max * max(d - c.d_stop, 0.0)))))
        v = speed * a
        if not self.committed:
            v = v + _sat(c.k_perp * e_perp, c.v_perp_max)
            return Command(v, "APPROACH", d, n_perp)
        return Command(v, "COMMIT", d, n_perp)
