"""B 스위치: 원인 감시로 폐루프 세기 정하기 (설계 4.6).

  사람  h_t = 1[ |{u ∈ 띠 − 로봇 마스크 : |I_t(u) − I_bg(u)| > θ_h}| / |띠 − 로봇 마스크| > f_min ]   (고정 C270)
        (평균이 아니라 '바뀐 픽셀 비율': 팔 하나가 좁게 들어와도 넓은 띠 평균에 묻히지 않게)
  로봇  c   = 1[ 손가락이 내려갈 자리 ⊕ 여유  ∩  이웃 물건 ≠ ∅ ]          (위에서 본 사각형 겹침)
  위험도 ρ_t = max(h_t, c, 최근 hold_s 안에 사건)
  모드  OPEN (ρ = 0, 구간 끝에서만 잔차) / CLOSED (ρ = 1 또는 커밋 구간, closed_hz) / FIXED (스위치 끔, fixed_hz)
손가락은 물건 W 축(짧은 변)으로 쥔다고 본다 (지금 상자형 과자 기준, 계획의 grip 축을 받으면 바꾼다).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .scene import Obj


def rects_overlap(a: np.ndarray, b: np.ndarray) -> bool:
    """볼록 사각형 두 개 (4, 2) 가 겹치는지: 분리축 검사."""
    for poly in (a, b):
        for i in range(4):
            edge = poly[(i + 1) % 4] - poly[i]
            axis = np.array([-edge[1], edge[0]])
            pa, pb = a @ axis, b @ axis
            if pa.max() <= pb.min() or pb.max() <= pa.min():
                return False
    return True


def finger_footprints(target: Obj, open_width_mm: float, finger_w_mm: float = 20.0,
                      finger_t_mm: float = 10.0, margin_mm: float = 0.0) -> list[np.ndarray]:
    """쥐기 직전 벌린 손가락 두 개가 작업대에서 차지하는 사각형 (BASE xy)."""
    c, s = np.cos(target.yaw), np.sin(target.yaw)
    rot = np.array([[c, -s], [s, c]])
    off = open_width_mm / 2 + finger_t_mm / 2
    hx, hy = finger_w_mm / 2 + margin_mm, finger_t_mm / 2 + margin_mm
    local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
    out = []
    for sign in (1.0, -1.0):
        center = rot @ np.array([0.0, sign * off]) + (target.x, target.y)
        out.append(local @ rot.T + center)
    return out


def sweep_hits(target: Obj, neighbours: list[Obj], open_width_mm: float, margin_mm: float = 5.0,
               finger_w_mm: float = 20.0, finger_t_mm: float = 10.0) -> bool:
    """손가락이 내려가며 쓸 자리가 이웃 물건과 겹치는지 (겹치면 건드릴 위험 → CLOSED)."""
    feet = finger_footprints(target, open_width_mm, finger_w_mm, finger_t_mm, margin_mm)
    return any(rects_overlap(f, n.corners_xy()) for f in feet for n in neighbours if n.id != target.id)


def human_presence(frame: np.ndarray, background: np.ndarray, band: np.ndarray, robot_mask: np.ndarray,
                   theta: float, min_frac: float = 0.005) -> tuple[bool, float]:
    """테두리 띠(로봇이 가린 픽셀 제외)에서 θ 넘게 바뀐 픽셀 비율. 반환 (사람 있음, 비율)."""
    m = band & ~robot_mask
    if not m.any():
        return False, 0.0
    frac = float(np.mean(np.abs(frame[m].astype(float) - background[m].astype(float)) > theta))
    return frac > min_frac, frac


def update_background(background: np.ndarray, frame: np.ndarray, robot_mask: np.ndarray, alpha: float,
                      freeze: bool) -> np.ndarray:
    """로봇 마스크 밖만 천천히 갱신, 사람이 보이는 동안(freeze)은 멈춤."""
    if freeze:
        return background
    out = background.astype(float).copy()
    m = ~robot_mask
    out[m] = (1 - alpha) * out[m] + alpha * frame[m]
    return out


@dataclass(frozen=True)
class GateConfig:
    enabled: bool = True
    closed_hz: float = 15.0
    fixed_hz: float = 10.0
    hold_s: float = 2.0


@dataclass(frozen=True)
class GateState:
    mode: str               # OPEN · CLOSED · FIXED
    rate_hz: float | None   # OPEN 은 None (구간 끝에서만 1번)
    reason: str = ""


class Gate:
    def __init__(self, cfg: GateConfig):
        self.cfg = cfg
        self._last_risk_t = -np.inf

    def update(self, t: float, human: bool, contact: bool, event: bool, in_commit: bool = False) -> GateState:
        if not self.cfg.enabled:
            return GateState("FIXED", self.cfg.fixed_hz, "스위치 끔")
        reasons = [n for n, v in (("사람", human), ("접촉 위험", contact), ("사건", event)) if v]
        if reasons:
            self._last_risk_t = t
        if in_commit:
            return GateState("CLOSED", self.cfg.closed_hz, "커밋 구간")
        if reasons:
            return GateState("CLOSED", self.cfg.closed_hz, " · ".join(reasons))
        if t - self._last_risk_t < self.cfg.hold_s:
            return GateState("CLOSED", self.cfg.closed_hz, "유지")
        return GateState("OPEN", None, "")
