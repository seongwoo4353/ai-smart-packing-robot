"""관측 주기 전환: 검출(YOLO)을 평소에는 드물게, 위험 구간만 자주 돌린다 (발표 34쪽 · pack_core world/gate.py 를 실물에).

가상(pack_core · pack_sim)의 B 스위치는 OPEN 일 때 '구간 끝에 1번'만 본다. 실물에서는 그대로 못 씀:
감시(judge)가 stale_s(0.5 s)보다 오래된 장면을 '관측 공백'으로 보고 멈추기 때문 → 실물 OPEN 은 open_hz(4 Hz)로 낮춤.

  OPEN    EXECUTE 단계 · 목표에서 멂 · 판정 정상 · 최근 hold_s 안 위험 없음      → open_hz
  CLOSED  집기 · 놓기 직전(목표까지 near_mm 안, 카메라 못 보는 구간) · 판정이 CONTINUE 아님
          · EXECUTE 아닌 단계(확인 · 인지 · 상자 확인 · 다시 보기 …) · 위험 뒤 hold_s 유지   → closed_hz
  FIXED   꺼짐 (기본) → 지금처럼 프레임마다 검출 (주기 제한 없음)

실물에는 고정 카메라가 없어 '사람 접근' 신호는 없음 (사람 입력 · 안전 정지는 동작 게이트가 따로 멈춤).
ROS 없이 동작 (pytest). 노드는 검출 전에 wait_s() 만큼 쉬고, 검출 뒤 mark().
"""
from __future__ import annotations

from dataclasses import dataclass, fields

from .contracts import Mode, Stage

DETECT_MARGIN_S = 0.15     # 검출 · 추적 반영 지연 여유 (12-04 실물 lat 40 ~ 130 ms)


@dataclass(frozen=True)
class ObsRateConfig:
    enabled: bool = False      # 기본 끔 = 지금 동작 그대로
    open_hz: float = 4.0       # 평소 이동 [튜닝] — 1/open_hz + 여유 < 감시 stale_s 이어야 함
    closed_hz: float = 15.0    # 위험 구간 (RealSense 30 fps 의 반)
    near_mm: float = 80.0      # 손끝 ~ 목표 거리가 이 안이면 '직전' [튜닝]
    hold_s: float = 2.0        # 위험이 끝나도 이만큼 자주 보기 유지


@dataclass(frozen=True)
class RateState:
    mode: str                  # OPEN · CLOSED · FIXED
    rate_hz: float | None      # FIXED 는 None (제한 없음)
    reason: str = ""


def obs_rate_config_from(d: dict | None) -> ObsRateConfig:
    """robot.yaml obs_rate 묶음 → 설정. 모르는 키는 오류 (오타가 조용히 기본값이 되지 않게)."""
    d = dict(d or {})
    names = {f.name for f in fields(ObsRateConfig)}
    bad = set(d) - names
    if bad:
        raise ValueError(f"obs_rate 에 모르는 키: {sorted(bad)} (쓸 수 있는 키: {sorted(names)})")
    kw = {k: (bool(v) if k == "enabled" else float(v)) for k, v in d.items()}
    return ObsRateConfig(**kw)


class ObsRate:
    def __init__(self, cfg: ObsRateConfig, stale_s: float):
        if cfg.enabled and 1.0 / cfg.open_hz + DETECT_MARGIN_S > stale_s:
            raise ValueError(f"obs_rate.open_hz {cfg.open_hz:g} 너무 느림: 간격 {1 / cfg.open_hz:.2f} s + 검출 지연 "
                             f"{DETECT_MARGIN_S} s 가 감시의 관측 공백 기준 {stale_s} s 를 넘음 → 로봇이 계속 멈춤")
        self.cfg = cfg
        self.state = RateState("FIXED", None, "꺼짐") if not cfg.enabled else RateState("CLOSED", cfg.closed_hz, "시작")
        self.counts = {"OPEN": 0, "CLOSED": 0}
        self._last_risk = float("-inf")
        self._last_det = float("-inf")

    def decide(self, now: float, stage: Stage, verdict: Mode | None, dist_mm: float | None, blind: bool) -> RateState:
        """지금 위험 구간인가. stage = 지휘 단계, verdict = 감시 판정, dist_mm = 손끝 ~ 이번 목표 (모르면 None),
        blind = 동작이 카메라 못 보는 구간(하강 ~ 위로 빼기)."""
        c = self.cfg
        if not c.enabled:
            return self.state
        reasons = []
        if blind or (dist_mm is not None and dist_mm < c.near_mm):
            reasons.append("집기 · 놓기 직전")
        if verdict is not None and verdict != Mode.CONTINUE:
            reasons.append("판정 이상")
        if stage != Stage.EXECUTE:
            reasons.append("확인 · 인지 단계")
        if reasons:
            self._last_risk = now
            self.state = RateState("CLOSED", c.closed_hz, " · ".join(reasons))
        elif now - self._last_risk < c.hold_s:
            self.state = RateState("CLOSED", c.closed_hz, "유지")
        else:
            self.state = RateState("OPEN", c.open_hz, "평소 이동")
        return self.state

    def wait_s(self, now: float) -> float:
        """다음 검출까지 쉴 시간 (0 = 바로)."""
        hz = self.state.rate_hz
        if hz is None:
            return 0.0
        return max(0.0, self._last_det + 1.0 / hz - now)

    def mark(self, now: float) -> None:
        """검출 한 번 함."""
        self._last_det = now
        if self.state.mode in self.counts:
            self.counts[self.state.mode] += 1
