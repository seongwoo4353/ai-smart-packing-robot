"""평가 지표: 물건 하나 집기(에피소드) 기록 → 고장별 · 전체 요약.

기록 한 줄 = EpisodeRecord. 가상(pack_sim) · 실물(pack_ros 로그) 이 같은 형식으로 남긴다.
  fault     : 넣은 고장 (가상) 또는 사후 라벨 (실물: none · push · remove · hand · late_push · unknown)
  expected  : 그 고장에서 '바른 결과' (none · push · hand → ok, remove → target_gone, late_push → changed_during_commit)

지표 (이름 = 제약에서 쓰는 키)
  correct_rate        바른 결과 비율                         높을수록 좋음
  missed              헛집기 수 (잡으러 갔는데 물건이 없거나 어긋남)   0 이어야 함 (안전 · 파손)
  collision           충돌 · 힘 초과 수 (실물 · 충돌 있는 가상)       0 이어야 함
  false_alarm_rate    고장 없는데 멈춤 · 기다림 · 목표 고침 · 실패 비율   낮을수록 좋음
  frames_mean         손목 잔차 계산 횟수 평균 (계산 · 지연 비용)
  fixed_frames_mean   고정 카메라 비교 횟수 평균
  yolo_mean           영역 다시 인식(L2) 평균
  time_mean_s         한 물건 집기 시간 평균
  wait_mean_s         사람 · 침입 기다림 평균
  llm_calls_mean      LLM 호출 평균, llm_fallback_rate = LLM 을 불렀는데 안전 기본값으로 바뀐 비율
  stop_react_s_max    음성 정지 → 정지 명령까지 최대 시간 (실물 · 측정 루틴)
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

EXPECTED = {"none": "ok", "push": "ok", "hand": "ok", "remove": "target_gone", "late_push": "changed_during_commit"}


@dataclass
class EpisodeRecord:
    fault: str
    reason: str
    success: bool
    t: float = 0.0
    frames: int = 0
    fixed_frames: int = 0
    yolo_calls: int = 0
    wait_s: float = 0.0
    target_updates: int = 0
    llm_calls: int = 0
    llm_fallbacks: int = 0
    collision: bool = False
    stop_react_s: float | None = None
    params: dict = field(default_factory=dict)

    @property
    def expected(self) -> str:
        return EXPECTED.get(self.fault, "ok")

    @property
    def correct(self) -> bool:
        return self.reason == self.expected

    @property
    def false_alarm(self) -> bool:
        return self.fault == "none" and (not self.success or self.wait_s > 0 or self.target_updates > 0
                                         or self.yolo_calls > 0)

    @classmethod
    def from_result(cls, fault: str, r, params: dict | None = None) -> "EpisodeRecord":
        """pack_sim.episode.Result → 기록."""
        decs = getattr(r, "decisions", []) or []
        return cls(fault, r.reason, r.success, r.t, r.frames, r.fixed_frames, r.yolo_calls, r.wait_s,
                   r.target_updates, sum(d.get("by") in ("llm", "fallback") and d.get("prompt_tokens", 0) > 0
                                         for d in decs),
                   sum(d.get("by") == "fallback" and d.get("prompt_tokens", 0) > 0 for d in decs),
                   params=dict(params or {}))

    def to_dict(self) -> dict:
        return asdict(self)


def _mean(xs) -> float:
    xs = list(xs)
    return float(np.mean(xs)) if xs else 0.0


def _block(recs: list[EpisodeRecord]) -> dict:
    n = len(recs)
    calls = sum(r.llm_calls for r in recs)
    none = [r for r in recs if r.fault == "none"]
    stops = [r.stop_react_s for r in recs if r.stop_react_s is not None]
    return {
        "n": n,
        "correct_rate": _mean(r.correct for r in recs),
        "missed": int(sum(r.reason == "missed" for r in recs)),
        "collision": int(sum(r.collision for r in recs)),
        "false_alarm_rate": _mean(r.false_alarm for r in none) if none else 0.0,
        "frames_mean": _mean(r.frames for r in recs),
        "fixed_frames_mean": _mean(r.fixed_frames for r in recs),
        "yolo_mean": _mean(r.yolo_calls for r in recs),
        "time_mean_s": _mean(r.t for r in recs),
        "wait_mean_s": _mean(r.wait_s for r in recs),
        "llm_calls_mean": calls / n if n else 0.0,
        "llm_fallback_rate": (sum(r.llm_fallbacks for r in recs) / calls) if calls else 0.0,
        "stop_react_s_max": max(stops) if stops else 0.0,
    }


def summarize(recs: list[EpisodeRecord]) -> dict:
    """{"all": {...}, "by_fault": {고장: {...}}, "min_correct_rate": 고장별 최저}"""
    faults = sorted({r.fault for r in recs})
    by = {f: _block([r for r in recs if r.fault == f]) for f in faults}
    out = {"all": _block(recs), "by_fault": by}
    out["all"]["min_correct_rate"] = min((b["correct_rate"] for b in by.values()), default=0.0)
    return out
