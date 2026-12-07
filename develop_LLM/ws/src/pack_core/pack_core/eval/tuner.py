"""판정 숫자 자동 조정 (미정 9) — 가상에서 먼저 찾고(offline_search), 실물에서 실행하며 다듬는다(OnlineTuner).

offline_search
  evaluate(params) → summary 를 받아, 무작위 n_random 개 + 가장 좋은 값 주변 좌표 탐색.
  고르는 순서: 안전 통과 → 목표 기준 통과 → 목적 최소. 목표를 다 지키는 값이 없으면 '어긴 정도' 가 가장 작은 값.

OnlineTuner (실행하면서 최적점 찾기)
  지금 값으로 batch 개 → 한 값만 조금 바꾼 시험 값으로 batch 개 → 비교.
  - 시험 값에서 안전 제약을 한 번이라도 어기면 (헛집기 · 충돌) 그 자리에서 되돌리고 그 방향 걸음을 줄인다.
  - 시험 값이 목표 기준을 지키고 목적이 더 작으면 받아들인다. 아니면 되돌린다.
  - 모든 (값, 지표) 를 history 에 남긴다 → pareto() 로 '오경보 ↔ 계산량' 같은 맞바꿈을 보고 목표 기준을 정한다.
  값은 PARAM_SPACE 범위 밖으로 안 나간다. 상태는 JSON 으로 저장 · 복원 (DB Calibration/Tuning 으로 옮길 예정).

제안 방식 (proposer)
  coordinate  한 값만 ±걸음 (기본, 기록이 적을 때)
  surrogate   '역전파' 방식: 실물 집기 결과는 미분이 안 되므로, 지금까지의 (값 → 목적 · 제약 위반) 기록에
              미분 가능한 대리 모델 f̂(x) = w₀ + Σ wᵢ xᵢ + Σ vᵢ xᵢ² 를 맞추고 (능선 회귀),
              L(x) = Ĵ(x) + μ · max(0, V̂(x)) 를 x 로 미분해 (연쇄 법칙) 신뢰 구간 안에서 경사 하강 → 다음 시험 값.
              기록이 2·d+3 개보다 적으면 coordinate 로.
  locked      개발자 화면에서 잠근 값은 어떤 방식으로도 안 움직임.
  on_accept   받아들인 값을 저장소(DB)에 쓰는 함수 (store.tuner_accept).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from .constraints import (DEFAULT_CONSTRAINTS, PARAM_SPACE, Objective, check, clip_params, defaults, feasible,
                          safety_ok)
from .metrics import EpisodeRecord, summarize


def violation(checks) -> float:
    """목표 기준을 얼마나 어겼는지 (상대 크기 합). 안전 위반은 큰 값."""
    v = 0.0
    for ch in checks:
        if ch.ok or ch.value is None:
            continue
        c = ch.constraint
        scale = max(abs(c.target), 1e-3)
        gap = abs(ch.value - c.target) / scale
        v += gap * (1000.0 if c.kind == "safety" else 1.0)
    return v


def rank_key(summary: dict, constraints, objective: Objective):
    chs = check(summary, constraints)
    return (0 if safety_ok(chs) else 1, 0 if feasible(chs) else 1, violation(chs), objective(summary))


@dataclass
class TuneResult:
    best: dict
    best_summary: dict
    history: list[dict] = field(default_factory=list)


def offline_search(evaluate: Callable[[dict], dict], space=PARAM_SPACE, constraints=DEFAULT_CONSTRAINTS,
                   objective: Objective = Objective(), n_random: int = 8, n_refine: int = 1, seed: int = 0,
                   start: dict | None = None, log: Callable[[str], None] | None = None) -> TuneResult:
    rng = np.random.default_rng(seed)
    hist: list[dict] = []

    def run(p: dict) -> dict:
        p = clip_params(p, space)
        s = evaluate(p)
        hist.append({"params": p, "summary": s, "key": list(rank_key(s, constraints, objective))})
        if log:
            k = hist[-1]["key"]
            log(f"[{len(hist):>3}] {fmt(p)} → 안전 {'O' if k[0] == 0 else 'X'} 목표 {'O' if k[1] == 0 else 'X'} "
                f"위반 {k[2]:.3f} 목적 {k[3]:.1f}")
        return s

    run(start or defaults(space))
    for _ in range(n_random):
        run({k: rng.uniform(lo, hi) for k, (lo, hi, _) in space.items()})
    for _ in range(n_refine):                        # 가장 좋은 값에서 한 값씩 ±15 % (범위 기준)
        best = min(hist, key=lambda h: tuple(h["key"]))["params"]
        for k, (lo, hi, _) in space.items():
            for sgn in (-1.0, 1.0):
                p = dict(best)
                p[k] = best[k] + sgn * 0.15 * (hi - lo)
                run(p)
    b = min(hist, key=lambda h: tuple(h["key"]))
    return TuneResult(b["params"], b["summary"], hist)


def fmt(p: dict) -> str:
    return " ".join(f"{k}={v:.3g}" for k, v in p.items())


def pareto(history: list[dict], x: str = "all.false_alarm_rate", y: str = "all.frames_mean") -> list[dict]:
    """안전 통과한 기록 중 (x, y) 둘 다 작을수록 좋은 앞줄. 목표 기준을 정할 때 본다."""
    from .constraints import lookup
    pts = []
    for h in history:
        if h["key"][0] != 0:
            continue
        xv, yv = lookup(h["summary"], x), lookup(h["summary"], y)
        if xv is not None and yv is not None:
            pts.append((xv, yv, h))
    front = [h for xv, yv, h in pts if not any((x2 <= xv and y2 <= yv) and (x2 < xv or y2 < yv) for x2, y2, _ in pts)]
    return sorted(front, key=lambda h: lookup(h["summary"], x))


def _features(x: np.ndarray) -> np.ndarray:
    return np.c_[np.ones(len(x)), x, x * x]


def _fit(x: np.ndarray, y: np.ndarray, lam: float) -> np.ndarray:
    a = _features(x)
    reg = lam * np.eye(a.shape[1])
    reg[0, 0] = 0.0
    return np.linalg.solve(a.T @ a + reg, a.T @ y)


def _grad(w: np.ndarray, x: np.ndarray) -> np.ndarray:
    d = len(x)
    return w[1:1 + d] + 2.0 * w[1 + d:] * x


class SurrogateProposer:
    """대리 모델 경사 하강. 값은 [0, 1] 로 정규화해서 다룬다."""

    def __init__(self, keys: list[str], space=PARAM_SPACE, lam: float = 1e-2, mu: float = 50.0,
                 lr: float = 0.05, iters: int = 60):
        self.keys, self.space, self.lam, self.mu, self.lr, self.iters = keys, space, lam, mu, lr, iters

    def norm(self, p: dict) -> np.ndarray:
        return np.array([(p[k] - self.space[k][0]) / (self.space[k][1] - self.space[k][0]) for k in self.keys])

    def denorm(self, x: np.ndarray, base: dict) -> dict:
        out = dict(base)
        for k, v in zip(self.keys, x):
            lo, hi, _ = self.space[k]
            out[k] = float(lo + np.clip(v, 0.0, 1.0) * (hi - lo))
        return out

    def ready(self, history: list[dict]) -> bool:
        return len(history) >= 2 * len(self.keys) + 3

    def propose(self, current: dict, history: list[dict], trust: float) -> tuple[dict, dict]:
        """반환 (다음 시험 값, 설명). key 는 [안전, 목표, 위반, 목적]."""
        x = np.array([self.norm(h["params"]) for h in history])
        jv = np.array([h["key"][3] for h in history], float)
        vv = np.array([h["key"][2] + 10.0 * h["key"][0] for h in history], float)   # 안전 위반은 크게
        scale = max(float(np.std(jv)), 1e-6)
        wj = _fit(x, (jv - jv.mean()) / scale, self.lam)
        wv = _fit(x, vv, self.lam)
        x0 = self.norm(current)
        z = x0.copy()
        for _ in range(self.iters):                                  # 역전파: ∂L/∂x = ∂Ĵ/∂x + μ 1[V̂>0] ∂V̂/∂x
            v_hat = float(_features(z[None])[0] @ wv)
            g = _grad(wj, z) + (self.mu * _grad(wv, z) if v_hat > 0 else 0.0)
            z = z - self.lr * g
            z = np.clip(z, x0 - trust, x0 + trust)                   # 신뢰 구간
            z = np.clip(z, 0.0, 1.0)
        info = {"pred_obj": float(_features(z[None])[0] @ wj * scale + jv.mean()),
                "pred_violation": float(_features(z[None])[0] @ wv), "moved": float(np.abs(z - x0).max())}
        return self.denorm(z, current), info


class OnlineTuner:
    def __init__(self, params: dict | None = None, space=PARAM_SPACE, constraints=DEFAULT_CONSTRAINTS,
                 objective: Objective = Objective(), batch: int = 10, step_frac: float = 0.1, seed: int = 0,
                 min_step_frac: float = 0.01, locked: set[str] | None = None, proposer: str = "coordinate",
                 on_accept: Callable[[dict], None] | None = None, trust: float = 0.15):
        self.space, self.constraints, self.objective = space, constraints, objective
        self.locked = set(locked or ())
        self.proposer = proposer
        self.on_accept = on_accept
        self.trust = trust
        self.surrogate = SurrogateProposer([k for k in space if k not in self.locked], space)
        self.current = clip_params(params or defaults(space), space)
        self.batch, self.min_step = batch, min_step_frac
        self.steps = {k: step_frac for k in space}
        self.rng = np.random.default_rng(seed)
        self.trial: dict | None = None
        self.trial_key: tuple[str, float] | None = None
        self.cur_recs: list[EpisodeRecord] = []
        self.trial_recs: list[EpisodeRecord] = []
        self.history: list[dict] = []
        self.events: list[str] = []

    # -------------------------------------------------------------- 실행 쪽이 부르는 것
    def params(self) -> dict:
        """다음 에피소드에 쓸 값."""
        if len(self.cur_recs) >= self.batch and self.trial is None:
            self._new_trial()
        return dict(self.trial if self.trial is not None else self.current)

    def record(self, rec: EpisodeRecord) -> str:
        """에피소드 결과를 넣는다. 반환: keep · revert · accept · collecting."""
        if self.trial is None:
            self.cur_recs.append(rec)
            self.cur_recs = self.cur_recs[-3 * self.batch:]      # 지금 값의 최근 기록만
            return "collecting"
        self.trial_recs.append(rec)
        if rec.reason == "missed" or rec.collision:              # 안전 위반 → 즉시 되돌림
            return self._finish(False, "안전 위반 → 즉시 되돌림")
        if len(self.trial_recs) < self.batch:
            return "collecting"
        cur_s, tr_s = summarize(self.cur_recs), summarize(self.trial_recs)
        ck_cur = rank_key(cur_s, self.constraints, self.objective)
        ck_tr = rank_key(tr_s, self.constraints, self.objective)
        return self._finish(ck_tr < ck_cur, f"지금 {ck_cur[1:]} vs 시험 {ck_tr[1:]}")

    # -------------------------------------------------------------- 안쪽
    def _new_trial(self) -> None:
        if self.proposer == "surrogate" and self.surrogate.keys and self.surrogate.ready(self.history) \
                and self.trust >= self.min_step:
            p, info = self.surrogate.propose(self.current, self.history, self.trust)
            if info["moved"] > 1e-4:
                self.trial, self.trial_key, self.trial_recs = clip_params(p, self.space), ("*", 0.0), []
                self.events.append(f"대리 모델 제안: 예상 목적 {info['pred_obj']:.1f} · 예상 위반 "
                                   f"{info['pred_violation']:.2f}")
                return
        live = [k for k in self.space if self.steps[k] >= self.min_step and k not in self.locked]
        if not live:
            self.events.append("모든 걸음이 최소 → 수렴")
            return
        k = str(self.rng.choice(live))
        lo, hi, _ = self.space[k]
        sgn = float(self.rng.choice([-1.0, 1.0]))
        p = dict(self.current)
        p[k] = self.current[k] + sgn * self.steps[k] * (hi - lo)
        p = clip_params(p, self.space)
        if p[k] == self.current[k]:                              # 범위 끝 → 반대쪽
            p[k] = self.current[k] - sgn * self.steps[k] * (hi - lo)
            p, sgn = clip_params(p, self.space), -sgn
        self.trial, self.trial_key, self.trial_recs = p, (k, sgn), []

    def _finish(self, accept: bool, why: str) -> str:
        k, _ = self.trial_key
        tr_s = summarize(self.trial_recs)
        self.history.append({"params": self.trial, "summary": tr_s,
                             "key": list(rank_key(tr_s, self.constraints, self.objective)), "accepted": accept})
        if accept:
            self.current = self.trial
            self.cur_recs = list(self.trial_recs)
            if k == "*":
                self.trust = min(self.trust * 1.5, 0.3)
            else:
                self.steps[k] = min(self.steps[k] * 1.5, 0.3)
            if self.on_accept is not None:
                self.on_accept(dict(self.current))
            out = "accept"
        else:
            if k == "*":
                self.trust *= 0.5
            else:
                self.steps[k] *= 0.5
            out = "revert"
        self.events.append(f"{out} {k}: {why}")
        self.trial, self.trial_key, self.trial_recs = None, None, []
        return out

    # -------------------------------------------------------------- 저장
    def save(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"current": self.current, "steps": self.steps, "history": self.history, "events": self.events},
                      f, ensure_ascii=False, indent=1, default=float)

    @classmethod
    def load(cls, path: str, **kw) -> "OnlineTuner":
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        t = cls(d["current"], **kw)
        t.steps.update(d["steps"])
        t.history, t.events = d["history"], d["events"]
        return t
