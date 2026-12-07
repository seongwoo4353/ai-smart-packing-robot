import numpy as np
import pytest

from pack_core.eval.constraints import (DEFAULT_CONSTRAINTS, PARAM_SPACE, check, defaults, feasible,
                                        measured_constraints, with_target)
from pack_core.eval.metrics import EpisodeRecord, summarize
from pack_core.eval.tuner import OnlineTuner, offline_search, pareto


def _rec(fault, reason, **kw):
    return EpisodeRecord(fault, reason, reason == "ok", **kw)


def test_summary_and_constraints():
    recs = [_rec("none", "ok", t=2.0, frames=2), _rec("none", "ok", t=2.0, frames=2, wait_s=1.0),
            _rec("push", "ok", frames=9), _rec("remove", "missed")]
    s = summarize(recs)
    assert s["all"]["missed"] == 1
    assert s["all"]["false_alarm_rate"] == 0.5
    assert s["by_fault"]["remove"]["correct_rate"] == 0.0
    chs = {c.constraint.name: c.ok for c in check(s)}
    assert not chs["헛집기 0"] and not chs["오경보"] and chs["집기 시간"]
    assert not feasible(check(s))


def test_safety_constraints_are_fixed():
    with pytest.raises(ValueError):
        with_target(DEFAULT_CONSTRAINTS, "헛집기 0", 1)
    c2 = with_target(DEFAULT_CONSTRAINTS, "오경보", 0.1)
    assert [c.target for c in c2 if c.name == "오경보"] == [0.1]


def test_measured_constraints_from_calib():
    mc = measured_constraints({"v_max": 79.0, "d_commit": 46.7, "v_observe_max": 900.0})
    s = {"param": {"v_max": 100.0, "d_commit": 40.0}}
    res = {c.constraint.name: c.ok for c in check(s, mc)}
    assert res == {"접근 속도 ≤ 정지 거리 한도": False, "커밋 거리 ≥ 카메라 못 보는 거리": False,
                   "움직이며 볼 속도 ≤ 보간 한도": True}


def _fake_episode(p, fault, rng):
    """가짜 세계: κ 가 작으면 오경보, 크면 헛집기. closed_hz 가 클수록 인식이 많다."""
    if fault == "none":
        fa = rng.random() < max(0.0, (2.8 - p["kappa"])) * 0.5
        return EpisodeRecord(fault, "ok", True, t=2.0, frames=int(2 + p["closed_hz"] / 5), target_updates=int(fa))
    missed = p["kappa"] > 5.0 and rng.random() < 0.5
    return EpisodeRecord(fault, "missed" if missed else "ok", not missed, t=2.5, frames=int(p["closed_hz"]))


def test_offline_search_respects_constraints():
    def evaluate(p):
        rng = np.random.default_rng(0)
        return summarize([_fake_episode(p, f, rng) for f in ["none"] * 20 + ["push"] * 20])
    res = offline_search(evaluate, n_random=10, seed=1)
    assert res.best_summary["all"]["missed"] == 0
    assert res.best_summary["all"]["false_alarm_rate"] <= 0.05
    assert res.best["closed_hz"] < PARAM_SPACE["closed_hz"][2]     # 기본 15 Hz 보다 줄임
    assert pareto(res.history)


def test_online_tuner_reverts_on_safety_and_improves():
    rng = np.random.default_rng(0)
    t = OnlineTuner(batch=6, seed=2)
    start = dict(t.current)
    for i in range(1200):
        p = t.params()
        assert all(PARAM_SPACE[k][0] <= v <= PARAM_SPACE[k][1] for k, v in p.items())
        t.record(_fake_episode(p, "none" if i % 2 else "push", rng))
    assert t.current["kappa"] <= 5.0                                  # 헛집기 나는 쪽은 받아들이지 않음
    assert t.current["closed_hz"] < start["closed_hz"]               # 목적(인식 횟수) 줄이는 쪽으로
    assert any("안전 위반" in e for e in t.events) or t.current["kappa"] <= 5.0
    assert defaults() == start
