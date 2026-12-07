"""② 자동 조절 판단 시험 (2026-12-03). 로봇 · ROS 없이."""
import sys
from pathlib import Path

import pytest

pytest.importorskip("torch")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import real_rl_update as r  # noqa: E402


def h(e0, e1, vl=4.0):
    return {"e0": e0, "e1": e1, "vl": vl, "w": 0.5, "replayed": 10}


def test_steady_decrease_is_fine():
    assert r.replay_problem([h(1.6 - 0.05 * k, 1.57 - 0.05 * k) for k in range(5)], 0) is None


def test_oscillation_without_decrease_is_a_problem():
    assert "오르내림" in r.replay_problem([h(x, x - 0.01) for x in (1.4, 1.6, 1.3, 1.6, 1.5)], 0)


def test_big_drop_is_a_problem():
    assert "크게" in r.replay_problem([h(1.5, 1.5), h(1.5, 0.8)] + [h(1.4, 1.39)] * 3, 0)


def test_value_error_growth_is_a_problem():
    hist = [h(1.5 - 0.01 * k, 1.49 - 0.01 * k, 2.0) for k in range(5)] + [h(1.4 - 0.01 * k, 1.39 - 0.01 * k, 8.0) for k in range(5)]
    assert "가치망" in r.replay_problem(hist, 5)


def test_needs_full_window():
    assert r.replay_problem([h(1.6, 1.5)] * 3, 0) is None
