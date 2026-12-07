import math

import numpy as np
import pytest

from pack_core.eval.metrics import EpisodeRecord
from pack_core.eval.tuner import OnlineTuner
from pack_core.store import JsonParamStore, open_store, seed_params
from pack_core.workspace import ROBOT_HOME, WORKSPACE, from_holes


def test_workspace_from_floor_plan():
    w = from_holes()
    assert (round(w.x_min), round(w.x_max), round(w.y_min), round(w.y_max)) == (274, 724, -227, 224)
    assert w.fit_rms_mm < 0.5 and 34.0 < w.table_z(450, 0) < 35.5
    assert w.contains(*ROBOT_HOME[:2]) and not w.contains(200, 0)


def test_edit_rules(tmp_path):
    s = JsonParamStore(tmp_path / "p.json")
    assert s.edit({"tune.kappa": {"value": 4.2, "locked": True}}, "개발자") == {}
    p = s.load()["tune.kappa"]
    assert p.value == 4.2 and p.locked and p.source == "개발자"
    err = s.edit({"tune.kappa": {"value": 9}}, "개발자")              # 범위 밖
    assert "범위" in err["tune.kappa"] and s.load()["tune.kappa"].value == 4.2
    assert "엄하게" in s.edit({"safety.stop_max_mm": {"value": 20}}, "x")["safety.stop_max_mm"]
    assert s.edit({"safety.stop_max_mm": {"value": 6}}, "x") == {}      # 더 엄하게는 됨
    assert "바꿀 수 없는" in s.edit({"safety.all.missed": {"value": 1}}, "x")["safety.all.missed"]
    assert "보기만" in s.edit({"fixed.x_min": {"value": 0}}, "x")["fixed.x_min"]
    vals, locked = s.tuning()
    assert vals["kappa"] == 4.2 and locked == {"kappa"}
    s.tuner_accept({"kappa": 5.0, "gone": 0.4})                         # 잠근 kappa 는 안 바뀜
    assert s.load()["tune.kappa"].value == 4.2 and s.load()["tune.gone"].value == 0.4
    assert s.changes(1)[0]["source"] == "튜너"
    s.reset(["tune.kappa"], "x")
    assert s.load()["tune.kappa"].value == 3.0 and not s.load()["tune.kappa"].locked


def test_constraints_and_calib_from_store(tmp_path):
    s = JsonParamStore(tmp_path / "p.json")
    s.edit({"target.all.false_alarm_rate": {"value": 0.02}}, "x")
    assert [c.target for c in s.constraints() if c.name == "오경보"] == [0.02]
    s.calib_write({"v_max": 79.0, "d_commit": 46.7, "z_min": None})
    cur = s.load()
    assert cur["measured.v_max"].value == 79.0 and math.isnan(cur["measured.z_min"].value)


def test_open_store_falls_back_to_json(tmp_path, monkeypatch):
    monkeypatch.delenv("MONGO_URI", raising=False)
    st = open_store(tmp_path / "x.json", start=str(tmp_path))
    assert st.where.startswith("JSON")
    assert len(st.load()) == len(seed_params())


def test_surrogate_proposer_descends():
    rng = np.random.default_rng(0)

    def ep(p, fault):
        fa = rng.random() < max(0.0, 2.8 - p["kappa"]) * 0.5
        if fault == "none":
            return EpisodeRecord(fault, "ok", True, t=2.0, frames=int(2 + p["closed_hz"] / 2), target_updates=int(fa))
        return EpisodeRecord(fault, "ok", True, t=2.5, frames=int(p["closed_hz"]))
    t = OnlineTuner(batch=6, seed=3, proposer="surrogate", locked={"hold_s"})
    for i in range(1500):
        t.record(ep(t.params(), "none" if i % 2 else "push"))
    assert any("대리 모델" in e for e in t.events)
    assert t.current["closed_hz"] < 15.0 and t.current["hold_s"] == 2.0
