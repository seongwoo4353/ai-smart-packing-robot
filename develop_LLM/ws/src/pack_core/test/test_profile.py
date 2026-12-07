import os

import pytest

from pack_core.profile import judge, load_robot_yaml, pick_time_estimate, profile_name
from pack_core.store import JsonParamStore

ROBOT_YAML = os.path.join(os.path.dirname(__file__), "..", "..", "robot_control", "config", "robot.yaml")
REAL = {"mode": "real", "robot": "real", "arm": "true", "vel": "30", "host": "192.168.1.100"}


@pytest.fixture(scope="module")
def cfg():
    if not os.path.isfile(ROBOT_YAML):
        pytest.skip("robot_control robot.yaml 없음")
    return load_robot_yaml(ROBOT_YAML)


def test_profile_name():
    assert profile_name({"mode": "real"}) == "real" and profile_name({"mode": "real", "robot": "virtual"}) == "sim"
    assert profile_name({"robot": "real"}) == "real" and profile_name({}) == "sim"
    assert judge({"mode": "sim"}).overrides == {}


def test_real_judgment_from_robot_yaml(cfg):
    p = judge(REAL, cfg)
    assert p.name == "real" and p.moves and not p.fixed_camera and "fixed_watch" in p.unavailable_nodes
    # 속도: robot.yaml movel 50 (launch vel 30 은 control:=sim 용이라 안 씀)
    assert p.overrides["safety.speed_cap"] == 50.0 and max(p.plan.stop_speeds) == 50.0
    # 집기 시간 목표: 6 s 는 실물 속도로 못 지킴 → robot.yaml 로 다시 계산
    est = pick_time_estimate(cfg)
    assert 6.0 < est < 12.0 and p.overrides["target.by_fault.none.time_mean_s"] >= est
    # 작업 공간: 상자 2-1호 · 마이쮸 자리가 들어가야 함
    w = p.workspace
    assert w.contains(500, 300) and w.contains(636, -272) and not w.contains(200, 0)
    # ℓ_cam 범위가 Hand-Eye 177 ± 보정 31 을 덮음
    assert p.bounds.l_cam_range[1] >= 177 + 31
    assert any("z_correction" in x for x in p.warnings) and any("고정 카메라" in x for x in p.warnings)
    assert all(n.reason for n in p.notes)


def test_dry_run_and_missing_model(cfg):
    p = judge({**REAL, "arm": "false", "model_path": "/없는/best.pt"}, cfg)
    assert not p.moves and any("arm:=true" in x for x in p.warnings) and any("파일이 없음" in x for x in p.warnings)


def test_store_keeps_profiles_apart(tmp_path, cfg):
    real = judge(REAL, cfg)
    sim_s = JsonParamStore(tmp_path / "p.json")
    real_s = JsonParamStore(tmp_path / "p_real.json", profile=real)
    assert real_s.load()["safety.speed_cap"].value == 50.0 and sim_s.load()["safety.speed_cap"].value == 100.0
    assert "real 판단" in real_s.load()["safety.speed_cap"].note
    assert "엄하게" in real_s.edit({"safety.speed_cap": {"value": 80}}, "x")["safety.speed_cap"]   # 판단값이 기준
    sim_s.tuner_accept({"kappa": 4.5})
    assert real_s.load()["tune.kappa"].value == 3.0
    assert real_s.load()["fixed.y_max"].value == 330.0
