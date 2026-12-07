"""관측 주기 전환 (발표 34쪽을 실물 검출 루프에): 평소 이동은 드물게, 위험 구간은 자주."""
import pytest

from packing_looping.contracts import Mode, Stage
from packing_looping.obs_rate import ObsRate, ObsRateConfig, obs_rate_config_from


def rate(**kw):
    return ObsRate(ObsRateConfig(enabled=True, **kw), stale_s=0.5)


def test_off_keeps_today_behaviour():
    r = ObsRate(ObsRateConfig(enabled=False), stale_s=0.5)
    s = r.decide(0.0, Stage.EXECUTE, Mode.CONTINUE, dist_mm=500.0, blind=False)
    assert s.mode == "FIXED" and s.rate_hz is None
    assert r.wait_s(0.0) == 0.0


def test_execute_far_and_normal_is_open():
    r = rate()
    s = r.decide(10.0, Stage.EXECUTE, Mode.CONTINUE, dist_mm=300.0, blind=False)
    assert (s.mode, s.rate_hz) == ("OPEN", 4.0)


@pytest.mark.parametrize("kw,why", [
    (dict(stage=Stage.EXECUTE, verdict=Mode.CONTINUE, dist_mm=50.0, blind=False), "집기 · 놓기 직전"),
    (dict(stage=Stage.EXECUTE, verdict=Mode.CONTINUE, dist_mm=None, blind=True), "집기 · 놓기 직전"),
    (dict(stage=Stage.EXECUTE, verdict=Mode.SLOW, dist_mm=300.0, blind=False), "판정 이상"),
    (dict(stage=Stage.VERIFY, verdict=Mode.CONTINUE, dist_mm=300.0, blind=False), "확인 · 인지 단계"),
    (dict(stage=Stage.READY, verdict=Mode.CONTINUE, dist_mm=None, blind=False), "확인 · 인지 단계"),
])
def test_risky_is_closed(kw, why):
    r = rate()
    s = r.decide(10.0, kw["stage"], kw["verdict"], dist_mm=kw["dist_mm"], blind=kw["blind"])
    assert (s.mode, s.rate_hz) == ("CLOSED", 15.0)
    assert why in s.reason


def test_closed_holds_after_risk_then_opens():
    r = rate(hold_s=2.0)
    r.decide(10.0, Stage.EXECUTE, Mode.SLOW, dist_mm=300.0, blind=False)
    assert r.decide(11.5, Stage.EXECUTE, Mode.CONTINUE, dist_mm=300.0, blind=False).reason == "유지"
    assert r.decide(12.1, Stage.EXECUTE, Mode.CONTINUE, dist_mm=300.0, blind=False).mode == "OPEN"


def test_wait_follows_rate_and_counts():
    r = rate()
    r.decide(10.0, Stage.EXECUTE, Mode.CONTINUE, dist_mm=300.0, blind=False)
    r.mark(10.0)
    assert r.wait_s(10.1) == pytest.approx(0.15)          # 4 Hz → 0.25 s 간격
    assert r.wait_s(10.3) == 0.0
    r.decide(10.3, Stage.EXECUTE, Mode.CONTINUE, dist_mm=40.0, blind=False)
    assert r.wait_s(10.3) == 0.0                           # 15 Hz → 0.067 s, 이미 지남
    r.mark(10.3)
    assert r.counts == {"OPEN": 1, "CLOSED": 1}


def test_open_rate_must_beat_scene_staleness():
    """평소 주기가 감시의 '관측 공백'(stale_s)보다 느리면 로봇이 계속 멈춤 → 설정에서 막음."""
    with pytest.raises(ValueError):
        ObsRate(ObsRateConfig(enabled=True, open_hz=2.0), stale_s=0.5)   # 0.5 s 간격 + 검출 지연 > 0.5 s
    ObsRate(ObsRateConfig(enabled=False, open_hz=2.0), stale_s=0.5)       # 꺼져 있으면 검사 안 함


def test_config_from_yaml():
    c = obs_rate_config_from({"enabled": True, "open_hz": 5, "closed_hz": 12, "near_mm": 60, "hold_s": 1.5})
    assert c == ObsRateConfig(True, 5.0, 12.0, 60.0, 1.5)
    assert obs_rate_config_from(None) == ObsRateConfig()
    with pytest.raises(ValueError):
        obs_rate_config_from({"opne_hz": 5})              # 오타는 조용히 무시하지 않음
