"""시뮬 규칙의 기본 힘 = 실물 robot.yaml grip_force_n (없으면 3 N ~ 상한의 70 %)."""

from cobot2_sim.approach_config import MIN_FORCE_N
from cobot2_sim.approach_rule import FORCE_RATIO, base_force_ratio
from cobot2_sim.real_settings import real_grip_force_n


def force_from_ratio(ratio: float, max_force_n: float) -> float:
    return MIN_FORCE_N + ratio * (max_force_n - MIN_FORCE_N)


def test_real_force_is_read_by_db_name():
    assert real_grip_force_n("OREO_original") == 6.0
    assert real_grip_force_n("pepero_almond") == 8.0
    assert real_grip_force_n("다이제") is None


def test_base_ratio_reproduces_real_force():
    assert force_from_ratio(base_force_ratio(6.0, 6.0, MIN_FORCE_N), 6.0) == 6.0
    assert force_from_ratio(base_force_ratio(8.0, 10.0, MIN_FORCE_N), 10.0) == 8.0


def test_items_without_real_force_keep_old_rule():
    assert base_force_ratio(None, 6.0, MIN_FORCE_N) == FORCE_RATIO
