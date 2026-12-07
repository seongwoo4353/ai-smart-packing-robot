"""규칙 보정표: 공통 기준선은 보정 없음, residual_v1 은 누운 둥근 물건만 10 mm 더 깊게."""

from cobot2_sim.approach_rule import RuleOffsets
from cobot2_sim.rule_tables import RULE_TABLES, offsets_for


def test_none_table_keeps_rule():
    assert offsets_for(RULE_TABLES["none"], "P004", "lying") == RuleOffsets()


def test_residual_v1_deepens_lying_round_items_only():
    table = RULE_TABLES["residual_v1"]
    assert offsets_for(table, "P004", "lying").depth_m == 0.010
    assert offsets_for(table, "P007", "lying").depth_m == 0.010
    assert offsets_for(table, "P004", "standing") == RuleOffsets()
    assert offsets_for(table, "P002", "end") == RuleOffsets()
