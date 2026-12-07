"""규칙 보정표: (물건, 잰 자세) → RuleOffsets. 공통 기준선(보정 없음 = "none")과 따로 둔다.

PPO(맥) · 잔차 RL 학습은 이 표를 쓰지 않는다 (공통 기준선 61 % = DB 2026-12-02_1016_rule_residual 유지).
규칙 기준선만 `run_approach_baseline.py --rule-table <이름>` 으로 골라 잰다.

residual_v1: 잔차 RL 1차(run 2026-12-02_1023_residual, 2,000 · 4,000 step 평가 73 · 72 %)가 찾은 보정.
  누운 다이제(P004) · 누운 초코픽(P007) 을 10 mm 더 깊게 (정책 보정이 상한 10 mm 에 붙음).
  나머지 보정(옆 < 2.5 mm, 기울기 < 3°, 힘 비율 0.6 ~ 0.8)은 작아서 뺐다.
"""

from __future__ import annotations

from .approach_rule import RuleOffsets

RuleTable = dict[tuple[str, str], RuleOffsets]

RULE_TABLES: dict[str, RuleTable] = {
    "none": {},
    "residual_v1": {
        ("P004", "lying"): RuleOffsets(depth_m=0.010),
        ("P007", "lying"): RuleOffsets(depth_m=0.010),
    },
}


def offsets_for(table: RuleTable, product_id: str, pose: str) -> RuleOffsets:
    """표에 없으면 보정 없음 (규칙 그대로)."""
    return table.get((product_id, pose), RuleOffsets())
