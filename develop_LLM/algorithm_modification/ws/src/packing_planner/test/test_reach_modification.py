"""algorithm_modification 전용 (2026-11-30): ① 한도 715 ② 집는 단계 도달 실패는 멈추고 알림."""
import os
from types import SimpleNamespace as NS

import pytest
import yaml

from packing_planner.grasp import MotionConfig
from packing_planner.motion_tasks import interpret_result


def test_reach_limit_715_everywhere():
    y = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "planner.yaml")
    assert yaml.safe_load(open(y, encoding="utf-8"))["planner"]["ros__parameters"]["motion"]["reach_max_mm"] == 715.0
    assert MotionConfig().reach_max_mm == 715.0


def _fail(stage, reason="OUT_OF_REACH"):
    return NS(success=False, completed_count=0, completed_instance_ids=[], failed_item_id="A", failed_stage=stage,
              reason_code=reason, holding_item=False, placed_actual_ids=[], placed_actual_min_corner_mm=[])


@pytest.mark.parametrize("reason", ["OUT_OF_REACH", "IK_FAILED"])
@pytest.mark.parametrize("stage", ["pre_grasp", "grasp", "lift"])
def test_pick_side_reach_failure_stops_with_message(stage, reason):
    for already in (0, 2):
        o = interpret_result(_fail(stage, reason), ["A", "B"], already)
        assert o.action == "STOP" and o.failed_item_id == "A" and "옮긴 뒤" in o.warnings[-1]


@pytest.mark.parametrize("stage", ["pre_place", "place", "retreat", ""])
def test_place_side_reach_failure_still_replans(stage):
    assert interpret_result(_fail(stage), ["A", "B"], 0).action == "REPLAN"          # 놓을 자리를 비우고 재계획 (이전과 같음)


def test_grasp_failed_unchanged():
    assert interpret_result(_fail("grasp", "GRASP_FAILED"), ["A"], 1).action == "REPLAN"
