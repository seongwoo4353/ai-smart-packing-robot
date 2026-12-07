"""단계 → 구조도 · 세부 흐름도 칸 (설계 3-3 · 3-4 표)."""
import pytest

from pack_ui import structure
from pack_ui.struct_map import ROS_TOPIC_STRUCT, struct_for

SEGS = {"pick": ["TRANSIT", "DESCEND", "COMMIT", "CLOSE", "LIFT"], "place": ["TRANSIT", "DESCEND", "OPEN", "RETREAT"],
        "push": ["DESCEND", "PUSH"], "look": ["TRANSIT", "DWELL"]}
STAGES = [("scan", {}), ("match", {}), ("plan", {"method": "ems"}), ("plan", {"method": "gravity"}), ("confirm", {}),
          *[("skill", {"kind": k, "seg": s}) for k, segs in SEGS.items() for s in segs],
          ("measure", {}),
          *[("event", {"kind": k}) for k in ["TARGET_GONE", "GRASP_FAILED", "SUSPECT_HIDDEN", "NEW_OBJECT", "PLACE_FIX"]],
          ("decision", {"by": "llm"}), ("decision", {"by": "code"}), ("plan_version", {}), ("done", {})]


@pytest.mark.parametrize("stage,ctx", STAGES)
def test_every_stage_uses_known_ids(stage, ctx):
    ids = structure.ids()
    s = struct_for(stage, {**ctx, "field": "sim"})
    assert s["impl"] and set(s["impl"]) <= ids["impl"]
    for k, v in s["sub"].items():
        assert set(v) <= ids[k], (stage, k)
    assert s["stage"] == stage and s["text"]


def test_commit_freezes_and_field_switches():
    s = struct_for("skill", {"kind": "pick", "seg": "COMMIT", "field": "robot"})
    assert "commit" in s["sub"]["mot"] and "robot" in s["impl"] and "sim" not in s["impl"]
    assert "llm" in struct_for("decision", {"by": "llm", "field": "sim"})["impl"]
    assert "llm" not in struct_for("decision", {"by": "code", "field": "sim"})["impl"]


def test_unknown_stage_rejected():
    with pytest.raises(ValueError):
        struct_for("nope", {})


def test_ros_topics_known():
    assert set(sum(ROS_TOPIC_STRUCT.values(), [])) <= structure.ids()["impl"]


def test_look_scan_text_has_no_internal_name():
    s = struct_for("skill", {"kind": "look", "item": "scan", "seg": "TRANSIT", "field": "sim"})
    assert "scan" not in s["text"] and "작업대" in s["text"] and "item" not in s
    r = struct_for("skill", {"kind": "look", "item": "reobserve", "seg": "DWELL", "field": "sim"})
    assert "reobserve" not in r["text"] and "그 자리" in r["text"]
