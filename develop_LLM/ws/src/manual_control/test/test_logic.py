"""ROS 없이: python3 -m pytest ws/src/manual_control/test"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from manual_control.logic import plan_command  # noqa: E402


def test_stop_always_stops_robot_first():
    assert plan_command("stop", False)[0][0] == "move_stop"
    assert plan_command("stop", True)[0][0] == "move_stop"


def test_home_refused_while_packing():
    steps, why = plan_command("home", True)
    assert steps == [] and "멈춰" in why
    assert plan_command("home", True, refuse_home_while_packing=False)[0] == ["set_auto", "move_home"]
    assert plan_command("home", False) == (["set_auto", "move_home"], None)


def test_teach_stops_then_manual_and_cancels_pack_if_packing():
    assert plan_command("teach", False)[0] == ["move_stop", "wait", "set_manual"]
    assert "cancel_pack" in plan_command("teach", True)[0]


def test_unknown():
    assert plan_command("dance", False)[1]
