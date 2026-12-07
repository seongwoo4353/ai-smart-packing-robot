"""ROS 를 source 한 셸에서: python3 -m pytest ws/src/ui/test (rcl_interfaces 만 씀, 노드 실행 안 함)"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ui.dev_tools import text_to_value, value_to_py  # noqa: E402


@pytest.mark.parametrize("type_name,text,expected", [
    ("bool", "true", True), ("bool", "0", False), ("int", "42", 42), ("double", "1.5", 1.5),
    ("string", " /camera/color ", "/camera/color"),
    ("string[]", '["db", "planner"]', ["db", "planner"]), ("int[]", "[1, 2]", [1, 2]),
    ("double[]", "[1, 2.5]", [1.0, 2.5]),
])
def test_roundtrip(type_name, text, expected):
    t, v = value_to_py(text_to_value(type_name, text))
    assert t == type_name and v == expected


@pytest.mark.parametrize("type_name,text", [
    ("bool", "yes"), ("int", "1.5"), ("double", "abc"), ("string[]", '"db"'), ("byte[]", "[1]"), ("unset", ""),
])
def test_rejects_bad_input(type_name, text):
    with pytest.raises(ValueError):
        text_to_value(type_name, text)
