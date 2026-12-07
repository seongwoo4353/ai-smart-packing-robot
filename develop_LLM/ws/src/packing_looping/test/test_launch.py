"""launch/bringup.launch.py: 스위치 → 띄울 것 (ROS 실행 없이, 2026-12-01)."""
import importlib.util
import os

import pytest

pytest.importorskip("launch_ros")
HERE = os.path.join(os.path.dirname(__file__), "..", "launch")


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), os.path.join(HERE, name))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def args(m, **kw):
    a = dict(m.ARGS)
    a.update(kw)
    return a


def test_defaults_are_real_robot_but_not_armed():
    m = load("bringup.launch.py")
    d, warn = m.plan(args(m))
    assert d["robot"] == "real" and d["camera"] == "on" and d["armed"] is False and d["gripper"] == "modbus"


def test_virtual_robot_uses_virtual_gripper_and_typo_armed_is_false():
    m = load("bringup.launch.py")
    d, warn = m.plan(args(m, robot="virtual", armed="ture"))
    assert d["gripper"] == "virtual" and d["armed"] is False and any("ture" in w for w in warn)
    d, warn = m.plan(args(m, robot="virtual", gripper="modbus"))
    assert any("RG2" in w for w in warn)


def test_bad_switch_rejected():
    m = load("bringup.launch.py")
    with pytest.raises(ValueError):
        m.plan(args(m, robot="sim"))
    with pytest.raises(ValueError):
        m.plan(args(m, gripper="rg2"))


def _expand(m, **kw):
    from launch import LaunchContext
    ctx = LaunchContext()
    for k, v in args(m, **kw).items():
        ctx.launch_configurations[k] = v
    return m._setup(ctx)


def _nodes(acts):
    from launch.actions import TimerAction
    from launch_ros.actions import Node
    out = []
    for a in acts:
        if isinstance(a, TimerAction):
            out += [x for x in a.actions if isinstance(x, Node)]
        elif isinstance(a, Node):
            out.append(a)
    return out


def test_expand_nodes_and_params():
    m = load("bringup.launch.py")
    acts = _expand(m, robot="none", camera="off", armed="true", ui="on")
    nodes = _nodes(acts)
    assert [n.node_executable for n in nodes] == ["node", "ui", "speaker"]   # 말하기 노드 기본 켬 (12-02)
    assert [n.node_executable for n in _nodes(_expand(m, robot="none", camera="off", speak="off"))] == ["node", "ui"]
    d, _ = m.plan(args(m, robot="none", camera="off", armed="true"))
    assert d["voice"] is False and d["speak"] is True and d["tts"] == "auto"
    assert d["armed"] is True and d["gripper"] == "virtual"


def test_robot_and_camera_included_or_reported():
    from launch.actions import IncludeLaunchDescription, LogInfo, TimerAction
    m = load("bringup.launch.py")
    acts = _expand(m, robot="virtual", camera="on", ui="off")
    inc = [a for a in acts if isinstance(a, IncludeLaunchDescription)]
    text = lambda a: "".join(getattr(t, "text", str(t)) for t in a.msg)  # noqa: E731
    missing = [a for a in acts if isinstance(a, LogInfo) and "없음" in text(a)]
    assert len(inc) + len(missing) >= 2                       # 두산 · 카메라: 포함하거나, 패키지 없으면 안내
    assert any(isinstance(a, TimerAction) for a in acts)      # 노드는 두산 · 카메라 뜬 뒤


def test_node_only_launch_still_loads():
    m = load("real.launch.py")
    assert len(m.generate_launch_description().entities) >= 3


def test_box_locate_arg_default_on_and_switchable():
    m = load("bringup.launch.py")
    d, _ = m.plan(args(m, robot="none", camera="off"))
    assert d["box_locate"] is True
    d, _ = m.plan(args(m, robot="none", camera="off", box_locate="false"))
    assert d["box_locate"] is False


def test_recover_args_default_off_and_switchable():
    m = load("bringup.launch.py")
    d, _ = m.plan(args(m, robot="none", camera="off"))
    assert d["recover"] is False and d["recover_llm"] is False
    d, _ = m.plan(args(m, robot="none", camera="off", recover="true", recover_llm="true"))
    assert d["recover"] is True and d["recover_llm"] is True
