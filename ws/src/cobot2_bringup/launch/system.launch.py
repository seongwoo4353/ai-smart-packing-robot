"""통합 launch: 한 터미널에서 시스템 전체를 띄운다.

  ros2 launch cobot2_bringup system.launch.py                       # mode:=mock (기본): 가짜 인지 · DB · 제어 + 계획
  ros2 launch cobot2_bringup system.launch.py mode:=real            # 실제: 계획 + 음성 (로봇 · 카메라는 따로 또는 robot:=true)
  ros2 launch cobot2_bringup system.launch.py mode:=real robot:=true camera:=true host:=192.168.1.100
  ros2 launch cobot2_bringup system.launch.py dev_pin:=1234 port:=8000

항상 띄우는 것
  system_check (profile = mode) · manual_control (멈춰 · 홈으로 · 직접 교시) · web_ui (http://localhost:<port>, 개발자 모드 #dev)
mode:=mock    integration_mock mock_all.launch.py (mock_perception · mock_db · mock_control · planner)
mode:=real    planner (+ voice:=true 면 voice_order). DB · 인지 · 제어 실제 노드는 각 파트가 만들면 여기에 넣는다
robot:=true   ~/cobot2_ws 의 m0609_rg2_bringup bringup.launch.py (mode:=real host:=<host>, camera:=<camera>)
              설치돼 있지 않으면 경고만 하고 넘어간다. 따로 띄울 때는 기존처럼 roboton · realsense

인자: mode(mock|real) voice(auto|true|false, auto = real 일 때만) robot(false) camera(false) host(192.168.1.100)
      port(8000) ui_host(127.0.0.1) dev_pin("") gate(true) fail_at(0, mock 시험용)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def truthy(v):
    return str(v).lower() in ("true", "1", "yes", "on")


def _setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in
         ("mode", "voice", "robot", "camera", "host", "port", "ui_host", "dev_pin", "gate", "fail_at")}
    mode = a["mode"]
    if mode not in ("mock", "real"):
        raise RuntimeError(f"mode 는 mock 또는 real: {mode}")
    actions = [LogInfo(msg=f"[cobot2_bringup] mode={mode} → UI http://{a['ui_host']}:{a['port']}  (개발자 모드 #dev)")]

    # ---- 로봇 bringup (선택)
    if truthy(a["robot"]):
        try:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(share("m0609_rg2_bringup", "launch", "bringup.launch.py")),
                launch_arguments={"mode": "real", "host": a["host"], "camera": a["camera"]}.items()))
        except PackageNotFoundError:
            actions.append(LogInfo(msg="[cobot2_bringup] m0609_rg2_bringup 없음 (~/cobot2_ws source?) → 로봇은 따로 띄우세요"))

    # ---- 파트 노드
    if mode == "mock":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(share("integration_mock", "launch", "mock_all.launch.py")),
            launch_arguments={"fail_at": a["fail_at"]}.items()))
    else:
        actions.append(Node(package="packing_planner", executable="planner", name="planner", output="screen",
                            parameters=[share("packing_planner", "config", "planner.yaml")]))
    voice = a["voice"].lower()
    if voice == "true" or (voice == "auto" and mode == "real"):
        actions.append(Node(package="voice_processing", executable="voice_order", name="voice_order_node",
                            output="screen"))

    # ---- 공통: 점검 · 조작 · UI
    actions.append(Node(package="system_check", executable="system_check", name="system_check", output="screen",
                        parameters=[share("system_check", "config", f"{mode}.yaml")]))
    actions.append(Node(package="manual_control", executable="manual_control", name="manual_control",
                        output="screen", parameters=[share("manual_control", "config", "manual_control.yaml")]))
    ui_args = ["--host", a["ui_host"], "--port", a["port"]] + ([] if truthy(a["gate"]) else ["--no-gate"])
    env = {"UI_DEV_PIN": a["dev_pin"]} if a["dev_pin"] else {}
    actions.append(Node(package="ui", executable="web_ui", name="web_ui", output="screen",
                        arguments=ui_args, additional_env=env))
    return actions


def generate_launch_description():
    args = [("mode", "mock"), ("voice", "auto"), ("robot", "false"), ("camera", "false"),
            ("host", "192.168.1.100"), ("port", "8000"), ("ui_host", "127.0.0.1"), ("dev_pin", ""),
            ("gate", "true"), ("fail_at", "0")]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args]
                             + [OpaqueFunction(function=_setup)])
