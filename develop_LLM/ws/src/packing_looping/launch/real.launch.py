"""실물 실행: 두산 bringup · realsense 는 따로 띄운 상태에서.

  ros2 launch packing_looping real.launch.py                 # armed:=false (speedl 안 보냄, 시험 실행)
  ros2 launch packing_looping real.launch.py armed:=true     # 실물 움직임 — 비상정지 장치 손에 들고, 저속부터

검출 모델(RF-DETR · torch)은 가상환경 ~/.venvs/yolo 에만 있다 → 노드를 그 python 으로 띄운다 (python:=...).
ROS 패키지 경로는 source 한 환경변수(PYTHONPATH)를 그대로 쓴다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    a = lambda k, v, d: DeclareLaunchArgument(k, default_value=v, description=d)  # noqa: E731
    c = LaunchConfiguration
    return LaunchDescription([
        a("armed", "false", "true 면 speedl 을 실제로 보냄"),
        a("python", os.path.expanduser("~/.venvs/yolo/bin/python"), "torch · rfdetr 가 있는 python"),
        a("model_path", "", "비우면 robot.yaml camera_scan.model_path"),
        a("config", "", "비우면 설치된 config/robot.yaml"),
        a("robot_ns", "/dsr01", "두산 이름공간"),
        a("look_before_order", "true", "주문 전 관찰 자세(camera_scan.observe_posx)로"),
        a("ui", "true", "화면 (http://localhost:8100)"),
        Node(package="packing_looping", executable="node", name="packing_looping", output="screen",
             prefix=c("python"),
             parameters=[{"world": "real", "armed": c("armed"), "model_path": c("model_path"), "config": c("config"),
                          "robot_ns": c("robot_ns"), "look_before_order": c("look_before_order")}]),
        Node(package="packing_looping", executable="ui", name="looping_ui", output="screen",
             condition=IfCondition(c("ui"))),
    ])
