"""통합 테스트: 가짜 인지 · DB · 제어 + 진짜 계획 노드를 한 번에 띄운다.

  ros2 launch integration_mock mock_all.launch.py
  ros2 launch integration_mock mock_all.launch.py fail_at:=2 fail_reason:=GRASP_FAILED   # 부분 재계획 시험
  ros2 launch integration_mock mock_all.launch.py with_planner:=false                   # 계획 노드는 따로 띄울 때

다른 터미널에서 주문 보내기:
  ros2 run integration_mock fake_order --text "상자 1호에 적재 해줘"
  (음성 노드 · UI 도 그대로 같이 쓸 수 있다: ros2 run voice_processing voice_order / ros2 run ui web_ui)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    planner_cfg = os.path.join(get_package_share_directory("packing_planner"), "config", "planner.yaml")
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("with_planner", default_value="true"),
        DeclareLaunchArgument("publish_inventory", default_value="true"),
        DeclareLaunchArgument("step_sec", default_value="0.5"),
        DeclareLaunchArgument("fail_at", default_value="0"),
        DeclareLaunchArgument("fail_reason", default_value="GRASP_FAILED"),
        DeclareLaunchArgument("out_dir", default_value="~/.ros/integration_mock_db"),
        Node(package="integration_mock", executable="mock_perception", name="mock_perception", output="screen",
             parameters=[{"publish_inventory": arg("publish_inventory")}]),
        Node(package="integration_mock", executable="mock_db", name="mock_db", output="screen",
             parameters=[{"out_dir": arg("out_dir")}]),
        Node(package="integration_mock", executable="mock_control", name="mock_control", output="screen",
             parameters=[{"step_sec": arg("step_sec"), "fail_at": arg("fail_at"),
                          "fail_reason": arg("fail_reason")}]),
        Node(package="packing_planner", executable="planner", name="planner", output="screen",
             parameters=[planner_cfg], condition=IfCondition(arg("with_planner"))),
    ])
