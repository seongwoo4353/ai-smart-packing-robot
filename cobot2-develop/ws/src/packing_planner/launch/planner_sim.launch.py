"""시험용: planner + 가짜 인지 + 가짜 /pack 서버 (인지 · 제어 노드가 생기기 전 흐름 시험).

  ros2 launch packing_planner planner_sim.launch.py
  ros2 launch packing_planner planner_sim.launch.py fail_at:=1 fail_reason:=IK_FAILED   # 재계획 흐름 확인

음성(voice_processing)과 UI(ros2 run ui web_ui)는 따로 실행한다. UI 의 '선반 위 수량' 입력이 가짜 인지로 들어간다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("packing_planner"), "config", "planner.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("fail_at", default_value="-1", description="가짜 /pack 이 실패할 물건 순번 (0부터, -1 = 실패 없음)"),
        DeclareLaunchArgument("fail_reason", default_value="GRASP_FAILED",
                              description="GRASP_FAILED | PLACE_OFFSET | IK_FAILED | OUT_OF_REACH"),
        Node(package="packing_planner", executable="planner", name="planner", parameters=[config], output="screen"),
        Node(package="packing_planner", executable="fake_perception", name="fake_perception", output="screen"),
        Node(package="packing_planner", executable="fake_pack", name="fake_pack", output="screen",
             parameters=[{"fail_at": LaunchConfiguration("fail_at"),
                          "fail_reason": LaunchConfiguration("fail_reason")}]),
    ])
