"""계획 → 제어 시뮬레이션.

  # 1) RViz 만 (로봇 없이)
  ros2 launch pack_control_sim pack_sim.launch.py
  # 2) 두산 virtual 로봇 (먼저 다른 터미널에서 두산 에뮬레이터 + RViz)
  #    ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609 host:=127.0.0.1
  ros2 launch pack_control_sim pack_sim.launch.py backend:=dsr rviz:=false
  # 주문 보내기 (다른 터미널)
  ros2 run pack_control_sim send_order

with_planner:=true 이면 planner + 가짜 인지(fake_perception, 4종 1개씩)를 같이 띄운다.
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
    rviz_cfg = os.path.join(get_package_share_directory("pack_control_sim"), "rviz", "pack_sim.rviz")
    backend = LaunchConfiguration("backend")
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="rviz", description="rviz | dsr"),
        DeclareLaunchArgument("rviz", default_value="true", description="RViz 띄우기 (dsr 쪽 RViz 를 쓰면 false)"),
        DeclareLaunchArgument("with_planner", default_value="true", description="planner + fake_perception 같이 실행"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        Node(package="pack_control_sim", executable="pack_sim_server", name="pack_sim_server", output="screen",
             parameters=[{"backend": backend, "base_frame": LaunchConfiguration("base_frame")}]),
        Node(package="packing_planner", executable="planner", name="planner", output="screen",
             parameters=[planner_cfg], condition=IfCondition(LaunchConfiguration("with_planner"))),
        Node(package="packing_planner", executable="fake_perception", name="fake_perception", output="screen",
             condition=IfCondition(LaunchConfiguration("with_planner"))),
        Node(package="rviz2", executable="rviz2", name="rviz2", arguments=["-d", rviz_cfg],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
