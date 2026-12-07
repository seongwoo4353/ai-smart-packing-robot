"""시스템 점검 노드.

  ros2 launch system_check system_check.launch.py                 # config/real.yaml
  ros2 launch system_check system_check.launch.py profile:=mock   # config/mock.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    profile = LaunchConfiguration("profile").perform(context)
    cfg = os.path.join(get_package_share_directory("system_check"), "config", f"{profile}.yaml")
    if not os.path.exists(cfg):
        raise RuntimeError(f"설정 파일 없음: {cfg} (profile 은 real 또는 mock)")
    return [Node(package="system_check", executable="system_check", name="system_check",
                 parameters=[cfg], output="screen")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="real", description="real / mock"),
        OpaqueFunction(function=_node),
    ])
