import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("packing_planner"), "config", "planner.yaml")
    return LaunchDescription([
        Node(package="packing_planner", executable="planner",
             name="planner", parameters=[config], output="screen"),
    ])
