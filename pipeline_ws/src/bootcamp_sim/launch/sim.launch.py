"""Simulator alone. Add your nodes in another terminal or in your own launch.

    ros2 launch bootcamp_sim sim.launch.py                       # world arena
    ros2 launch bootcamp_sim sim.launch.py world:=table          # or a path to your own YAML
    ros2 launch bootcamp_sim sim.launch.py viewer:=true          # also opens rqt_image_view on the top view
    ros2 launch bootcamp_sim sim.launch.py rviz:=true            # also opens RViz with rviz/sim.rviz
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="arena", description="world name or YAML path"),
        DeclareLaunchArgument("noise", default_value="0.0", description="pixel noise std (0-255)"),
        DeclareLaunchArgument("viewer", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="bootcamp_sim", executable="sim_world", name="sim_world", output="screen",
             parameters=[{"world": LaunchConfiguration("world"), "noise": LaunchConfiguration("noise")}]),
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/sim/top_view"],
             condition=IfCondition(LaunchConfiguration("viewer"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(
             get_package_share_directory("bootcamp_sim"), "rviz", "sim.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
