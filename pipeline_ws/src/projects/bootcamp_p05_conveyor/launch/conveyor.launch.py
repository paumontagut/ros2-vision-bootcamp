"""Simulator with the dense conveyor world + conveyor_tracker.

    ros2 launch bootcamp_p05_conveyor conveyor.launch.py
    ros2 launch bootcamp_p05_conveyor conveyor.launch.py tracker:=centroid
    ros2 launch bootcamp_p05_conveyor conveyor.launch.py world:=conveyor pick_line_x:=0.95
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p05_conveyor")
    params = os.path.join(share, "config", "params.yaml")
    dense = os.path.join(share, "worlds", "conveyor_dense.yaml")
    sim_launch = os.path.join(get_package_share_directory("bootcamp_sim"), "launch", "sim.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=dense, description="world name or YAML path"),
        DeclareLaunchArgument("tracker", default_value="kalman"),
        DeclareLaunchArgument("pick_line_x", default_value="1.25"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch),
                                 launch_arguments={"world": LaunchConfiguration("world")}.items()),
        Node(package="bootcamp_p05_conveyor", executable="conveyor_tracker", name="conveyor_tracker",
             parameters=[params, {"tracker": LaunchConfiguration("tracker"),
                                  "pick_line_x": LaunchConfiguration("pick_line_x")}],
             output="screen"),
    ])
