"""Simulator with the table_pieces world + pieces_locator.

    ros2 launch bootcamp_p01_piezas pieces.launch.py
    ros2 launch bootcamp_p01_piezas pieces.launch.py method:=pinhole order:=color
    ros2 launch bootcamp_p01_piezas pieces.launch.py height_correction:=false noise:=8.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p01_piezas")
    sim_launch = os.path.join(get_package_share_directory("bootcamp_sim"), "launch", "sim.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "table_pieces.yaml")),
        DeclareLaunchArgument("noise", default_value="0.0", description="pixel noise std (0-255)"),
        DeclareLaunchArgument("method", default_value="homography", description="homography | pinhole"),
        DeclareLaunchArgument("order", default_value="greedy", description="nearest | greedy | color | greedy_2opt"),
        DeclareLaunchArgument("height_correction", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={"world": LaunchConfiguration("world"), "noise": LaunchConfiguration("noise")}.items(),
        ),
        Node(
            package="bootcamp_p01_piezas", executable="pieces_locator", name="pieces_locator", output="screen",
            parameters=[
                os.path.join(share, "config", "params.yaml"),
                {   # launch arguments override the YAML
                    "method": LaunchConfiguration("method"),
                    "order": LaunchConfiguration("order"),
                    "height_correction": ParameterValue(LaunchConfiguration("height_correction"), value_type=bool),
                },
            ],
        ),
    ])
