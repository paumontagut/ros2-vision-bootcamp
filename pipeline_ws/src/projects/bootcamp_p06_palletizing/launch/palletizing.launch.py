"""Simulator with the palletizing world + box_measurer + pallet_planner.

    ros2 launch bootcamp_p06_palletizing palletizing.launch.py
    ros2 launch bootcamp_p06_palletizing palletizing.launch.py strategy:=greedy
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p06_palletizing")
    params = os.path.join(share, "config", "params.yaml")
    world = os.path.join(share, "worlds", "palletizing.yaml")
    sim_launch = os.path.join(get_package_share_directory("bootcamp_sim"), "launch", "sim.launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("strategy", default_value="random_search",
                              description="fifo, greedy, bottom_left or random_search"),
        DeclareLaunchArgument("noise", default_value="0.0", description="pixel noise std (0-255)"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_launch),
                                 launch_arguments={"world": world, "noise": LaunchConfiguration("noise")}.items()),
        Node(package="bootcamp_p06_palletizing", executable="box_measurer", name="box_measurer",
             output="screen", parameters=[params]),
        Node(package="bootcamp_p06_palletizing", executable="pallet_planner", name="pallet_planner",
             output="screen", parameters=[params, {"strategy": LaunchConfiguration("strategy")}]),
    ])
