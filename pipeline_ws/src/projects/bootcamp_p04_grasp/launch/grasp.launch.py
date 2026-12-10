"""Project 04: simulator with boxes seen by a tilted RGB-D camera + grasp_detector.

    ros2 launch bootcamp_p04_grasp grasp.launch.py
    ros2 run rqt_image_view rqt_image_view /grasp/debug_image
    ros2 topic echo /grasp/poses --once
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p04_grasp")
    sim_share = get_package_share_directory("bootcamp_sim")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "grasp_boxes.yaml"),
                              description="world YAML path"),
        DeclareLaunchArgument("viewer", default_value="false", description="open rqt_image_view on the top view"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim_share, "launch", "sim.launch.py")),
            launch_arguments={"world": LaunchConfiguration("world"),
                              "viewer": LaunchConfiguration("viewer")}.items()),
        Node(package="bootcamp_p04_grasp", executable="grasp_detector", name="grasp_detector",
             parameters=[os.path.join(share, "config", "params.yaml")], output="screen"),
    ])
