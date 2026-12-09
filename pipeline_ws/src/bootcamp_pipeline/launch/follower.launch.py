"""Visual follower demo: fake camera -> detector -> follower -> /cmd_vel.

    ros2 launch bootcamp_pipeline follower.launch.py target_label:=blue
Then: ros2 topic echo /follower/state   and   ros2 topic echo /cmd_vel
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("bootcamp_pipeline"), "config", "params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_camera", default_value="true"),
        DeclareLaunchArgument("target_label", default_value="red"),
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
             parameters=[params], condition=IfCondition(LaunchConfiguration("use_fake_camera")), output="screen"),
        Node(package="bootcamp_pipeline", executable="detector", name="detector", parameters=[params], output="screen"),
        Node(package="bootcamp_pipeline", executable="follower", name="follower",
             parameters=[params, {"target_label": LaunchConfiguration("target_label")}], output="screen"),
    ])
