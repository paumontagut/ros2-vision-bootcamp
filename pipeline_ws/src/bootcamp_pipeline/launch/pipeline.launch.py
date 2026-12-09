"""Starts the full pipeline.

    ros2 launch bootcamp_pipeline pipeline.launch.py
    ros2 launch bootcamp_pipeline pipeline.launch.py image_path:=/path/img.png
    ros2 launch bootcamp_pipeline pipeline.launch.py use_fake_camera:=false   # real camera already publishing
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
    image_path = LaunchConfiguration("image_path")
    use_fake_camera = LaunchConfiguration("use_fake_camera")

    return LaunchDescription([
        DeclareLaunchArgument("image_path", default_value="", description="file, folder, webcam index or empty"),
        DeclareLaunchArgument("use_fake_camera", default_value="true"),
        Node(
            package="bootcamp_pipeline",
            executable="image_publisher",
            name="image_publisher",
            parameters=[params, {"source": image_path}],
            condition=IfCondition(use_fake_camera),
            output="screen",
        ),
        Node(
            package="bootcamp_pipeline",
            executable="detector",
            name="detector",
            parameters=[params],
            output="screen",
            # remappings=[("/camera/image_raw", "/their/camera/topic")],
        ),
        Node(
            package="bootcamp_pipeline",
            executable="planner",
            name="planner",
            parameters=[params],
            output="screen",
        ),
    ])
