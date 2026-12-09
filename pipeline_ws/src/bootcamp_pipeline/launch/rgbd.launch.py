"""RGBD demo: fake camera with depth -> rgbd_locator (synchronized), plus camera TFs.

    ros2 launch bootcamp_pipeline rgbd.launch.py
Then: ros2 topic echo /objects/nearest_base
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_pipeline")
    params = os.path.join(share, "config", "params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_camera", default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "camera_tf.launch.py"))),
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
             parameters=[params, {"publish_depth": True}],
             condition=IfCondition(LaunchConfiguration("use_fake_camera")), output="screen"),
        Node(package="bootcamp_pipeline", executable="rgbd_locator", name="rgbd_locator",
             parameters=[params], output="screen"),
    ])
