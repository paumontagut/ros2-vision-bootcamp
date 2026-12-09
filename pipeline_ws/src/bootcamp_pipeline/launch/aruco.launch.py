"""ArUco pose demo: fake camera with a moving marker -> aruco_pose, plus camera TFs.

    ros2 launch bootcamp_pipeline aruco.launch.py
    ros2 launch bootcamp_pipeline aruco.launch.py use_fake_camera:=false marker_size:=0.05
Then: ros2 topic echo /aruco/pose_base   and   ros2 run rqt_image_view rqt_image_view /aruco/debug_image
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
        DeclareLaunchArgument("marker_size", default_value="0.1", description="black square side in meters"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "camera_tf.launch.py"))),
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
             parameters=[params, {"scene": "aruco"}],
             condition=IfCondition(LaunchConfiguration("use_fake_camera")), output="screen"),
        Node(package="bootcamp_pipeline", executable="aruco_pose", name="aruco_pose",
             parameters=[params, {"marker_size": LaunchConfiguration("marker_size")}], output="screen"),
    ])
