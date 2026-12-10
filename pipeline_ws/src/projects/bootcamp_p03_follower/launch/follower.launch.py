"""Simulator with the follow world (moving red box, orange cabinet, crossing blue box) + the follower.

    ros2 launch bootcamp_p03_follower follower.launch.py
    ros2 launch bootcamp_p03_follower follower.launch.py controller:=p distance_mode:=size
    ros2 launch bootcamp_p03_follower follower.launch.py viewer:=true    # rqt_image_view on the debug image
Then: ros2 topic echo /follower/state   and   ros2 run rqt_image_view rqt_image_view /sim/top_view

sim_world is started directly (not through sim.launch.py) to give it a top view
extent that covers the whole loop of the target.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p03_follower")
    params = os.path.join(share, "config", "params.yaml")
    world = os.path.join(share, "worlds", "follow.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=world, description="world YAML path"),
        DeclareLaunchArgument("noise", default_value="3.0", description="pixel noise std (0-255)"),
        DeclareLaunchArgument("controller", default_value="pi", description="p | pi | p_dz_sat"),
        DeclareLaunchArgument("distance_mode", default_value="depth", description="size | depth"),
        DeclareLaunchArgument("viewer", default_value="false"),
        Node(package="bootcamp_sim", executable="sim_world", name="sim_world", output="screen",
             parameters=[{"world": LaunchConfiguration("world"), "noise": LaunchConfiguration("noise"),
                          "top_view_extent": [-1.0, 5.5, -1.5, 4.0]}]),
        Node(package="bootcamp_p03_follower", executable="follower", name="follower", output="screen",
             parameters=[params, {"controller": LaunchConfiguration("controller"),
                                  "distance_mode": LaunchConfiguration("distance_mode")}]),
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/follower/debug_image"],
             condition=IfCondition(LaunchConfiguration("viewer"))),
    ])
