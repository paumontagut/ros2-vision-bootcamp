"""Simulator with the docking world + the docking node.

    ros2 launch bootcamp_p02_docking docking.launch.py
    ros2 launch bootcamp_p02_docking docking.launch.py viewer:=true    # rqt_image_view on the debug image
Then: ros2 topic echo /docking/state   and   ros2 run rqt_image_view rqt_image_view /sim/top_view

The sim_world node is started directly (not through sim.launch.py) to give it a
top view extent that includes the far wall at x = 4.6 m.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p02_docking")
    params = os.path.join(share, "config", "params.yaml")
    world = os.path.join(share, "worlds", "docking.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=world, description="world YAML path"),
        DeclareLaunchArgument("viewer", default_value="false"),
        DeclareLaunchArgument("target_id", default_value="7"),
        Node(package="bootcamp_sim", executable="sim_world", name="sim_world", output="screen",
             parameters=[{"world": LaunchConfiguration("world"),
                          "top_view_extent": [-0.8, 5.0, -3.0, 3.0]}]),
        Node(package="bootcamp_p02_docking", executable="docking", name="docking", output="screen",
             parameters=[params, {"target_id": LaunchConfiguration("target_id")}]),
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/docking/debug_image"],
             condition=IfCondition(LaunchConfiguration("viewer"))),
    ])
