"""Project 07: simulator with the maze world + map_builder + grid_planner (+ RViz optional).

    ros2 launch bootcamp_p07_navigation navigation.launch.py
    ros2 launch bootcamp_p07_navigation navigation.launch.py rviz:=true
Then: ros2 topic echo /nav/state   and   ros2 run rqt_image_view rqt_image_view /nav/debug
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("bootcamp_p07_navigation")
    params = os.path.join(share, "config", "params.yaml")
    world = os.path.join(share, "worlds", "maze.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=world, description="world YAML path"),
        DeclareLaunchArgument("rviz", default_value="false", description="open RViz with Map, Path and Odometry"),
        # sim_world directly (not sim.launch.py) to set top_view_extent to the maze area
        Node(package="bootcamp_sim", executable="sim_world", name="sim_world", output="screen",
             parameters=[{"world": LaunchConfiguration("world"),
                          "top_view_extent": [-0.5, 4.5, -2.5, 2.5]}]),
        Node(package="bootcamp_p07_navigation", executable="map_builder", name="map_builder",
             parameters=[params], output="screen"),
        Node(package="bootcamp_p07_navigation", executable="grid_planner", name="grid_planner",
             parameters=[params], output="screen"),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", os.path.join(share, "config", "navigation.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
