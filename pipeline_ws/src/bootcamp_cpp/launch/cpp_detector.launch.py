"""C++ detector fed by the Python fake camera (mixing languages is normal in ROS 2).

    ros2 launch bootcamp_cpp cpp_detector.launch.py
Then: ros2 topic echo /cpp/centroid
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher", output="screen"),
        Node(package="bootcamp_cpp", executable="color_detector", name="color_detector", output="screen",
             parameters=[{"h_min": 0, "h_max": 10, "min_area": 300.0}]),
    ])
