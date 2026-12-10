"""Demo del seguidor visual: cámara falsa -> detector -> follower -> /cmd_vel.

Ejecutar:
    ros2 launch bootcamp_pipeline follower.launch.py target_label:=blue
        target_label:=blue   color que sigue el follower desde el arranque
Ver resultados:
    ros2 topic echo /follower/state      # SEARCH, CENTER, APPROACH, DONE
    ros2 topic echo /cmd_vel             # velocidades que se mandarían al robot

No incluye camera_tf.launch.py porque el follower trabaja en píxeles y no necesita TF.
Las explicaciones generales de un launch están en pipeline.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory  # [TÍPICO]
from launch import LaunchDescription             # [BASE]
from launch.actions import DeclareLaunchArgument  # [TÍPICO]
from launch.conditions import IfCondition        # [TÍPICO]
from launch.substitutions import LaunchConfiguration  # [TÍPICO]
from launch_ros.actions import Node              # [BASE]


def generate_launch_description():               # [BASE]
    # Ruta al YAML instalado (install/bootcamp_pipeline/share/bootcamp_pipeline/config/params.yaml)
    params = os.path.join(get_package_share_directory("bootcamp_pipeline"), "config", "params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_camera", default_value="true"),  # [TÍPICO]
        DeclareLaunchArgument("target_label", default_value="red"),      # [TÍPICO]
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
             parameters=[params], condition=IfCondition(LaunchConfiguration("use_fake_camera")), output="screen"),
        Node(package="bootcamp_pipeline", executable="detector", name="detector", parameters=[params], output="screen"),
        Node(package="bootcamp_pipeline", executable="follower", name="follower",
             # el argumento de launch pisa el target_label del YAML porque va después en la lista
             parameters=[params, {"target_label": LaunchConfiguration("target_label")}], output="screen"),
    ])
