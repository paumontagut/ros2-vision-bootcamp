"""Demo RGBD: cámara falsa con profundidad -> rgbd_locator (sincronizado), más las TF de la cámara.

Ejecutar:
    ros2 launch bootcamp_pipeline rgbd.launch.py
Ver resultados:
    ros2 topic echo /objects/nearest_base    # el objeto más cercano en base_link

Las explicaciones generales de un launch están en pipeline.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory  # [TÍPICO]
from launch import LaunchDescription             # [BASE]
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # [TÍPICO]
from launch.conditions import IfCondition        # [TÍPICO]
from launch.launch_description_sources import PythonLaunchDescriptionSource  # [TÍPICO]
from launch.substitutions import LaunchConfiguration  # [TÍPICO]
from launch_ros.actions import Node              # [BASE]


def generate_launch_description():               # [BASE]
    share = get_package_share_directory("bootcamp_pipeline")
    params = os.path.join(share, "config", "params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_camera", default_value="true"),  # [TÍPICO]
        # [TÍPICO] TF de la cámara, necesarias para pasar el punto de camera_optical_frame a base_link
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "camera_tf.launch.py"))),
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
             # True es un bool de Python: en un diccionario de parámetros no hace falta texto
             parameters=[params, {"publish_depth": True}],
             condition=IfCondition(LaunchConfiguration("use_fake_camera")), output="screen"),
        Node(package="bootcamp_pipeline", executable="rgbd_locator", name="rgbd_locator",
             parameters=[params], output="screen"),
    ])
