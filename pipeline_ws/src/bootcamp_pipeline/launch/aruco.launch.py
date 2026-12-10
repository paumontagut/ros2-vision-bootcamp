"""Demo de pose ArUco: cámara falsa con un marcador en movimiento -> aruco_pose, más las TF de la cámara.

Ejecutar:
    ros2 launch bootcamp_pipeline aruco.launch.py
    ros2 launch bootcamp_pipeline aruco.launch.py use_fake_camera:=false marker_size:=0.05
        use_fake_camera:=false  no arranca image_publisher (se usa una cámara real que ya publica)
        marker_size:=0.05       lado del marcador en metros, pasa al parámetro del nodo
Ver resultados:
    ros2 topic echo /aruco/pose_base                              # imprime cada mensaje del topic
    ros2 run rqt_image_view rqt_image_view /aruco/debug_image     # ventana con la imagen (el argumento elige el topic)

Las explicaciones generales de un launch (cuándo se evalúa cada cosa, alternativas con FindPackageShare
o XML) están en pipeline.launch.py. Aquí solo se comenta lo nuevo.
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
    share = get_package_share_directory("bootcamp_pipeline")  # install/bootcamp_pipeline/share/bootcamp_pipeline
    params = os.path.join(share, "config", "params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_camera", default_value="true"),  # [TÍPICO]
        # description sale en `ros2 launch bootcamp_pipeline aruco.launch.py --show-args`
        DeclareLaunchArgument("marker_size", default_value="0.1", description="black square side in meters"),
        # [TÍPICO] incluye las TF de la cámara (base_link -> camera_link -> camera_optical_frame)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "camera_tf.launch.py"))),
        Node(package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",
             # el diccionario va después del YAML, así que scene = "aruco" gana sobre lo que diga el YAML
             parameters=[params, {"scene": "aruco"}],
             condition=IfCondition(LaunchConfiguration("use_fake_camera")), output="screen"),
        Node(package="bootcamp_pipeline", executable="aruco_pose", name="aruco_pose",
             # Un argumento de launch es texto ("0.1"). Al pasarlo como parámetro, launch_ros lo interpreta
             # como YAML, así que "0.1" llega como double, que es el tipo que declaró el nodo.
             # Si alguien pasa marker_size:=1 llegaría como int y el nodo fallaría por tipo: usa 1.0.
             parameters=[params, {"marker_size": LaunchConfiguration("marker_size")}], output="screen"),
    ])
