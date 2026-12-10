"""Pipeline de color: cámara falsa -> detector -> planner, más las TF de la cámara.

Este es el launch de referencia del paquete. Aquí se explica todo con detalle y los demás launch
solo comentan lo que cambia.

Ejecutar:
    ros2 launch bootcamp_pipeline pipeline.launch.py
    ros2 launch bootcamp_pipeline pipeline.launch.py image_path:=/ruta/img.png
    ros2 launch bootcamp_pipeline pipeline.launch.py use_fake_camera:=false   # ya hay una cámara real publicando
    ros2 launch bootcamp_pipeline pipeline.launch.py --show-args               # lista los argumentos y sus valores por defecto

    Formato: ros2 launch <paquete> <archivo> [nombre:=valor ...]. El archivo se busca en
    install/bootcamp_pipeline/share/bootcamp_pipeline/ (por eso setup.py lo copia ahí con data_files).
    Los argumentos nombre:=valor llegan a los DeclareLaunchArgument de abajo.

CÓMO FUNCIONA UN LAUNCH EN PYTHON
    ros2 launch importa este archivo y llama a generate_launch_description(). La función NO arranca
    nada: devuelve una descripción (una lista de "acciones") y después el sistema de launch la ejecuta.
    Por eso hay dos momentos distintos:
      1. Al cargar el archivo se ejecuta el Python normal (os.path.join, get_package_share_directory...).
      2. Al ejecutar la descripción se resuelven las "sustituciones" (LaunchConfiguration, FindPackageShare...),
         que son marcadores cuyo valor aún no se conoce en el momento 1. El valor de un argumento como
         image_path solo existe cuando el launch ya ha leído la línea de comandos.
    Consecuencia práctica: no puedes hacer `if LaunchConfiguration("use_fake_camera") == "true":` en Python,
    porque en el momento 1 es un objeto, no un texto. Para eso existen condition=IfCondition(...) y similares.

ALTERNATIVAS QUE VERÁS EN OTROS SITIOS
    Rutas:  aquí get_package_share_directory("pkg") (de ament_index_python) devuelve la ruta como texto
            al momento, y se une con os.path.join. Es simple y se puede imprimir para depurar. La otra forma,
            muy común en la documentación nueva, es todo con sustituciones:
                from launch.substitutions import PathJoinSubstitution
                from launch_ros.substitutions import FindPackageShare
                params = PathJoinSubstitution([FindPackageShare("bootcamp_pipeline"), "config", "params.yaml"])
            Hace lo mismo pero se evalúa tarde. Hace falta cuando la ruta depende de un argumento del launch.
    Formato: un launch también se puede escribir en XML o YAML. El equivalente de un nodo en XML:
                <launch>
                  <arg name="use_fake_camera" default="true"/>
                  <node pkg="bootcamp_pipeline" exec="detector" name="detector" output="screen">
                    <param from="$(find-pkg-share bootcamp_pipeline)/config/params.yaml"/>
                  </node>
                </launch>
            Python es lo más usado en ROS 2 y permite lógica (bucles, diccionarios), por eso se usa aquí.
"""

import os                                        # os.path.join para construir rutas

from ament_index_python.packages import get_package_share_directory  # [TÍPICO] ruta a install/<pkg>/share/<pkg>
from launch import LaunchDescription             # [BASE] el contenedor de acciones que se devuelve
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # [TÍPICO] argumentos e incluir otros launch
from launch.conditions import IfCondition        # [TÍPICO] lanzar una acción solo si algo es "true"
from launch.launch_description_sources import PythonLaunchDescriptionSource  # [TÍPICO] para incluir un launch .py
from launch.substitutions import LaunchConfiguration  # [TÍPICO] el valor de un argumento, resuelto tarde
from launch_ros.actions import Node              # [BASE] acción que arranca un nodo de ROS 2 (no es la Node de rclpy)


def generate_launch_description():               # [BASE] nombre obligatorio, ros2 launch busca esta función
    # Ruta real, por ejemplo .../install/bootcamp_pipeline/share/bootcamp_pipeline.
    # Si el paquete no está compilado o no hiciste source, lanza PackageNotFoundError.
    share = get_package_share_directory("bootcamp_pipeline")  # [TÍPICO]
    params = os.path.join(share, "config", "params.yaml")      # [TÍPICO] el YAML instalado, no el de src/
    # LaunchConfiguration("nombre") es un marcador del valor del argumento "nombre". Se guarda en variables
    # solo para no repetirlo abajo.
    image_path = LaunchConfiguration("image_path")
    use_fake_camera = LaunchConfiguration("use_fake_camera")

    # La lista se ejecuta en orden, pero los nodos arrancan en paralelo: el orden NO garantiza que uno
    # esté listo antes que otro. Si eso importa, cada nodo debe esperar a sus datos por sí mismo.
    return LaunchDescription([
        # [TÍPICO] DeclareLaunchArgument(nombre, default_value=texto, description=texto).
        # Los valores siempre son texto. Sin default_value el argumento es obligatorio en la línea de comandos.
        DeclareLaunchArgument("image_path", default_value="", description="file, folder, webcam index or empty"),
        DeclareLaunchArgument("use_fake_camera", default_value="true"),
        # [TÍPICO] Incluir otro launch, como si sus acciones estuvieran aquí. Ese launch declara sus propios
        # argumentos (cam_x, cam_z...) con valores por defecto, y también se pueden pasar desde la línea de
        # comandos de este, porque los argumentos de launch se comparten con los incluidos.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, "launch", "camera_tf.launch.py"))),
        Node(
            package="bootcamp_pipeline",         # [BASE] paquete donde está el ejecutable
            executable="image_publisher",        # [BASE] nombre de entry_points en setup.py (en C++, el nombre de add_executable)
            name="image_publisher",              # [BUENA] sustituye el nombre que el nodo puso en super().__init__().
                                                 # Debe coincidir con la clave del params.yaml.
            # [TÍPICO] Lista de fuentes de parámetros: rutas a YAML y diccionarios. Se aplican en orden,
            # así que el diccionario (que va después) gana sobre el YAML. Los valores pueden ser sustituciones.
            parameters=[params, {"source": image_path}],
            condition=IfCondition(use_fake_camera),  # [TÍPICO] solo arranca si el argumento vale "true" (o "1")
            # [BUENA] "screen" muestra la salida del nodo en esta terminal. Con el valor por defecto ("log")
            # la salida estándar va solo al archivo de log en ~/.ros/log/ y te pierdes los print().
            output="screen",
        ),
        Node(
            package="bootcamp_pipeline",
            executable="detector",
            name="detector",
            parameters=[params],
            output="screen",
            # [TÍPICO] remappings=[(topic_del_código, topic_real)] renombra topics sin tocar el código.
            # Equivale en ros2 run a: --ros-args -r /camera/image_raw:=/their/camera/topic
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
