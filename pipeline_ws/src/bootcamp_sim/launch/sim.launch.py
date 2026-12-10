"""Solo el simulador. Tus nodos van en otra terminal o en tu propio launch.

Ejecutar:
    ros2 launch bootcamp_sim sim.launch.py                       # mundo arena
    ros2 launch bootcamp_sim sim.launch.py world:=table          # o una ruta a tu propio YAML
    ros2 launch bootcamp_sim sim.launch.py viewer:=true          # abre también rqt_image_view con la vista cenital
    ros2 launch bootcamp_sim sim.launch.py rviz:=true            # abre también RViz con rviz/sim.rviz
    ros2 launch bootcamp_sim sim.launch.py noise:=8.0            # ruido de píxel para probar la robustez

    Formato: ros2 launch <paquete> <archivo> [argumento:=valor ...]. El archivo se busca en
    install/bootcamp_sim/share/bootcamp_sim/ (setup.py lo copia ahí con data_files).

Cómo funciona un launch en Python (las dos fases, por qué LaunchConfiguration se evalúa tarde, y las
alternativas con FindPackageShare o en XML) está explicado en bootcamp_pipeline/launch/pipeline.launch.py.

Para usarlo desde tu propio launch:
    IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory("bootcamp_sim"), "launch", "sim.launch.py")),
        launch_arguments={"world": "table"}.items())
"""

import os

from ament_index_python.packages import get_package_share_directory  # [TÍPICO] ruta a install/<pkg>/share/<pkg>

from launch import LaunchDescription             # [BASE]
from launch.actions import DeclareLaunchArgument  # [TÍPICO]
from launch.conditions import IfCondition        # [TÍPICO]
from launch.substitutions import LaunchConfiguration  # [TÍPICO] valor de un argumento, se resuelve al ejecutar
from launch_ros.actions import Node              # [BASE] acción que arranca un nodo


def generate_launch_description():               # [BASE] la función que llama ros2 launch
    return LaunchDescription([
        # [TÍPICO] DeclareLaunchArgument(nombre, default_value=texto, description=texto)
        DeclareLaunchArgument("world", default_value="arena", description="world name or YAML path"),
        DeclareLaunchArgument("noise", default_value="0.0", description="pixel noise std (0-255)"),
        DeclareLaunchArgument("viewer", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        # [BASE] El simulador. Los parámetros se pasan como diccionario cuyos valores son sustituciones:
        # launch_ros los resuelve al ejecutar y los interpreta como YAML ("0.0" llega como double, que es
        # el tipo que declara el nodo). Por eso el default de noise es "0.0" y no "0".
        Node(package="bootcamp_sim", executable="sim_world", name="sim_world", output="screen",
             parameters=[{"world": LaunchConfiguration("world"), "noise": LaunchConfiguration("noise")}]),
        # [EXTRA] Visor de imágenes. arguments son argumentos de línea de comandos del ejecutable:
        # rqt_image_view acepta el topic a mostrar como primer argumento.
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/sim/top_view"],
             condition=IfCondition(LaunchConfiguration("viewer"))),  # solo si viewer:=true
        # [EXTRA] RViz con una configuración guardada. "-d archivo.rviz" carga esa configuración
        # (displays, Fixed Frame...). La ruta se construye en la fase de carga con get_package_share_directory.
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(
             get_package_share_directory("bootcamp_sim"), "rviz", "sim.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
