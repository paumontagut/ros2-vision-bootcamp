"""Referencia de launch: todas las funciones que puedes necesitar, en un solo sitio.

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no hay archivo de launch. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los launch reales lo tienen.
  [BUENA]     Buena práctica. Funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

La versión mínima de este patrón son solo las líneas [BASE] (lanzar un nodo):

    from launch import LaunchDescription
    from launch_ros.actions import Node

    def generate_launch_description():
        return LaunchDescription([
            Node(package="bootcamp_pipeline", executable="detector"),
        ])

Ejecutar:  ros2 launch ./launch_reference.launch.py               (un launch se puede lanzar por ruta)
           ros2 launch ./launch_reference.launch.py ns:=robot1 use_fake_camera:=false
           ros2 launch ./launch_reference.launch.py --show-args    (lista los argumentos)

Dentro de un paquete, ponlo en launch/ e instálalo desde setup.py (data_files)
o CMakeLists.txt (install(DIRECTORY launch ...)). Luego, ros2 launch <pkg> <archivo>.

Ojo, este archivo solo DESCRIBE lo que hay que lanzar. Nada se ejecuta al construir la
lista. Las sustituciones (LaunchConfiguration, PathJoinSubstitution...) se resuelven
después, cuando ros2 launch la procesa. Por eso no puedes hacer un if de Python con ellas.
"""

from launch import LaunchDescription            # [BASE] la lista de acciones que devuelve el archivo
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            LogInfo, TimerAction)  # [TÍPICO] DeclareLaunchArgument e Include. [EXTRA] el resto
from launch.conditions import IfCondition, UnlessCondition  # [TÍPICO] lanzar algo solo si se cumple una condición
from launch.launch_description_sources import PythonLaunchDescriptionSource  # [TÍPICO] para incluir otro .launch.py
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression  # [TÍPICO] valores que se resuelven al lanzar
from launch_ros.actions import Node, PushRosNamespace  # [BASE] Node. [TÍPICO] PushRosNamespace
from launch_ros.substitutions import FindPackageShare  # [TÍPICO] la carpeta share/ de un paquete instalado


def generate_launch_description():              # [BASE] ros2 launch busca una función con este nombre exacto
    # LaunchConfiguration(nombre) es el valor de un argumento. Se lee al lanzar, no aquí.
    ns = LaunchConfiguration("ns")              # [TÍPICO]
    use_fake = LaunchConfiguration("use_fake_camera")  # [TÍPICO]
    rate = LaunchConfiguration("rate_hz")       # [TÍPICO]

    # Ruta a un archivo instalado por un paquete (funciona tras colcon build y source).
    # PathJoinSubstitution([partes]) las une con "/". FindPackageShare(paquete) da .../share/paquete.
    params_file = PathJoinSubstitution([FindPackageShare("bootcamp_pipeline"), "config", "params.yaml"])  # [BUENA] nunca rutas absolutas a mano

    return LaunchDescription([                  # [BASE] las acciones se procesan en este orden (los procesos arrancan en paralelo)
        # 1. Argumentos: ros2 launch ... nombre:=valor
        # DeclareLaunchArgument(nombre, default_value=valor por defecto, description=texto de --show-args).
        DeclareLaunchArgument("ns", default_value="", description="namespace for all nodes"),  # [TÍPICO]
        DeclareLaunchArgument("use_fake_camera", default_value="true"),  # [TÍPICO] los valores siempre son texto
        DeclareLaunchArgument("rate_hz", default_value="10.0"),          # [TÍPICO]
        DeclareLaunchArgument("use_sim_time", default_value="false", description="true with Gazebo or bag --clock"),  # [BUENA]
        # LogInfo(msg=...) imprime al lanzar. La lista mezcla texto y sustituciones y se concatena.
        LogInfo(msg=["launching with namespace '", ns, "'"]),  # [EXTRA]

        # 2. Incluir otro archivo de launch pasándole argumentos.
        IncludeLaunchDescription(               # [TÍPICO]
            # PythonLaunchDescriptionSource(ruta del .launch.py que se incluye).
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("bootcamp_pipeline"), "launch", "camera_tf.launch.py"])),
            # launch_arguments: pares (nombre, valor), como si los pasaras con nombre:=valor.
            launch_arguments={"cam_z": "0.6"}.items(),  # [TÍPICO]
        ),

        # 3. Grupo: namespace y varios nodos. Los topics sin / al principio reciben el namespace.
        # GroupAction([acciones]) limita a su interior lo que se cambie dentro (aquí, el namespace).
        GroupAction([                           # [TÍPICO]
            PushRosNamespace(ns),               # [TÍPICO] pone el namespace a todos los nodos del grupo. "" no cambia nada
            Node(                               # [BASE]
                package="bootcamp_pipeline", executable="image_publisher", name="image_publisher",  # [BASE] package y executable. [BUENA] name
                # parámetros: un YAML y valores sueltos (si se repiten, gana el último de la lista)
                parameters=[params_file, {"rate_hz": rate, "use_sim_time": LaunchConfiguration("use_sim_time")}],  # [TÍPICO]
                condition=IfCondition(use_fake),             # [TÍPICO] solo si use_fake_camera es true
                output="screen",                             # [BUENA] ver sus logs en la terminal
            ),
            Node(                               # [BASE]
                package="bootcamp_pipeline", executable="detector", name="detector",  # [BASE] package y executable. [BUENA] name
                parameters=[params_file],       # [TÍPICO]
                # remapping (topic que usa el código, topic que lee de verdad). Cambia el segundo,
                # por ejemplo ("/camera/image_raw", "/camera/color/image_raw") para una RealSense.
                remappings=[("/camera/image_raw", "/camera/image_raw")],  # [TÍPICO] aquí no cambia nada, es para copiar
                # Argumentos de línea de comandos del ejecutable. Desde --ros-args son de ROS (aquí, nivel de log).
                arguments=["--ros-args", "--log-level", "info"],  # [EXTRA] en Humble también existe ros_arguments=[...]
                respawn=True, respawn_delay=2.0,             # [EXTRA] reiniciarlo 2 s después si se cae
                output="screen",                             # [BUENA]
            ),
        ]),

        # 4. Condiciones con expresiones.
        # UnlessCondition(x) es lo contrario de IfCondition(x). Las dos esperan "true" o "false" (o 1 y 0).
        LogInfo(msg="real camera mode: make sure the driver is running", condition=UnlessCondition(use_fake)),  # [EXTRA]
        # PythonExpression([partes]) une las partes en un texto y lo evalúa con Python al lanzar.
        LogInfo(msg="high rate!", condition=IfCondition(PythonExpression([rate, " > 20.0"]))),  # [EXTRA]

        # 5. Retrasar algo (por ejemplo, esperar a que arranque un driver).
        # TimerAction(period=segundos, actions=[acciones a lanzar pasado ese tiempo]).
        TimerAction(period=3.0, actions=[LogInfo(msg="3 s after start")]),  # [EXTRA]

        # 6. Ejecutar cualquier comando (aquí, listar los topics cuando todo está arriba).
        # ExecuteProcess(cmd=[programa y sus argumentos, uno por elemento]).
        TimerAction(period=4.0, actions=[ExecuteProcess(cmd=["ros2", "topic", "list"], output="screen")]),  # [EXTRA]
    ])
