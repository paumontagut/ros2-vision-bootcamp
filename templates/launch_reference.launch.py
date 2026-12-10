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

Qué hace cada comando:
  ros2 launch ./archivo.launch.py
      Lanza el archivo por su ruta. No hace falta paquete ni compilar.
  ros2 launch ./archivo.launch.py ns:=robot1 use_fake_camera:=false
      nombre:=valor da valor a un argumento declarado con DeclareLaunchArgument. Si no lo das,
      se usa su default_value.
  ros2 launch ./archivo.launch.py --show-args
      Lista los argumentos con su descripción y valor por defecto, sin lanzar nada.
  ros2 launch <paquete> <archivo>
      La forma habitual, una vez instalado. Busca <archivo> en cualquier carpeta dentro de
      install/<paquete>/share/<paquete>/ (por eso lo normal es instalarlo en share/<paquete>/launch).

Instalarlo dentro de un paquete Python (setup.py):

    from glob import glob
    import os
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],

  data_files es una lista de pares (carpeta destino, [archivos origen]). colcon build copia
  cada archivo a install/<paquete>/<carpeta destino>/. La tercera línea deja los launch en
  install/<paquete>/share/<paquete>/launch, que es donde mira `ros2 launch <paquete> ...`.
  Si la olvidas, sale el error exacto
      file 'x.launch.py' was not found in the share directory of package '<paquete>' which is at '...'
  glob("launch/*.launch.py") recoge todos los launch de la carpeta, así un archivo nuevo se
  instala solo sin tocar setup.py. os.path.join arma la ruta con el separador correcto.
  Las dos primeras líneas las genera `ros2 pkg create` y son obligatorias. La de resource/
  instala un archivo vacío con el nombre del paquete en el "ament index", que es el registro
  donde ROS 2 busca qué paquetes hay instalados. Sin él, ros2 run y ros2 launch dicen
  "Package '<paquete>' not found". La de package.xml instala la descripción del paquete.
  Ojo, sin --symlink-install los launch se COPIAN, así que tras editarlos hay que volver a
  compilar. Con `colcon build --symlink-install` se instalan como enlaces y basta con guardar.

En un paquete C++ (CMakeLists.txt) es una línea:
    install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

Cómo funciona por dentro:
  Este archivo solo DESCRIBE lo que hay que lanzar. ros2 launch importa el archivo, llama a
  generate_launch_description(), recibe la lista de acciones y luego las procesa una a una.
  Las sustituciones (LaunchConfiguration, PathJoinSubstitution, FindPackageShare...) son
  "valores pendientes" que se resuelven en ese momento, cuando ya se conocen los argumentos.
  Por eso no puedes hacer un if de Python con ellas (dentro de la función todavía no valen
  nada) y se usan condition=IfCondition(...) o PythonExpression.

  DeclareLaunchArgument y LaunchConfiguration van en pareja. La primera declara el argumento
  (nombre, valor por defecto y descripción para --show-args). La segunda lee su valor. Si lees
  con LaunchConfiguration un nombre que nadie declaró ni pasó, falla con
      launch configuration 'nombre' does not exist

Por qué está escrito así y qué alternativas verás en otros sitios:

  FindPackageShare + PathJoinSubstitution (lo que usamos) frente a get_package_share_directory.
    En muchos tutoriales verás la forma de Python directo:

        from ament_index_python.packages import get_package_share_directory
        params_file = os.path.join(get_package_share_directory("bootcamp_pipeline"), "config", "params.yaml")

    Hace lo mismo, pero se ejecuta en el momento en que se carga el archivo. Si el paquete
    no está instalado, falla incluso con --show-args. La versión con sustituciones se
    resuelve al lanzar y puede mezclarse con argumentos (por ejemplo el nombre del paquete
    como LaunchConfiguration). Las dos son correctas.

  Launch en Python (lo que usamos) frente a XML o YAML.
    ROS 2 acepta los tres. Python es el más usado en la documentación y el único que permite
    lógica propia. XML es más corto y se parece a ROS 1. El nodo de abajo en XML sería

        <launch>
          <arg name="rate_hz" default="10.0"/>
          <node pkg="bootcamp_pipeline" exec="detector" name="detector" output="screen">
            <param name="rate_hz" value="$(var rate_hz)"/>
          </node>
        </launch>

  output="screen". Sin él (el valor por defecto es "log") lo que el proceso escribe en stdout,
  por ejemplo un print, solo va al archivo de log en ~/.ros/log. stderr, que es donde van por
  defecto los mensajes de get_logger(), sí sale en pantalla. Con "screen" ves los dos.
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
