# CMakeLists.txt de un paquete SOLO de interfaces (mensajes y servicios propios).
#
# Por qué un paquete aparte y en CMake: en ROS 2 (Humble) los .msg/.srv/.action solo se pueden generar
# con ament_cmake, aunque luego los use un nodo de Python. Separarlos en su propio paquete es la buena
# práctica oficial: el paquete de Python (ament_python) y el de C++ dependen de este y no hay ciclos.
#
# Qué ocurre al compilar (colcon build): rosidl lee cada .msg/.srv y genera código en C, C++ y Python,
# más el "typesupport" (la serialización para DDS). Todo se instala en install/bootcamp_interfaces/:
#   include/bootcamp_interfaces/...                     cabeceras C++ (blob.hpp...)
#   lib/python3.10/site-packages/bootcamp_interfaces/   módulo Python (from bootcamp_interfaces.msg import Blob)
#   share/bootcamp_interfaces/msg/Blob.msg              la definición, para ros2 interface show
#
# Después de compilar hay que hacer `source install/setup.bash` (otra vez, si es la primera vez que
# existe el paquete) para que Python y C++ encuentren lo generado.

# [BASE] Versión mínima de CMake. 3.8 es la que pone `ros2 pkg create`. Humble trae 3.22, así que no limita.
cmake_minimum_required(VERSION 3.8)
# [BASE] Nombre del proyecto. Debe coincidir con <name> de package.xml. Crea la variable ${PROJECT_NAME}.
project(bootcamp_interfaces)

# [BASE] find_package busca un paquete ya instalado y carga sus funciones y variables.
# REQUIRED hace que la compilación pare con error si no lo encuentra (en vez de seguir y fallar más tarde).
find_package(ament_cmake REQUIRED)               # [BASE] el sistema de compilación de ROS 2 sobre CMake
find_package(rosidl_default_generators REQUIRED)  # [BASE] trae rosidl_generate_interfaces() (los generadores de código)
find_package(std_msgs REQUIRED)                  # [TÍPICO] hace falta porque BlobArray usa std_msgs/Header

# [BASE] Genera el código de cada interfaz.
#   ${PROJECT_NAME}          nombre del "target" que se crea. Por convención, el del paquete.
#   "msg/Blob.msg" ...       rutas relativas a esta carpeta. TODAS las interfaces deben estar listadas.
#                            Si un archivo no está aquí, no se genera y en Python sale
#                            ImportError: cannot import name 'X' from 'bootcamp_interfaces.msg'.
#   DEPENDENCIES std_msgs    paquetes de interfaces que usan tus mensajes (std_msgs por Header,
#                            geometry_msgs si usaras Point...). Si falta, la generación falla al no
#                            encontrar std_msgs/Header.
# Alternativa habitual: guardar la lista en una variable con file(GLOB ...) o set(msg_files ...) y pasar
# ${msg_files}. Listarlos a mano es lo que hace la documentación oficial y deja claro qué se genera.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Blob.msg"
  "msg/BlobArray.msg"
  "srv/SetTarget.srv"
  DEPENDENCIES std_msgs
)

# [BASE] Los paquetes que hagan find_package(bootcamp_interfaces) reciben también rosidl_default_runtime
# (las librerías que necesita el código generado para funcionar). Lo pide la documentación oficial.
ament_export_dependencies(rosidl_default_runtime)
# [BASE] Siempre la última línea. Instala package.xml, genera los archivos de configuración de CMake para
# que otros paquetes encuentren este, y crea la marca en el ament index
# (share/ament_index/resource_index/packages/bootcamp_interfaces). Por eso un paquete CMake no necesita
# la carpeta resource/ que sí necesita uno de Python. Si falta, ros2 no encuentra el paquete.
ament_package()
