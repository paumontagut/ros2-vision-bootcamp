# CMakeLists.txt de un paquete C++ de ROS 2 (build_type ament_cmake en package.xml).
#
# Qué hace colcon build con este archivo: llama a CMake para configurar, compila con make (o ninja)
# en build/bootcamp_cpp/ y después ejecuta las reglas install() de abajo, que copian el resultado a
# install/bootcamp_cpp/. ros2 run y ros2 launch solo miran en install/, nunca en build/ ni en src/.
#
# Estructura típica en tres pasos: 1) encontrar dependencias, 2) compilar ejecutables, 3) instalar.

# [BASE] Versión mínima de CMake (la que pone `ros2 pkg create`).
cmake_minimum_required(VERSION 3.8)
# [BASE] Nombre del proyecto. Debe coincidir con <name> de package.xml. Define ${PROJECT_NAME}.
project(bootcamp_cpp)

# [BUENA] Avisos del compilador extra (de la plantilla oficial). Solo si el compilador es GCC o Clang.
#   -Wall -Wextra   activan casi todos los avisos útiles (variables sin usar, comparaciones raras...)
#   -Wpedantic      avisa de extensiones que no son C++ estándar
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Encontrar cada dependencia (las mismas que aparecen como <depend> en package.xml).
#    find_package carga la configuración de un paquete instalado (rutas de cabeceras, librerías...).
#    REQUIRED: si no se encuentra, CMake para con error en vez de fallar más tarde al compilar.
#    Si falta una línea aquí pero usas su #include, el error sale al compilar: "fatal error: ... No such file".
find_package(ament_cmake REQUIRED)        # [BASE] el sistema de compilación de ROS 2
find_package(rclcpp REQUIRED)             # [BASE] la librería de ROS 2 para C++
find_package(sensor_msgs REQUIRED)        # [TÍPICO]
find_package(geometry_msgs REQUIRED)      # [TÍPICO]
find_package(cv_bridge REQUIRED)          # [TÍPICO]
# OpenCV no es un paquete de ROS. COMPONENTS core imgproc pide solo esos módulos (enlaza menos).
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 2. Un add_executable por nodo y después enlazar sus dependencias.
# [BASE] add_executable(nombre fuentes...). El nombre es el que usarás en `ros2 run bootcamp_cpp color_detector`
# y en Node(executable="color_detector") de un launch. Equivale a una línea de entry_points en Python.
add_executable(color_detector src/color_detector.cpp)
# [BUENA] Compilar con C++17 (necesario por __has_include). PUBLIC propaga el requisito a quien enlace este target.
target_compile_features(color_detector PUBLIC cxx_std_17)
# [TÍPICO] ament_target_dependencies(target paquetes...) añade de una vez las cabeceras, librerías y
# definiciones que exporta cada paquete de ROS. Es la forma de los tutoriales oficiales de Humble.
# Alternativa que verás en código más nuevo (en versiones recientes ament_target_dependencies está
# marcada como obsoleta) es enlazar los targets de CMake directamente:
#   target_link_libraries(color_detector PUBLIC rclcpp::rclcpp ${sensor_msgs_TARGETS}
#                         ${geometry_msgs_TARGETS} cv_bridge::cv_bridge)
ament_target_dependencies(color_detector rclcpp sensor_msgs geometry_msgs cv_bridge)
# [TÍPICO] OpenCV se enlaza con el comando estándar de CMake. ${OpenCV_LIBS} es la lista de librerías que
# rellenó find_package(OpenCV), y como son targets importados también aportan las rutas de cabeceras.
target_link_libraries(color_detector ${OpenCV_LIBS})

# 3. Instalar.
# [BASE] Copia el ejecutable a install/bootcamp_cpp/lib/bootcamp_cpp/. Esa ruta no es casual: es justo
# donde busca `ros2 run <paquete> <ejecutable>` (en lib/<paquete>/ de cada prefijo de AMENT_PREFIX_PATH).
# Por eso DESTINATION es lib/${PROJECT_NAME} y no bin/. Si falta esta línea, el paquete compila sin
# error pero ros2 run responde "No executable found".
install(TARGETS color_detector DESTINATION lib/${PROJECT_NAME})
# [TÍPICO] Copia la carpeta launch entera a install/bootcamp_cpp/share/bootcamp_cpp/launch/, donde la
# busca `ros2 launch bootcamp_cpp ...`. Es el equivalente de data_files en setup.py.
# Ojo: "launch" sin barra final copia la carpeta. "launch/" copiaría solo su contenido directamente en share/.
# Con varias carpetas: install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}).
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# [BASE] Siempre la última línea. Instala package.xml, crea la marca del paquete en el ament index
# (share/ament_index/resource_index/packages/bootcamp_cpp, el equivalente del resource/ de Python) y
# genera los archivos para que otros paquetes puedan hacer find_package(bootcamp_cpp).
ament_package()
