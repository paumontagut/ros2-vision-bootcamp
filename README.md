# ROS 2 + Visión + Algoritmos · bootcamp práctico

Referencia de estudio y caja de herramientas para pruebas técnicas de robótica, con un pipeline que une **visión**, **algoritmos** y **ROS 2**. Teoría explicada desde cero, proyectos resueltos con resultados medidos, código probado para copiar y un simulador para practicar en lazo cerrado.

Todo en Python (`rclpy`, OpenCV, NumPy), con un paquete equivalente en C++. Probado en ROS 2 Humble con OpenCV 4.5.4 y 5.0.

![RViz con el simulador del repo](docs/img/captura_rviz.png)

**¿Primera vez aquí?** Empieza por la [ruta de estudio](docs/00_ruta_de_estudio.md). Tiene un plan de 30 y de 90 minutos y una autoevaluación.

## Qué hay

| Carpeta | Qué encuentras |
| --- | --- |
| [`docs/`](docs) | Guías: qué es cada cosa, por qué y cómo se hace |
| [`projects/`](projects/README.md) | 7 problemas típicos de prueba resueltos de principio a fin, con figuras y métricas reales |
| [`snippets/`](snippets) | Funciones sin ROS para copiar (visión, algoritmos, control), con tests |
| [`templates/`](templates) | Un archivo por patrón de ROS 2, ejecutable tal cual |
| [`tools/`](tools) | Ajustar HSV, guardar imágenes, sacar imágenes de un rosbag, comprobar enlaces |
| [`pipeline_ws/`](pipeline_ws) | Workspace de ROS 2: simulador, nodos de ejemplo, C++, interfaces y un paquete por proyecto |

## Guías

| # | Guía | Para |
| --- | --- | --- |
| 00 | [Ruta de estudio](docs/00_ruta_de_estudio.md) | Por dónde empezar, mapa del repo, autoevaluación |
| 01 | [El día de la prueba](docs/01_dia_de_la_prueba.md) | Qué preguntar, cómo repartir el tiempo, cómo cerrar |
| 02 | [ROS 2](docs/02_ros2.md) | Nodos, QoS, executors, parámetros, launch, servicios, acciones, RGBD, mover el robot, TF, trampas de rclpy |
| 03 | [Visión](docs/03_vision.md) | OpenCV: color, contornos, ArUco y PnP, frames de cámara, píxel a mundo, formas, redes, nubes de puntos |
| 04 | [Algoritmos](docs/04_algoritmos.md) | Transformaciones, orden de recogida, asignación, tracking, A*, colocación, filtros |
| 05 | [Control y decisión](docs/05_control.md) | `cmd_vel`, visual servoing, PID, máquina de estados, watchdog, tiempo |
| 06 | [Estructura de paquetes](docs/06_estructura_paquetes.md) | Workspace y paquetes Python, C++ e interfaces: qué es cada archivo |
| 07 | [C++ (rclcpp)](docs/07_cpp.md) | Nodo en C++, equivalencias con Python, `CMakeLists.txt` |
| 08 | [Problemas frecuentes](docs/08_problemas_frecuentes.md) | Mensajes de error exactos y su solución, secuencia de diagnóstico |
| 09 | [Glosario](docs/09_glosario.md) | Vocabulario para explicar lo que haces |
| 10 | [Fundamentos](docs/10_fundamentos.md) | Frames, transformaciones, cuaterniones, cámara pinhole, píxel a metros, control, ruido. Con figuras |
| 11 | [El simulador](docs/11_simulador.md) | Cómo usar `bootcamp_sim` y crear tus mundos |
| 12 | [Herramientas visuales](docs/12_herramientas_visuales.md) | RViz, rqt_image_view, rqt_graph, rqt_plot, rqt_reconfigure, rosbag |

## Proyectos resueltos

Cada proyecto tiene el enunciado como te lo darían, cómo pensarlo en los primeros 10 minutos, la arquitectura de nodos, la solución paso a paso, resultados medidos contra la verdad del simulador, cómo ejecutarlo (con y sin ROS), variantes, errores típicos y preguntas de entrevista. El [índice de proyectos](projects/README.md) los enseña con una imagen y su nivel de dificultad.

| # | Proyecto | Practica |
| --- | --- | --- |
| 01 | [Piezas en una mesa](projects/01_piezas_en_mesa/) | Cámara cenital, píxel a metros (homografía y pinhole), paralaje, orden de recogida |
| 02 | [Docking con ArUco](projects/02_docking_aruco/) | PnP, TF2, punto de aproximación, máquina de estados, lazo cerrado |
| 03 | [Seguidor visual](projects/03_seguidor_visual/) | Distancia por tamaño y por profundidad, P/PI, zona muerta, Kalman en oclusiones |
| 04 | [Punto de agarre RGB-D](projects/04_punto_de_agarre_rgbd/) | Sincronizar color y profundidad, nube de puntos, pose de agarre en `base_link` |
| 05 | [Cinta transportadora](projects/05_cinta_transportadora/) | Tracking con ids, asignación húngara, velocidad, predecir el instante de recogida |
| 06 | [Paletizado](projects/06_paletizado/) | Medir cajas, colocar rectángulos sin solape, comparar heurísticas |
| 07 | [Navegación en rejilla](projects/07_navegacion_rejilla/) | Mapa de ocupación, inflado, A* de 4 y 8 vecinos, pure pursuit, replanificar |

## Si te piden X, mira Y

| Te piden | Proyecto | Código | Teoría |
| --- | --- | --- | --- |
| Detectar objetos por color y decir dónde están | [01](projects/01_piezas_en_mesa/) | `detect_colors()` en [vision_utils.py](snippets/vision_utils.py), [`detector.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/detector.py) | [03](docs/03_vision.md) |
| Pasar de píxeles a metros sobre una mesa o el suelo | [01](projects/01_piezas_en_mesa/) | `plane_homography()`, [`planner.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/planner.py) | [10, sección 6](docs/10_fundamentos.md#6-de-un-píxel-a-metros-los-cuatro-métodos) |
| Pose 3D de un marcador y llevarla a `base_link` | [02](projects/02_docking_aruco/) | `marker_pose()`, [`aruco_pose.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/aruco_pose.py) | [03 ArUco](docs/03_vision.md#aruco-marcadores) |
| Ir hasta algo y pararse delante | [02](projects/02_docking_aruco/) | `go_to_point()` en [control_utils.py](snippets/control_utils.py) | [05](docs/05_control.md) |
| Seguir un objeto o acercarse a él | [03](projects/03_seguidor_visual/) | `FollowerLogic`, [`follower.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/follower.py) | [05](docs/05_control.md) |
| Posición 3D con cámara de profundidad | [04](projects/04_punto_de_agarre_rgbd/) | [`rgbd_locator.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/rgbd_locator.py) | [02 RGBD](docs/02_ros2.md#sincronizar-imagen-profundidad-y-camerainfo-rgbd) |
| Seguir objetos entre fotogramas o contarlos | [05](projects/05_cinta_transportadora/) | `CentroidTracker`, `KalmanCV2D`, `optimal_assignment` | [04](docs/04_algoritmos.md) |
| Orden de recogida o asignar objetos | [01](projects/01_piezas_en_mesa/), [05](projects/05_cinta_transportadora/) | `nearest_first`, `greedy_route`, `optimal_assignment` | [04](docs/04_algoritmos.md) |
| Colocar cajas en un área (paletizado) | [06](projects/06_paletizado/) | `place_rectangles` en [algo_utils.py](snippets/algo_utils.py) | [04](docs/04_algoritmos.md) |
| Planificar un camino y seguirlo | [07](projects/07_navegacion_rejilla/) | `astar` en [algo_utils.py](snippets/algo_utils.py) | [04](docs/04_algoritmos.md) |
| Mandar un goal a Nav2 o MoveIt | | [`action_example.py`](templates/action_example.py) | [02 Mover el robot](docs/02_ros2.md#mover-el-robot) |
| Un servicio o un mensaje propio | [06](projects/06_paletizado/) | [`service_example.py`](templates/service_example.py), [`bootcamp_interfaces/`](pipeline_ws/src/bootcamp_interfaces) | [06](docs/06_estructura_paquetes.md) |
| Hacerlo en C++ | | [`bootcamp_cpp/`](pipeline_ws/src/bootcamp_cpp) | [07](docs/07_cpp.md) |
| Trabajar con un rosbag | | [`bag_to_images.py`](tools/bag_to_images.py), [`hsv_tuner.py`](tools/hsv_tuner.py) | [12](docs/12_herramientas_visuales.md) |

## Arrancar

```bash
export PYTHONNOUSERSITE=1                # ignora paquetes de ~/.local (ver el aviso de abajo)
cd pipeline_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# cada uno en su terminal (con el export y los dos source de arriba)
ros2 launch bootcamp_sim sim.launch.py rviz:=true                # simulador + RViz
ros2 launch bootcamp_pipeline pipeline.launch.py                 # pipeline de color con cámara falsa
ros2 launch bootcamp_pipeline aruco.launch.py                    # marcador → pose en base_link
ros2 launch bootcamp_cpp cpp_detector.launch.py                  # detector en C++
```

Cada proyecto tiene su propio launch (mira su README). Para ver imágenes, `ros2 run rqt_image_view rqt_image_view`.

**Si los nodos mueren al arrancar con `_ARRAY_API not found`**, hay un NumPy 2 instalado con pip que tapa el del sistema. Por eso el bloque de arriba empieza con `export PYTHONNOUSERSITE=1`, que hay que hacer antes del `source` en cada terminal (ver [08](docs/08_problemas_frecuentes.md)).

## Tests

Desde la raíz del repo (no hace falta ROS):

```bash
export PYTHONNOUSERSITE=1
(cd snippets && python3 -m unittest test_snippets)                        # funciones de visión, algoritmos y control
(cd pipeline_ws/src/bootcamp_sim && python3 -m unittest discover -s test)  # geometría del simulador
for t in projects/*/test_*.py; do python3 "$t"; done                      # los tests de cada proyecto
python3 tools/check_links.py                                              # enlaces de toda la documentación
```

Los paréntesis hacen el `cd` en una subshell, así sigues en la raíz para el siguiente comando.

## Las 5 reglas del día

1. Leer todo el enunciado y preguntar antes de tocar código.
2. Dividir: recibir imagen → detectar → geometría → decidir → actuar.
3. Algo funcionando pronto (antes de comer) y mejorarlo después.
4. Comprobar cada pieza con `ros2 topic echo` y una imagen de debug antes de seguir.
5. Pensar en voz alta. Explicar qué haces y por qué.
