# ROS2 + Vision + Algorithms · cheat sheet

Notas y código de referencia para una prueba técnica de robótica: un pipeline que une **visión**, **algoritmos** y **ROS 2**.
Todo está en Python (`rclpy`, OpenCV, NumPy), con un paquete equivalente en C++ (`rclcpp`). Probado en ROS 2 Humble con OpenCV 4.5.4 y 5.0.

## Índice

| Archivo | Para qué |
| --- | --- |
| [01_dia_de_la_prueba.md](01_dia_de_la_prueba.md) | Plan del día, preguntas, mapa del pipeline, cómo repartir el tiempo y cerrar |
| [02_ros2_chuleta.md](02_ros2_chuleta.md) | Primitivas, nodos, QoS, executors, parámetros, launch, servicios, acciones, RGBD, mover el robot, TF, trampas de rclpy |
| [03_vision_chuleta.md](03_vision_chuleta.md) | OpenCV: color, contornos, ArUco y PnP, frames de cámara, píxel a mundo, formas, redes y NMS, nubes de puntos |
| [04_algoritmos.md](04_algoritmos.md) | Transformaciones, orden de recogida, asignación, tracking, A*, colocación de cajas, filtros |
| [05_problemas_frecuentes.md](05_problemas_frecuentes.md) | Errores típicos con el mensaje exacto y su solución, secuencia de diagnóstico |
| [06_estructura_paquetes.md](06_estructura_paquetes.md) | Workspace, paquetes Python, C++ y de interfaces: qué es cada archivo y qué pasa si falta |
| [07_control_y_decision.md](07_control_y_decision.md) | `cmd_vel`, visual servoing, PID, máquina de estados, watchdog, filtros, tiempo |
| [08_cpp_rclcpp.md](08_cpp_rclcpp.md) | Nodo en C++, equivalencias con Python, `CMakeLists.txt`, errores de compilación |
| [09_glosario.md](09_glosario.md) | Vocabulario para explicar lo que haces |
| [`snippets/`](snippets) | Funciones sin ROS, listas para copiar, con 29 tests |
| [`templates/`](templates) | Un archivo por patrón de ROS 2, ejecutable tal cual |
| [`tools/`](tools) | Ajustar HSV, guardar fotogramas, sacar imágenes de un rosbag |
| [`pipeline_ws/`](pipeline_ws) | Workspace con 3 paquetes (Python, C++ e interfaces) y 6 nodos de ejemplo |

## Si te piden X, mira Y

| Te piden | Código | Teoría |
| --- | --- | --- |
| Detectar objetos por color y publicar dónde están | [`detector.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/detector.py), `detect_colors()` | [03](03_vision_chuleta.md) |
| Pasar de píxeles a metros sobre una mesa | [`planner.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/planner.py), `plane_homography()` | [03 De píxel a mundo](03_vision_chuleta.md) |
| Pose 3D de un marcador y llevarla a `base_link` | [`aruco_pose.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/aruco_pose.py), `marker_pose()` | [03 ArUco](03_vision_chuleta.md) |
| Posición 3D con cámara de profundidad | [`rgbd_locator.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/rgbd_locator.py) | [02 Sincronizar RGBD](02_ros2_chuleta.md) |
| Seguir un objeto o acercarse a él | [`follower.py`](pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/follower.py), `FollowerLogic` | [07](07_control_y_decision.md) |
| Ir a un punto con `cmd_vel` | `go_to_point()` en [`control_utils.py`](snippets/control_utils.py), [`fake_robot.py`](templates/fake_robot.py) para probar | [07](07_control_y_decision.md) |
| Mandar un goal a Nav2 o MoveIt | [`action_example.py`](templates/action_example.py) (mismo patrón de cliente) | [02 Mover el robot](02_ros2_chuleta.md) |
| Un servicio para activar o configurar algo | [`service_example.py`](templates/service_example.py), `SetTarget` en `follower.py` | [02](02_ros2_chuleta.md) |
| Un mensaje o servicio propio | [`bootcamp_interfaces/`](pipeline_ws/src/bootcamp_interfaces) | [06 Paquete de interfaces](06_estructura_paquetes.md) |
| Decidir el orden de recogida o asignar objetos | `nearest_first`, `greedy_route`, `optimal_assignment` en [`algo_utils.py`](snippets/algo_utils.py) | [04](04_algoritmos.md) |
| Colocar cajas en un área (paletizado) | `place_rectangles` en [`algo_utils.py`](snippets/algo_utils.py) | [04](04_algoritmos.md) |
| Planificar un camino en una rejilla | `astar` en [`algo_utils.py`](snippets/algo_utils.py) | [04](04_algoritmos.md) |
| Seguir objetos entre fotogramas | `CentroidTracker`, `KalmanCV2D` | [04](04_algoritmos.md), [07](07_control_y_decision.md) |
| Hacerlo en C++ | [`bootcamp_cpp/`](pipeline_ws/src/bootcamp_cpp) | [08](08_cpp_rclcpp.md) |
| Trabajar con un rosbag | [`bag_to_images.py`](tools/bag_to_images.py), [`hsv_tuner.py`](tools/hsv_tuner.py) | [02 use_sim_time](02_ros2_chuleta.md) |

## El workspace de ejemplo

```
pipeline_ws/src/
├── bootcamp_interfaces/   (ament_cmake)   msg/Blob.msg, msg/BlobArray.msg, srv/SetTarget.srv
├── bootcamp_pipeline/     (ament_python)  6 nodos + 5 launch + params.yaml
└── bootcamp_cpp/          (ament_cmake)   color_detector en C++ + launch
```

| Nodo | Entra | Sale |
| --- | --- | --- |
| `image_publisher` | archivo, carpeta, webcam o escena sintética (`colors`, `aruco`) | `/camera/image_raw`, `/camera/camera_info`, `/camera/depth/image_raw` |
| `detector` | `/camera/image_raw` | `/detections` (PoseArray), `/blobs` (BlobArray propio), `/detector/debug_image` |
| `planner` | `/detections` | `/target` (PointStamped en metros), `/target_marker` (RViz) |
| `aruco_pose` | imagen + `CameraInfo` | `/aruco/pose`, `/aruco/pose_base`, TF `aruco_<id>`, `/aruco/debug_image` |
| `follower` | `/blobs` | `/cmd_vel`, `/follower/state`, servicio `/follower/set_target` |
| `rgbd_locator` | imagen + profundidad + `CameraInfo` (sincronizados) | `/objects/points`, `/objects/nearest`, `/objects/nearest_base` |
| `color_detector` (C++) | `/camera/image_raw` | `/cpp/centroid`, `/cpp/debug_image` |

```
image_publisher ──/camera/image_raw──▶ detector ──/detections──▶ planner ──/target──▶ (robot)
       │                                  ├──/blobs──▶ follower ──/cmd_vel──▶ (robot)
       │                                  └──/detector/debug_image (rqt_image_view)
       ├──/camera/camera_info──▶ aruco_pose ──/aruco/pose_base
       └──/camera/depth/image_raw──▶ rgbd_locator ──/objects/nearest_base
```

### Compilar y arrancar

```bash
cd pipeline_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch bootcamp_pipeline pipeline.launch.py                 # color → planner
ros2 launch bootcamp_pipeline pipeline.launch.py image_path:=/ruta/a/imagen.png
ros2 launch bootcamp_pipeline aruco.launch.py                    # marcador → pose en base_link
ros2 launch bootcamp_pipeline follower.launch.py target_label:=blue
ros2 launch bootcamp_pipeline rgbd.launch.py                     # profundidad → punto 3D
ros2 launch bootcamp_cpp cpp_detector.launch.py                  # detector en C++
ros2 run rqt_image_view rqt_image_view                           # ver las imágenes de debug
```

Con una cámara real: `use_fake_camera:=false` y, si el topic es otro, un remapping en el launch.

**Si los nodos mueren al arrancar con `_ARRAY_API not found`**, hay un NumPy 2 instalado con pip que tapa el del sistema. Haz `export PYTHONNOUSERSITE=1` antes del `source` (ver [05](05_problemas_frecuentes.md)).

## Tests

```bash
cd snippets && python3 -m unittest test_snippets      # 29 tests, sin ROS
```

Incluyen visión (color, ArUco, PnP contra una pose conocida, formas, plantillas, NMS), algoritmos y control. También comprueban que las copias de los módulos dentro del paquete ROS (`vision.py`, `algo.py`, `control.py`) son idénticas a las de `snippets/`. Si editas una, copia el archivo a la otra ubicación.

## Las 5 reglas del día

1. Leer todo el enunciado y preguntar antes de tocar código.
2. Dividir: recibir imagen → detectar → algoritmo → publicar.
3. Algo funcionando pronto (antes de comer) y mejorarlo después.
4. Comprobar cada pieza con `ros2 topic echo` / `rqt_image_view` antes de seguir.
5. Pensar en voz alta. Explicar qué haces y por qué.
