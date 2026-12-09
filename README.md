# ROS2 + Vision + Algorithms · cheat sheet

Personal notes for a one-day robotics bootcamp: a pipeline that connects **vision**, an **algorithm** and **ROS2**.
Everything is in Python (`rclpy`, OpenCV, NumPy).

## Índice

| Archivo | Para qué |
| --- | --- |
| [01_dia_de_la_prueba.md](01_dia_de_la_prueba.md) | Plan del día, cómo empezar, qué preguntar, cómo repartir el tiempo |
| [02_ros2_chuleta.md](02_ros2_chuleta.md) | Workspace, paquetes, nodos, topics, parámetros, launch, sincronizar RGBD, mover el robot (cmd_vel, acciones, Nav2), TF, QoS, comandos |
| [03_vision_chuleta.md](03_vision_chuleta.md) | OpenCV: color, contornos, centroides, ArUco, profundidad, píxel a mundo |
| [04_algoritmos.md](04_algoritmos.md) | Transformaciones, A*, asignación, tracking, ordenar y empaquetar |
| [05_problemas_frecuentes.md](05_problemas_frecuentes.md) | Errores típicos y cómo arreglarlos rápido |
| [`snippets/`](snippets) | Funciones listas para copiar (visión y algoritmos), probadas sin ROS |
| [`pipeline_ws/`](pipeline_ws) | Paquete ROS2 completo de ejemplo: imagen → detector → planner |

## El pipeline de referencia

```
image_publisher ──/camera/image_raw──▶ detector ──/detections──▶ planner ──/target──▶ (robot)
                                          └──/detector/debug_image (para rqt_image_view)
```

Arrancarlo:

```bash
cd pipeline_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch bootcamp_pipeline pipeline.launch.py image_path:=/ruta/a/imagen.png
ros2 run rqt_image_view rqt_image_view   # en otra terminal (con source)
```

## Las 5 reglas del día

1. Leer todo el enunciado y preguntar antes de tocar código.
2. Dividir: recibir imagen → detectar → algoritmo → publicar.
3. Algo funcionando pronto (antes de comer) y mejorarlo después.
4. Comprobar cada pieza con `ros2 topic echo` / `rqt_image_view` antes de seguir.
5. Pensar en voz alta. Explicar qué haces y por qué.
