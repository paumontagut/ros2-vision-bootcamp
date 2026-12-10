# El simulador del repo (`bootcamp_sim`)

Un simulador pequeño, hecho para practicar visión con ROS 2 en lazo cerrado sin Gazebo: un robot diferencial con una cámara (color, profundidad y `CameraInfo`) en un mundo con cajas de colores, marcadores ArUco y cintas transportadoras. Arranca en un segundo y lo usan todos los [proyectos](../projects/).

![RViz con el simulador](img/captura_rviz.png)

*Captura real: el simulador con `aruco_pose` y `detector`. A la izquierda la imagen de la cámara y la de debug (con los ejes del marcador dibujados). En 3D, los frames TF, el rastro de la odometría y la posición real de los objetos.*

## Arrancar

```bash
export PYTHONNOUSERSITE=1 && source /opt/ros/humble/setup.bash
cd pipeline_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch bootcamp_sim sim.launch.py                    # mundo "arena"
ros2 launch bootcamp_sim sim.launch.py world:=table        # mesa vista desde arriba
ros2 launch bootcamp_sim sim.launch.py world:=conveyor     # cinta transportadora
ros2 launch bootcamp_sim sim.launch.py rviz:=true          # abre RViz ya configurado
ros2 launch bootcamp_sim sim.launch.py viewer:=true        # abre rqt_image_view con la vista cenital
ros2 launch bootcamp_sim sim.launch.py world:=/ruta/a/mi_mundo.yaml noise:=4.0
```

Moverlo a mano:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"
ros2 run teleop_twist_keyboard teleop_twist_keyboard      # si está instalado: con el teclado
```

Si deja de recibir `/cmd_vel` durante 0,5 s, el robot se para solo (watchdog).

## Qué publica

| Topic / servicio | Tipo | Contenido |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` (bgr8) | La imagen de la cámara, 640x480 a 15 Hz |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | K ideal (sin distorsión), mismo stamp que la imagen |
| `/camera/depth/image_raw` | `sensor_msgs/Image` (16UC1, mm) | Profundidad **alineada** con la imagen de color. 0 = sin dato |
| `/odom` | `nav_msgs/Odometry` | Pose del robot a 50 Hz. Es perfecta (es la verdad), así que no hay deriva |
| `/sim/top_view` | `sensor_msgs/Image` | Vista cenital con objetos, robot, rastro y campo de visión (5 Hz, solo si alguien la mira) |
| `/sim/ground_truth` | `visualization_msgs/MarkerArray` | Posición real de los objetos, en `odom`, para RViz |
| `/cmd_vel` (entrada) | `geometry_msgs/Twist` | `linear.x` y `angular.z` |
| `/sim/reset` | `std_srvs/Trigger` | Vuelve a cargar el mundo (robot y objetos a su posición inicial) |

TF: `odom → base_link` (dinámico), `base_link → camera_link → camera_optical_frame` (estáticos, salen del montaje de la cámara del YAML).

La vista cenital, en `rqt_image_view`:

![Vista cenital](img/captura_rqt_image_view.png)

Y el grafo real de nodos con `rqt_graph` (simulador más `aruco_pose` y `detector`):

![rqt_graph](img/captura_rqt_graph.png)

## Los mundos (YAML)

Unidades: metros y radianes. El frame del mundo es `odom` (x, y en el suelo, z arriba).

```yaml
floor: checker                 # checker (cuadros de 0,5 m), plain o conveyor
conveyor_y: [-0.25, 0.25]      # solo con floor: conveyor (banda de la cinta en y)
camera:                        # cámara montada en el robot
  width: 640
  height: 480
  fx: 500.0                    # focal en píxeles (más = más zoom)
  fy: 500.0
  mount_x: 0.10                # posición de camera_link en base_link (m)
  mount_z: 0.30
  pitch: 0.25                  # rad, positivo mira hacia abajo. 1.5708 = cenital
robot: {x: 0.0, y: 0.0, yaw: 0.0}
top_view: {extent: [-1.0, 4.0, -2.5, 2.5], px_per_m: 120}   # opcional: zona y resolución de /sim/top_view
objects:
  - {name: red_box, kind: box, x: 1.5, y: 0.3, yaw: 0.3, size: [0.20, 0.20, 0.20], color: red}
  - {name: marker_7, kind: aruco, x: 3.0, y: 0.0, yaw: 3.14159, size: [0.15, 0, 0], marker_id: 7, z_center: 0.30}
  - {name: belt_box, kind: box, x: -0.9, y: 0.1, size: [0.1, 0.1, 0.06], color: blue, vx: 0.1, wrap_x: [-1.0, 1.0]}
  - {name: walker, kind: box, x: 1.0, y: 0.0, size: [0.2, 0.2, 0.4], color: red, path: [[1, 0], [2, 1], [1, 2]], speed: 0.3}
```

- **Cajas** (`kind: box`): `size` = largo (en su x), ancho y alto. Colores: red, green, blue, yellow, orange, white, black, gray.
- **Marcadores** (`kind: aruco`): diccionario `DICT_4X4_50`. `size[0]` es el lado del cuadrado negro (el borde blanco se añade). `yaw` es hacia dónde mira el marcador: `3.14159` mira hacia -x, es decir, hacia un robot que está en el origen. `z_center` es la altura de su centro.
- **Movimiento**: `vx`, `vy` con `wrap_x` para una cinta sin fin, o `path` + `speed` para recorrer waypoints en bucle (el objeto gira hacia donde va).
- **Cámara fija** (mesa, cinta): pon `pitch: 1.5708` y `mount_z` alto, y no mandes `/cmd_vel`. `base_link` hace de origen de la mesa.

Mundos incluidos: [`arena`](../pipeline_ws/src/bootcamp_sim/worlds/arena.yaml), [`table`](../pipeline_ws/src/bootcamp_sim/worlds/table.yaml), [`conveyor`](../pipeline_ws/src/bootcamp_sim/worlds/conveyor.yaml). Cada proyecto trae los suyos en su paquete.

## Usarlo sin ROS (para pruebas y figuras)

El núcleo, [`sim_core.py`](../pipeline_ws/src/bootcamp_sim/bootcamp_sim/sim_core.py), solo usa NumPy y OpenCV. Sirve para probar algoritmos en un bucle de Python normal, mucho más rápido que lanzar nodos, y es lo que usan los `solve_offline.py` de los proyectos:

```python
import sys, cv2, yaml
sys.path.insert(0, "pipeline_ws/src/bootcamp_sim")
from bootcamp_sim.sim_core import world_from_dict, render, top_view, world_to_optical, optical_to_world

world = world_from_dict(yaml.safe_load(open("pipeline_ws/src/bootcamp_sim/worlds/arena.yaml")))
for step in range(100):
    img, depth_mm = render(world)            # lo que vería la cámara ahora
    v, w = my_controller(img, depth_mm)      # tu lógica (función tuya que devuelve v, w)
    world.robot.command(v, w)
    world.step(0.1)                          # avanza 0,1 s el robot y los objetos
cv2.imwrite("top.png", top_view(world))
```

Funciones útiles para comprobar resultados contra la verdad:
- `world_to_optical(world, puntos_mundo)` y `optical_to_world(world, puntos_opticos)`: pasan entre el mundo y el frame óptico de la cámara en su pose actual.
- `world.find("red_box")`: el objeto real, con su `x`, `y` y `yaw`.
- `world.camera.K`: la matriz de intrínsecos.

## Cómo funciona por dentro (por si te preguntan)

- **Suelo**: por cada píxel se lanza un rayo desde la cámara y se interseca con el plano `z = 0` (sección 6.B de [fundamentos](10_fundamentos.md#6-de-un-píxel-a-metros-los-cuatro-métodos)). Se calcula cada 2 píxeles y se escala, porque es suave.
- **Cajas**: se proyectan sus 8 esquinas con el modelo pinhole y se pintan las caras con un z-buffer (la más cercana gana).
- **Marcadores**: se proyectan sus 4 esquinas y la imagen del marcador se deforma con una homografía (`warpPerspective`).
- **Profundidad**: el z-buffer en milímetros, como una RealSense con `aligned_depth_to_color`.
- **Robot**: modelo uniciclo, `x += v·cos(θ)·dt`, `y += v·sin(θ)·dt`, `θ += w·dt`, con límites de velocidad.

Precisión medida: un ArUco de 15 cm visto en ángulo a 1,8 m sale con 3 mm de error de posición. Visto exactamente de frente, el error sube a unos 2 cm a 1,5 m por la ambigüedad de PnP con marcadores planos ([03_vision.md](03_vision.md#pose-de-un-marcador-pnp)). Un punto del suelo retroproyectado con la profundidad cae en el plano con menos de 2 mm de error. Los tests están en [`test/test_sim_core.py`](../pipeline_ws/src/bootcamp_sim/test/test_sim_core.py).

Limitaciones. No hay sombras, ni oclusiones parciales perfectas entre caras, ni física de choques (el robot atraviesa las cajas). Es para practicar percepción y control, no dinámica.
