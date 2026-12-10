# Herramientas visuales: RViz, rqt y rosbag

Ver lo que pasa es la mitad del trabajo. Con una imagen de debug y RViz encuentras en un minuto fallos que leyendo números te llevarían una hora. Todas las capturas de esta guía son reales, tomadas con el [simulador](11_simulador.md).

| Herramienta | Para qué | Cómo se abre |
| --- | --- | --- |
| `rqt_image_view` | Ver cualquier topic de imagen (la cámara, tu imagen de debug) | `ros2 run rqt_image_view rqt_image_view /topic` |
| RViz | Ver en 3D: TF, poses, marcadores, nubes de puntos, mapas, caminos | `rviz2` o `rviz2 -d config.rviz` |
| `rqt_graph` | Ver qué nodos hay y quién habla con quién | `ros2 run rqt_graph rqt_graph` |
| `rqt_plot` | Dibujar campos numéricos en el tiempo (errores, velocidades) | `ros2 run rqt_plot rqt_plot` |
| `rqt_reconfigure` | Cambiar parámetros en vivo con una interfaz | `ros2 run rqt_reconfigure rqt_reconfigure` |
| `rqt_console` | Ver y filtrar los logs de todos los nodos | `ros2 run rqt_console rqt_console` |
| `rqt_topic` | Lista de topics con tipo, frecuencia y último valor | `ros2 run rqt_topic rqt_topic` |
| `ros2 bag` | Grabar y reproducir topics para repetir un fallo | `ros2 bag record`, `ros2 bag play` |

En esta máquina no están instalados PlotJuggler, `rqt_tf_tree` ni `image_view`. Si los necesitas: `sudo apt install ros-$ROS_DISTRO-plotjuggler-ros` (y para el árbol TF usa `ros2 run tf2_tools view_frames`).

## rqt_image_view

![rqt_image_view](img/captura_rqt_image_view.png)

- Elige el topic en el desplegable de arriba a la izquierda. El botón de refrescar actualiza la lista.
- **Publica siempre una imagen de debug** desde tu nodo de visión, con lo detectado dibujado encima (contornos, centros, ids, estado, texto con números). Es la forma más rápida de saber si el fallo está en la visión o después.
- Si la imagen sale negra o no llega: comprueba la QoS (las cámaras suelen ser best effort), el encoding y que el topic tenga datos (`ros2 topic hz`).

## RViz

![RViz](img/captura_rviz.png)

Pasos para montar una vista desde cero:

1. **Fixed Frame** (en Global Options): el frame respecto al que se dibuja todo. Usa `odom` o `map` para ver el robot moverse, o `base_link` para verlo todo desde el robot.
2. **Add → By topic**: elige tus topics y RViz pone el display correcto. O **Add → By display type** para TF y Grid.
3. Guarda la configuración (**File → Save Config As**) y ábrela luego con `rviz2 -d archivo.rviz`. El simulador trae una en [`rviz/sim.rviz`](../pipeline_ws/src/bootcamp_sim/rviz/sim.rviz).

Displays que vas a usar:

| Display | Mensaje | Uso típico |
| --- | --- | --- |
| TF | (tf) | Ver todos los frames y comprobar que los ejes apuntan donde crees |
| Image | `sensor_msgs/Image` | La cámara o la imagen de debug, dentro de RViz |
| Marker / MarkerArray | `visualization_msgs/Marker(Array)` | Tus objetos detectados: cubos, esferas, flechas, texto |
| Pose / PoseArray | `geometry_msgs/PoseStamped`, `PoseArray` | Poses detectadas (flechas) |
| PointStamped | `geometry_msgs/PointStamped` | Un punto, por ejemplo el objetivo |
| Odometry | `nav_msgs/Odometry` | La trayectoria del robot |
| Path | `nav_msgs/Path` | Un camino planificado |
| Map | `nav_msgs/OccupancyGrid` | Un mapa de ocupación |
| PointCloud2 | `sensor_msgs/PointCloud2` | Nubes de puntos (cámara de profundidad, LiDAR) |
| LaserScan | `sensor_msgs/LaserScan` | LiDAR 2D |

Errores de RViz y su causa:

| Mensaje o síntoma | Causa | Solución |
| --- | --- | --- |
| `Fixed Frame [map] does not exist` | Nadie publica ese frame | Cambia el Fixed Frame a uno que exista (`odom`, `base_link`) |
| `No transform from [x] to [odom]` | Falta un eslabón del árbol TF | `ros2 run tf2_ros tf2_echo odom x` y publica el TF que falta |
| El display Image se queda en negro | QoS incompatible | En el display: Reliability Policy = Best Effort |
| Los markers no aparecen | `color.a = 0`, escala 0, cuaternión `(0,0,0,0)` o frame inexistente | `a = 1.0`, escala mayor que 0, `orientation.w = 1.0` |
| Los markers viejos no se borran | Cada uno tiene `id` distinto y no caducan | Reutiliza `ns` + `id`, pon `lifetime`, o manda `Marker.DELETEALL` |
| Todo parpadea o salta | Stamps viejos o relojes mezclados | Usa el stamp de la imagen, `use_sim_time` igual en todos |

Marcador mínimo (está completo en [`planner.py`](../pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/planner.py)):

```python
from visualization_msgs.msg import Marker
m = Marker()
m.header.frame_id, m.header.stamp = "base_link", stamp
m.ns, m.id = "targets", 0                         # mismo ns + id = se reemplaza
m.type, m.action = Marker.SPHERE, Marker.ADD      # CUBE, ARROW, CYLINDER, LINE_STRIP, TEXT_VIEW_FACING...
m.pose.position.x, m.pose.position.y = 1.0, 0.2
m.pose.orientation.w = 1.0
m.scale.x = m.scale.y = m.scale.z = 0.05          # metros
m.color.r, m.color.a = 1.0, 1.0                   # a = 0 es invisible
m.lifetime.sec = 1                                # desaparece si no se renueva
# texto: m.type = Marker.TEXT_VIEW_FACING; m.text = "id 3"; m.scale.z = 0.08 (altura del texto)
```

## rqt_graph

![rqt_graph](img/captura_rqt_graph.png)

- Pulsa refrescar (arriba a la izquierda) cuando arranques nodos nuevos, y "fit" para centrar.
- "Nodes only" muestra los nodos con los topics en las flechas. "Nodes/Topics (all)" muestra también los topics como cajas.
- Sirve para ver de un vistazo **un topic mal escrito** (dos cajas parecidas sin unir) o un **remapping** que no se aplicó.
- Los `/transform_listener_impl_...` son los nodos internos que crea cada `TransformListener`. Es normal que aparezcan.

## rqt_plot

![rqt_plot](img/captura_rqt_plot.png)

- Escribe el campo completo en "Topic" (`/odom/pose/pose/position/x`) y pulsa `+` o Enter.
- Con "autoscroll" activado solo ves los últimos segundos. Desactívalo para ver todo el histórico.
- Uso típico: dibujar el error de tu controlador para ajustar las ganancias. Publica el error en un topic (`std_msgs/Float32`) y míralo aquí.
- También funciona desde la línea de comandos: `ros2 topic echo /odom --field pose.pose.position.x`.

## rqt_reconfigure

![rqt_reconfigure](img/captura_rqt_reconfigure.png)

- Elige el nodo a la izquierda (pulsa Refresh si no aparece). Cambia un valor y se aplica al instante.
- Solo es útil si tu nodo **lee el parámetro en cada callback** (no solo en `__init__`). Ver [02_ros2.md, Parámetros](02_ros2.md#parámetros).
- Sin interfaz: `ros2 param set /detector min_area 500.0`.

## ros2 bag: grabar y reproducir

```bash
ros2 bag record -o prueba1 /camera/image_raw /camera/camera_info /tf /tf_static   # Ctrl+C para parar
ros2 bag record -a -o todo                          # todos los topics (ocupa mucho con imágenes)
ros2 bag info prueba1                               # topics, número de mensajes, duración
ros2 bag play prueba1 --loop                        # reproducir en bucle
ros2 bag play prueba1 --rate 0.5                    # a media velocidad
ros2 bag play prueba1 --clock                       # publica /clock: usa use_sim_time:=true en tus nodos
```

- Graba en cuanto tengas el sistema funcionando a medias. Así puedes probar tu visión 50 veces con exactamente las mismas imágenes.
- Para sacar imágenes de un bag sin reproducirlo: [`tools/bag_to_images.py`](../tools/bag_to_images.py).
- Incluye `/tf` y `/tf_static` si vas a transformar poses, y `camera_info` si vas a hacer 3D.

## Comandos de terminal que valen tanto como una interfaz

```bash
ros2 topic list -t                          # todos los topics con su tipo
ros2 topic hz /camera/image_raw             # frecuencia real
ros2 topic echo /target --once              # un mensaje
ros2 topic echo /odom --field twist.twist   # solo un campo
ros2 topic info /camera/image_raw -v        # publicadores, suscriptores y QoS
ros2 node info /detector                    # topics, servicios y parámetros de un nodo
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
ros2 run tf2_tools view_frames              # frames.pdf con el árbol TF
ros2 interface show geometry_msgs/msg/PoseStamped
```
