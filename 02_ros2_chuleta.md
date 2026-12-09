# ROS2 (rclpy) · chuleta

Plantillas ejecutables de todo lo de aquí en [`templates/`](templates). La estructura de paquetes está en [06_estructura_paquetes.md](06_estructura_paquetes.md), y C++ en [08_cpp_rclcpp.md](08_cpp_rclcpp.md).

## Las cinco primitivas, cuándo usar cada una

| Primitiva | Cuándo | Ejemplo | Plantilla |
| --- | --- | --- | --- |
| Topic (pub/sub) | Datos continuos, nadie responde | `/camera/image_raw`, `/cmd_vel`, `/detections` | [`node_minimal.py`](templates/node_minimal.py) |
| Servicio | Petición corta con respuesta | capturar, resetear, activar pinza | [`service_example.py`](templates/service_example.py) |
| Acción | Tarea larga, con progreso y cancelable | navegar a una pose, mover un brazo | [`action_example.py`](templates/action_example.py) |
| Parámetro | Configuración que se ajusta sin recompilar | umbral HSV, ganancia, nombre de topic | [`node_minimal.py`](templates/node_minimal.py) |
| TF2 | Relación espacial entre frames | `map → odom → base_link → camera_link` | [`tf_example.py`](templates/tf_example.py) |

Si la tarea dura segundos y quieres saber cómo va, es una acción, no un servicio.

## Workspace y paquete

```bash
mkdir -p ~/ws/src && cd ~/ws/src
ros2 pkg create --build-type ament_python my_pkg \
  --dependencies rclpy sensor_msgs geometry_msgs std_msgs cv_bridge
cd ~/ws
colcon build --symlink-install          # --symlink-install: no recompilar al tocar .py
source install/setup.bash               # en CADA terminal nueva
```

Registrar un nodo en `setup.py` (si no, `ros2 run` no lo encuentra):

```python
entry_points={
    "console_scripts": [
        "detector = my_pkg.detector:main",
    ],
},
```

Instalar launch y config en `setup.py`:

```python
import os
from glob import glob
data_files=[
    ("share/ament_index/resource_index/packages", ["resource/my_pkg"]),
    ("share/my_pkg", ["package.xml"]),
    (os.path.join("share", "my_pkg", "launch"), glob("launch/*.launch.py")),
    (os.path.join("share", "my_pkg", "config"), glob("config/*.yaml")),
],
```

## Plantilla de nodo (subscriber + publisher + timer + parámetro)

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MyNode(Node):
    def __init__(self):
        super().__init__("my_node")
        self.declare_parameter("rate_hz", 10.0)
        rate = self.get_parameter("rate_hz").value
        self.pub = self.create_publisher(String, "out", 10)
        self.sub = self.create_subscription(String, "in", self.on_msg, 10)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.last = None

    def on_msg(self, msg):
        self.last = msg.data
        self.get_logger().info(f"received {msg.data}")

    def on_timer(self):
        if self.last is not None:
            self.pub.publish(String(data=self.last.upper()))

def main():
    rclpy.init()
    node = MyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
```

## Imágenes con cv_bridge

```python
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
bridge = CvBridge()

frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")        # Image → OpenCV
depth = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough") # profundidad (16UC1 en mm o 32FC1 en m)
out = bridge.cv2_to_imgmsg(frame, encoding="bgr8")                # OpenCV → Image
out.header = msg.header                                           # conservar stamp y frame_id

frame = bridge.compressed_imgmsg_to_cv2(cmsg, "bgr8")              # CompressedImage
```

## QoS

Muchas cámaras publican con `BEST_EFFORT`. Si te suscribes con el QoS por defecto (`RELIABLE`) **no llega nada y no da error**.

```python
from rclpy.qos import qos_profile_sensor_data
self.create_subscription(Image, "/camera/image_raw", self.cb, qos_profile_sensor_data)
```

Compatibilidad de fiabilidad (publicador / suscriptor):

| Publicador \ Suscriptor | `RELIABLE` | `BEST_EFFORT` |
| --- | --- | --- |
| `RELIABLE` | Funciona | Funciona |
| `BEST_EFFORT` | **Nunca llega nada** | Funciona |

Por eso, para sensores, suscríbete siempre con `qos_profile_sensor_data` (best effort). Recibe de los dos tipos.

Durabilidad: un suscriptor `TRANSIENT_LOCAL` solo recibe de un publicador `TRANSIENT_LOCAL`. Es el "latched" de ROS 1, el que recibe el último mensaje aunque llegue tarde (mapas, `/tf_static`, `/robot_description`).

```python
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
latest_only = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
```

`latest_only` (cola de 1) sirve para procesar siempre la imagen más reciente y no acumular retraso.

Comprobar el QoS real: `ros2 topic info /camera/image_raw -v`. Si no cuadra, `ros2 topic echo` avisa de "incompatible QoS".

## Executors y callback groups

- `rclpy.spin(node)` usa un solo hilo. Los callbacks se ejecutan uno detrás de otro.
- **Esperar el resultado de un servicio dentro de un callback lo bloquea para siempre**, porque el único hilo está ocupado esperando. Hay dos soluciones, ejecutables en [`executors_example.py`](templates/executors_example.py):
  1. `call_async(...).add_done_callback(...)`, sin esperar nunca. Es la preferida.
  2. `MultiThreadedExecutor` + poner el cliente y el timer en `MutuallyExclusiveCallbackGroup` distintos.
- Un callback lento (inferencia de una red) retrasa a todos los demás. Mantén los callbacks cortos, o pon el pesado en su propio grupo con `MultiThreadedExecutor`.
- El servidor de acción de [`action_example.py`](templates/action_example.py) usa `ReentrantCallbackGroup` para poder atender la cancelación mientras ejecuta.

## Trampas de rclpy que dan errores raros

| Síntoma | Causa |
| --- | --- |
| `AttributeError: handle cannot be modified after node creation` | Has usado `self.handle` en tu nodo. Es un nombre reservado de `Node`. Llámalo `goal_handle`. También están reservados `context`, `publishers`, `subscriptions`, `timers`, `clients`, `services`, `guards`, `waitables` y `default_callback_group` (dan `can't set attribute`). `self.executor` se puede asignar, pero pisarlo rompe el nodo |
| `AssertionError: The 'x' field must be of type 'float'` | Has asignado un `int` (o un `np.float32`) a un campo `float64`. Usa `float(v)` |
| `InvalidParameterTypeException ... expecting type 'DOUBLE'` | En el yaml pusiste `300` y el nodo declara `300.0`. Escribe `300.0` |
| `ExternalShutdownException` al cerrar con `ros2 launch` o `timeout` | En Humble, SIGTERM corta `spin`. Captura `(KeyboardInterrupt, ExternalShutdownException)` y usa `rclpy.try_shutdown()` (ya está así en todos los nodos de este repo) |
| Los logs no salen al redirigir a un archivo | La salida tiene buffer. `export RCUTILS_LOGGING_BUFFERED_STREAM=0 PYTHONUNBUFFERED=1` |
| La orientación sale "no válida" en RViz | Cuaternión `(0, 0, 0, 0)`. La identidad es `w = 1.0` |

## Red y entorno

```bash
echo $ROS_DISTRO $ROS_DOMAIN_ID $RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=42          # aislarte de otros robots o candidatos en la misma red (0 a 101)
export ROS_LOCALHOST_ONLY=1      # Humble: no salir de tu máquina (en Jazzy: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
ros2 daemon stop                 # si ros2 topic list da resultados viejos o errores raros
```

Si en `ros2 topic list` aparecen topics que no son tuyos, hay otra máquina con el mismo `ROS_DOMAIN_ID` en la red.

## Simulación y rosbag: `use_sim_time`

```bash
ros2 bag play bag/ --clock --loop                                # publica /clock con el tiempo del bag
ros2 run pkg nodo --ros-args -p use_sim_time:=true               # el nodo usa /clock
```

Con Gazebo o con un bag reproducido con `--clock`, **todos** los nodos necesitan `use_sim_time:=true`. Si no, TF falla con "extrapolation into the future/past" porque mezcla relojes.

## Imágenes comprimidas

Si la cámara solo publica `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`):

```python
frame = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
# o sin cv_bridge:
frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
```

Para pasarla a una imagen normal sin código: `ros2 run image_transport republish compressed raw --ros-args -r in/compressed:=/camera/image_raw/compressed -r out:=/camera/image_decompressed`.

## Mensajes útiles

| Tipo | Para |
| --- | --- |
| `sensor_msgs/Image`, `CompressedImage`, `CameraInfo` | imágenes e intrínsecos (K = fx, 0, cx, 0, fy, cy, 0, 0, 1) |
| `geometry_msgs/Point`, `PointStamped`, `Pose`, `PoseStamped`, `PoseArray` | posiciones |
| `std_msgs/String`, `Float32`, `Int32`, `Bool` | valores simples |
| `visualization_msgs/Marker`, `MarkerArray` | ver cosas en RViz |
| `vision_msgs/Detection2DArray` | detecciones (si está instalado) |

`ros2 interface show geometry_msgs/msg/PoseStamped` muestra los campos.

## Parámetros

```python
self.declare_parameter("h_min", 0)
h_min = self.get_parameter("h_min").value
```

```bash
ros2 param list /detector
ros2 param set /detector h_min 10
ros2 run my_pkg detector --ros-args -p h_min:=10 -r /camera/image_raw:=/cam/color
```

Leer el valor en cada callback (no solo en `__init__`) si quieres cambiarlo en vivo.

## Launch file

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    image = LaunchConfiguration("image_path")
    return LaunchDescription([
        DeclareLaunchArgument("image_path", default_value=""),
        Node(package="my_pkg", executable="detector", name="detector",
             parameters=[{"h_min": 0}],
             remappings=[("/camera/image_raw", "/cam/color")]),
    ])
```

## Servicio (cliente y servidor)

```python
from std_srvs.srv import Trigger
# servidor
self.srv = self.create_service(Trigger, "reset", self.on_reset)
def on_reset(self, request, response):
    response.success = True
    response.message = "ok"
    return response

# cliente (sin bloquear el executor)
self.cli = self.create_client(Trigger, "reset")
future = self.cli.call_async(Trigger.Request())
future.add_done_callback(lambda f: self.get_logger().info(f.result().message))
```

Desde terminal: `ros2 service call /reset std_srvs/srv/Trigger`.

## Sincronizar imagen, profundidad y CameraInfo (RGBD)

Cada topic llega por su lado. Para usar el píxel de la imagen color con la profundidad del mismo instante, sincronízalos con `message_filters` (`sudo apt install ros-$ROS_DISTRO-message-filters` si no está).

```python
from message_filters import Subscriber, ApproximateTimeSynchronizer
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo

color = Subscriber(self, Image, "/camera/color/image_raw", qos_profile=qos_profile_sensor_data)
depth = Subscriber(self, Image, "/camera/aligned_depth_to_color/image_raw", qos_profile=qos_profile_sensor_data)
info = Subscriber(self, CameraInfo, "/camera/color/camera_info", qos_profile=qos_profile_sensor_data)
self.sync = ApproximateTimeSynchronizer([color, depth, info], queue_size=10, slop=0.05)  # slop en segundos
self.sync.registerCallback(self.on_rgbd)

def on_rgbd(self, color_msg, depth_msg, info_msg):
    frame = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
    depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")    # 16UC1 en mm o 32FC1 en m
    fx, fy, cx, cy = info_msg.k[0], info_msg.k[4], info_msg.k[2], info_msg.k[5]
    # detectar en frame, median_depth(depth, bbox), pixel_to_3d(u, v, z, fx, fy, cx, cy)
```

La profundidad tiene que estar **alineada** con la imagen color (topic `aligned_depth_to_color` en RealSense). Si no, el mismo `(u, v)` no es el mismo punto. Si nunca entra en el callback, sube `slop` o mira con `ros2 topic hz` que los tres publican.

## Mover el robot

### Velocidad directa (`cmd_vel`) con un controlador proporcional

Ir hacia un objetivo `(x, y)` expresado en el marco del robot (`base_link`):

```python
import math
from geometry_msgs.msg import Twist

self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

def drive_to(self, x, y, k_lin=0.5, k_ang=1.5, max_lin=0.2, max_ang=1.0, tol=0.05):
    """Devuelve True al llegar. Llamar en cada timer con el objetivo actualizado."""
    dist = math.hypot(x, y)
    cmd = Twist()
    if dist > tol:
        angle = math.atan2(y, x)
        cmd.angular.z = max(-max_ang, min(max_ang, k_ang * angle))
        if abs(angle) < 0.5:                       # primero girar, luego avanzar
            cmd.linear.x = min(max_lin, k_lin * dist)
    self.cmd_pub.publish(cmd)                      # Twist() vacío = parar
    return dist <= tol
```

Publicar siempre un `Twist()` vacío al terminar y al cerrar el nodo, para que el robot no siga moviéndose. Probar a mano: `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`.

### Cliente de acción (patrón general)

Una acción es una petición larga con feedback y resultado (navegar, mover un brazo). No bloquear: todo con callbacks.

```python
from rclpy.action import ActionClient

self.client = ActionClient(self, ActionType, "nombre_accion")

def send(self, goal):
    if not self.client.wait_for_server(timeout_sec=2.0):
        self.get_logger().error("action server not available")
        return
    future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
    future.add_done_callback(self.on_goal_response)

def on_goal_response(self, future):
    handle = future.result()
    if not handle.accepted:
        self.get_logger().warn("goal rejected")
        return
    handle.get_result_async().add_done_callback(self.on_result)

def on_feedback(self, fb_msg):
    self.get_logger().info(f"feedback: {fb_msg.feedback}")

def on_result(self, future):
    self.get_logger().info(f"result: {future.result().result}, status {future.result().status}")
```

Cancelar: guardar `handle` y llamar a `handle.cancel_goal_async()`. Desde terminal: `ros2 action list -t`, `ros2 action info /navigate_to_pose`, `ros2 action send_goal <nombre> <tipo> "{...}" --feedback`.

### Navegar con Nav2 (`NavigateToPose`)

Mismo patrón con `ActionType = NavigateToPose` y `"navigate_to_pose"`:

```python
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

goal = NavigateToPose.Goal()
goal.pose = PoseStamped()
goal.pose.header.frame_id = "map"
goal.pose.header.stamp = self.get_clock().now().to_msg()
goal.pose.pose.position.x, goal.pose.pose.position.y = 1.0, 0.5
goal.pose.pose.orientation.z = math.sin(yaw / 2)
goal.pose.pose.orientation.w = math.cos(yaw / 2)
self.send(goal)
```

El feedback trae `distance_remaining` y `current_pose`. Añadir `<depend>nav2_msgs</depend>` en `package.xml`. Si tienen `nav2_simple_commander`, `BasicNavigator().goToPose(pose)` hace lo mismo en menos líneas, pero bloquea, así que va en un script, no dentro de un callback.

Mensaje rápido sin código: `ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.5}, orientation: {w: 1.0}}}"`.

## TF2

```python
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # registra do_transform para PointStamped/PoseStamped

self.tf_buffer = Buffer()
self.tf_listener = TransformListener(self.tf_buffer, self)

from rclpy.time import Time
t = self.tf_buffer.lookup_transform("base_link", "camera_link", Time())   # target, source
p_base = tf2_geometry_msgs.do_transform_point(p_cam_stamped, t)
```

Transformación fija desde terminal:

```bash
ros2 run tf2_ros static_transform_publisher --x 0.1 --y 0 --z 0.5 \
  --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id camera_link
ros2 run tf2_tools view_frames     # genera frames.pdf
ros2 run tf2_ros tf2_echo base_link camera_link
```

## Comandos de depuración

```bash
ros2 node list
ros2 node info /detector
ros2 topic list -t                 # con tipos
ros2 topic echo /target
ros2 topic echo /target --once
ros2 topic hz /camera/image_raw
ros2 topic pub --once /in std_msgs/msg/String "{data: hola}"
ros2 run rqt_image_view rqt_image_view
rqt_graph
ros2 bag record -o prueba /camera/image_raw /target
ros2 bag play prueba --loop
ros2 doctor
```
