"""Envoltorio ROS 2 de sim_core: un robot con cámara en un mundo pequeño, en lazo cerrado con /cmd_vel.

Se suscribe a:
    /cmd_vel                  (geometry_msgs/Twist) velocidad del robot. Se para si no llega nada en cmd_timeout s.
Publica:
    /camera/image_raw         (sensor_msgs/Image, bgr8)
    /camera/camera_info       (sensor_msgs/CameraInfo)
    /camera/depth/image_raw   (sensor_msgs/Image, 16UC1 en mm, alineada con el color)
    /odom                     (nav_msgs/Odometry, odometría perfecta = verdad del simulador)
    /sim/top_view             (sensor_msgs/Image, vista cenital para depurar y hacer figuras)
    /sim/ground_truth         (visualization_msgs/MarkerArray, objetos en odom, para RViz)
    TF odom -> base_link (dinámica), base_link -> camera_link -> camera_optical_frame (estáticas)
Servicios:
    /sim/reset                (std_srvs/Trigger) vuelve a cargar el archivo del mundo

Parámetros:
    world            nombre de un mundo de share/bootcamp_sim/worlds (arena, table, conveyor) o ruta a un YAML
    camera_hz        imágenes por segundo
    physics_hz       pasos de física por segundo (también la frecuencia de /odom y de la TF odom -> base_link)
    cmd_timeout      segundos sin /cmd_vel tras los que el robot se para
    noise            ruido gaussiano por píxel (desviación típica, en unidades 0 a 255)
    publish_depth    publicar o no la profundidad
    top_view_extent  [xmin, xmax, ymin, ymax] en metros de la vista cenital, si el mundo no la define

Ejecutar y probar:
    ros2 launch bootcamp_sim sim.launch.py world:=arena
    ros2 run rqt_image_view rqt_image_view /sim/top_view
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"
        -r 10       publica 10 veces por segundo (sin -r publica a 1 Hz, con --once una sola vez).
                    Hace falta repetirlo porque el simulador para el robot a los cmd_timeout s.
        /cmd_vel    topic, después el tipo y después el mensaje escrito en YAML
    ros2 service call /sim/reset std_srvs/srv/Trigger     (Trigger no lleva campos en la petición)

FLUJO
    __init__ carga el mundo, crea publicadores, servicio y TF estáticas, y dos timers:
      on_physics()  a physics_hz: aplica el último /cmd_vel (o 0 si caducó), avanza el mundo dt y publica odom.
      on_camera()   a camera_hz: renderiza, publica imagen, info, profundidad y, cada 3 frames, las salidas de depuración.
    on_cmd() solo guarda la velocidad pedida y la hora. on_reset() recarga el YAML.
    main() usa un MultiThreadedExecutor con 2 hilos para que un render lento no retrase la física.
"""

import math
import os

import numpy as np
import rclpy                                    # [BASE]
import yaml                                     # leer los mundos (.yaml)
from ament_index_python.packages import get_package_share_directory  # [TÍPICO] para encontrar worlds/ instalado
from cv_bridge import CvBridge                  # [TÍPICO]
from geometry_msgs.msg import TransformStamped, Twist  # [TÍPICO]
from nav_msgs.msg import Odometry               # [TÍPICO] el mensaje estándar de odometría
# [EXTRA] Grupos de callbacks: deciden qué callbacks pueden ejecutarse a la vez con un executor multihilo.
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # [BUENA] y [EXTRA]
from rclpy.node import Node                     # [BASE]
from sensor_msgs.msg import CameraInfo, Image   # [TÍPICO]
from std_srvs.srv import Trigger                # [TÍPICO] servicio estándar sin argumentos que responde success y message
# [TÍPICO] StaticTransformBroadcaster publica en /tf_static (una vez, QoS transient local: los que lleguen
# tarde la reciben igual). TransformBroadcaster publica en /tf (hay que repetirlo continuamente).
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray  # [BUENA] para ver la verdad del simulador en RViz

from .sim_core import COLORS_BGR, render, top_view, world_from_dict  # el simulador puro, sin ROS


def resolve_world(name: str) -> str:
    """Un mundo es una ruta a un YAML o el nombre de uno de share/bootcamp_sim/worlds."""
    if os.path.isfile(name):                    # ruta que existe: se usa tal cual
        return name
    # Si no, se busca en la carpeta instalada (setup.py copia worlds/*.yaml con data_files).
    path = os.path.join(get_package_share_directory("bootcamp_sim"), "worlds", f"{name}.yaml")
    if not os.path.isfile(path):
        raise FileNotFoundError(f"world '{name}' not found (looked for {path})")
    return path


def yaw_quaternion(yaw: float):
    """Cuaternión (x, y, z, w) de un giro yaw (radianes) alrededor de z: (0, 0, sin(yaw/2), cos(yaw/2))."""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class SimWorld(Node):                           # [BASE]
    def __init__(self):
        super().__init__("sim_world")           # [BASE]
        self.declare_parameter("world", "arena")          # [TÍPICO]
        self.declare_parameter("camera_hz", 15.0)         # [TÍPICO]
        self.declare_parameter("physics_hz", 50.0)        # [TÍPICO]
        self.declare_parameter("cmd_timeout", 0.5)        # [BUENA] watchdog de seguridad, como en un robot real
        self.declare_parameter("noise", 0.0)           # [EXTRA] ruido gaussiano por píxel (desviación típica, 0 a 255)
        self.declare_parameter("publish_depth", True)     # [EXTRA]
        self.declare_parameter("top_view_extent", [-1.0, 4.0, -2.5, 2.5])  # [EXTRA] DOUBLE_ARRAY

        self.bridge = CvBridge()                # [TÍPICO]
        self.load_world()                       # lee el YAML y crea self.world
        self.last_cmd = None                    # hora (rclpy Time) del último /cmd_vel

        # Suscripción y publicadores: (tipo, topic, [callback,] cola 10). La cola 10 implica QoS reliable.
        # No se guarda la suscripción en self: en rclpy el nodo mantiene la referencia.
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)                # [TÍPICO]
        self.image_pub = self.create_publisher(Image, "/camera/image_raw", 10)      # [TÍPICO]
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 10)  # [TÍPICO]
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", 10)  # [TÍPICO]
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)                # [TÍPICO]
        self.top_pub = self.create_publisher(Image, "/sim/top_view", 10)            # [EXTRA]
        self.gt_pub = self.create_publisher(MarkerArray, "/sim/ground_truth", 10)   # [EXTRA]
        # create_service(tipo, nombre, callback). El callback recibe (request, response) y devuelve response.
        self.create_service(Trigger, "/sim/reset", self.on_reset)                   # [TÍPICO]
        self.tf = TransformBroadcaster(self)                # [TÍPICO] para odom -> base_link
        self.static_tf = StaticTransformBroadcaster(self)   # [TÍPICO] para las TF fijas de la cámara
        self.publish_static_tf()

        # [EXTRA] Física y renderizado en grupos de callbacks distintos + MultiThreadedExecutor (en main):
        # un render lento nunca retrasa el movimiento del robot ni /odom.
        # MutuallyExclusiveCallbackGroup: los callbacks de un mismo grupo nunca corren a la vez entre sí.
        # Al dar a cada timer su propio grupo, física y cámara sí pueden ejecutarse en paralelo (en hilos distintos).
        # Sin callback_group todos van al grupo por defecto del nodo, que también es mutuamente excluyente.
        self.dt = 1.0 / float(self.get_parameter("physics_hz").value)  # paso de tiempo en segundos
        self.create_timer(self.dt, self.on_physics, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / float(self.get_parameter("camera_hz").value), self.on_camera,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.frame = 0                          # contador de imágenes
        self.get_logger().info(f"world '{self.world_path}' with {len(self.world.objects)} objects")

    def load_world(self):
        """Lee el YAML del mundo y crea self.world (objetos, robot, cámara)."""
        self.world_path = resolve_world(str(self.get_parameter("world").value))
        with open(self.world_path) as f:
            data = yaml.safe_load(f)            # safe_load: solo tipos básicos, no ejecuta nada raro del YAML
        self.world = world_from_dict(data)
        self.top_cfg = data.get("top_view", {})   # opcional: {extent: [xmin, xmax, ymin, ymax], px_per_m: 120}

    # ------------------------------------------------------------- callbacks

    def on_cmd(self, msg: Twist):               # [TÍPICO] solo guarda la orden, la física la aplica
        # Robot diferencial: solo importan linear.x (m/s, hacia delante) y angular.z (rad/s, positivo = izquierda).
        self.world.robot.command(msg.linear.x, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def on_reset(self, request, response):      # [TÍPICO] callback del servicio Trigger (request va vacío)
        self.load_world()
        self.publish_static_tf()                # la cámara del mundo nuevo puede estar montada en otro sitio
        response.success, response.message = True, f"reloaded {self.world_path}"
        return response                         # [BASE] el callback de servicio debe devolver response

    def on_physics(self):                       # [TÍPICO] timer de física
        now = self.get_clock().now()
        timeout = float(self.get_parameter("cmd_timeout").value)
        # Restar dos Time de rclpy da un Duration. .nanoseconds * 1e-9 lo pasa a segundos.
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds * 1e-9 > timeout:
            self.world.robot.command(0.0, 0.0)     # [BUENA] watchdog: sin órdenes recientes, sin movimiento
        self.world.step(self.dt)                # avanza robot y objetos dt segundos
        self.publish_odom(now.to_msg())         # to_msg() convierte a builtin_interfaces/Time para el header

    def on_camera(self):                        # [TÍPICO] timer de cámara
        stamp = self.get_clock().now().to_msg()
        img, depth = render(self.world, noise=float(self.get_parameter("noise").value))  # BGR uint8 y profundidad uint16 en mm
        msg = self.bridge.cv2_to_imgmsg(img, "bgr8")  # segundo argumento = encoding
        msg.header.stamp, msg.header.frame_id = stamp, "camera_optical_frame"  # [BUENA] las imágenes van en el frame óptico
        info = self.camera_info()
        info.header = msg.header                # [BUENA] mismo stamp y frame que la imagen
        self.image_pub.publish(msg)
        self.info_pub.publish(info)
        # [EXTRA] get_subscription_count() dice cuántos suscriptores hay. Si nadie escucha, no se gasta
        # tiempo en convertir y publicar la profundidad.
        if self.get_parameter("publish_depth").value and self.depth_pub.get_subscription_count() > 0:
            dmsg = self.bridge.cv2_to_imgmsg(depth, "16UC1")  # 16UC1 = 1 canal uint16, convención de profundidad en mm
            dmsg.header = msg.header            # mismo stamp: los sincronizadores lo necesitan
            self.depth_pub.publish(dmsg)
        self.frame += 1
        if self.frame % 3 == 0:                  # salidas de depuración a un tercio de la frecuencia de cámara
            if self.top_pub.get_subscription_count() > 0:
                ext = self.top_cfg.get("extent", self.get_parameter("top_view_extent").value)
                ext = tuple(float(v) for v in ext)
                ppm = int(self.top_cfg.get("px_per_m", 120))  # resolución de la vista cenital (píxeles por metro)
                tmsg = self.bridge.cv2_to_imgmsg(top_view(self.world, extent=ext, px_per_m=ppm), "bgr8")
                tmsg.header.stamp, tmsg.header.frame_id = stamp, "odom"
                self.top_pub.publish(tmsg)
            self.gt_pub.publish(self.ground_truth(stamp))

    # ------------------------------------------------------------- mensajes

    def camera_info(self) -> CameraInfo:
        """CameraInfo de la cámara simulada (pinhole sin distorsión)."""
        cam = self.world.camera
        info = CameraInfo()
        info.width, info.height = cam.width, cam.height
        info.distortion_model = "plumb_bob"     # modelo estándar de 5 coeficientes
        info.d = [0.0] * 5                      # sin distorsión
        info.k = [cam.fx, 0.0, cam.cx, 0.0, cam.fy, cam.cy, 0.0, 0.0, 1.0]  # matriz K 3x3 por filas
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]  # rectificación: identidad en monocular
        info.p = [cam.fx, 0.0, cam.cx, 0.0, 0.0, cam.fy, cam.cy, 0.0, 0.0, 0.0, 1.0, 0.0]  # proyección 3x4 por filas
        return info

    def publish_odom(self, stamp):
        """Publica la TF odom -> base_link y el mensaje /odom con la pose y velocidad del robot."""
        r = self.world.robot
        q = yaw_quaternion(r.yaw)
        t = TransformStamped()                  # [TÍPICO]
        # frame_id = padre (odom), child_frame_id = hijo (base_link). Convención REP 105.
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", "base_link"
        t.transform.translation.x, t.transform.translation.y = float(r.x), float(r.y)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.tf.sendTransform(t)                # [TÍPICO]
        odom = Odometry()                       # [TÍPICO]
        odom.header = t.header                  # la pose va expresada en odom
        odom.child_frame_id = "base_link"       # la velocidad (twist) va expresada en base_link
        # pose.pose y twist.twist: Odometry lleva PoseWithCovariance y TwistWithCovariance, de ahí el doble nombre
        odom.pose.pose.position.x, odom.pose.pose.position.y = float(r.x), float(r.y)
        o = odom.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(r.v), float(r.w)
        self.odom_pub.publish(odom)

    def publish_static_tf(self):
        """TF fijas base_link -> camera_link (montaje) y camera_link -> camera_optical_frame (convención)."""
        cam = self.world.camera
        stamp = self.get_clock().now().to_msg()
        a = TransformStamped()
        a.header.stamp, a.header.frame_id, a.child_frame_id = stamp, "base_link", "camera_link"
        a.transform.translation.x, a.transform.translation.y, a.transform.translation.z = (
            float(cam.mount_x), float(cam.mount_y), float(cam.mount_z))
        # Giro de pitch alrededor de y: cuaternión (0, sin(p/2), 0, cos(p/2)). Pitch positivo mira hacia abajo.
        a.transform.rotation.y, a.transform.rotation.w = math.sin(cam.pitch / 2), math.cos(cam.pitch / 2)
        b = TransformStamped()
        b.header.stamp, b.header.frame_id, b.child_frame_id = stamp, "camera_link", "camera_optical_frame"
        b.transform.rotation.x, b.transform.rotation.y, b.transform.rotation.z, b.transform.rotation.w = (
            -0.5, 0.5, -0.5, 0.5)                # roll -90, yaw -90: de link (x adelante) a óptico (z adelante)
        # sendTransform acepta una lista. Con transformaciones estáticas conviene mandarlas juntas.
        self.static_tf.sendTransform([a, b])    # [TÍPICO]

    def ground_truth(self, stamp) -> MarkerArray:
        """Un Marker por objeto del mundo, en odom, para comparar en RViz con lo que detectan tus nodos."""
        arr = MarkerArray()
        for i, o in enumerate(self.world.objects):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, "odom"
            m.ns, m.id, m.action = "sim_objects", i, Marker.ADD  # ns + id identifican el marcador, se sustituye en cada envío
            m.pose.position.x, m.pose.position.y = float(o.x), float(o.y)
            qx, qy, qz, qw = yaw_quaternion(o.yaw)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
            if o.kind == "box":
                m.type = Marker.CUBE
                m.pose.position.z = float(o.size[2] / 2)  # la pose de un CUBE es su centro: media altura sobre el suelo
                m.scale.x, m.scale.y, m.scale.z = (float(s) for s in o.size)  # tamaño en metros
                b, g, r = COLORS_BGR.get(o.color, (128, 128, 128))  # colores del simulador en BGR (OpenCV)
            else:                                # marcador ArUco: una placa fina vertical
                m.type = Marker.CUBE
                m.pose.position.z = float(o.z_center)
                m.scale.x, m.scale.y, m.scale.z = 0.01, float(o.size[0] * 1.4), float(o.size[0] * 1.4)  # 1.4 incluye el margen blanco
                b, g, r = 230, 230, 230
            m.color.r, m.color.g, m.color.b, m.color.a = r / 255, g / 255, b / 255, 1.0  # RViz usa RGBA de 0 a 1
            arr.markers.append(m)
        return arr


def main():                                     # [BASE]
    rclpy.init()                                # [BASE]
    node = SimWorld()                           # [BASE]
    # [EXTRA] En vez de rclpy.spin(node) (que usa un SingleThreadedExecutor), se crea un executor de
    # 2 hilos a mano. Así on_physics y on_camera, que están en grupos distintos, pueden correr a la vez.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)                     # un executor puede atender varios nodos
    try:
        executor.spin()                         # [BASE] equivale a rclpy.spin, pero con este executor
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM sin Traceback
        pass
    finally:
        try:
            node.destroy_node()                 # [BUENA]
        except KeyboardInterrupt:  # [EXTRA] bajo ros2 launch, Ctrl+C llega dos veces (terminal y launch)
            pass
        rclpy.try_shutdown()                    # [BUENA]


if __name__ == "__main__":                      # [BASE]
    main()
