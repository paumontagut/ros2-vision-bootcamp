"""Localizador RGBD: color + profundidad + CameraInfo (sincronizados) a puntos 3D de objetos de color.

Se suscribe a:
    /camera/image_raw        (sensor_msgs/Image, bgr8)
    /camera/depth/image_raw  (sensor_msgs/Image, 16UC1 en mm o 32FC1 en m, alineada con el color)
    /camera/camera_info      (sensor_msgs/CameraInfo)
Publica:
    /objects/points          (geometry_msgs/PoseArray, una pose por objeto, en el frame óptico de la cámara)
    /objects/nearest         (geometry_msgs/PointStamped, el objeto más cercano, frame óptico de la cámara)
    /objects/nearest_base    (geometry_msgs/PointStamped, el mismo punto en target_frame, si existe la TF)

Parámetros:
    colors        colores a buscar
    min_area      área mínima de blob en píxeles
    target_frame  frame al que se transforma el punto más cercano
    slop          diferencia máxima de stamp (segundos) para considerar que tres mensajes van juntos

Los tres topics se emparejan por stamp con message_filters. La profundidad debe estar
alineada con la imagen de color, si no el mismo (u, v) no es el mismo punto.

Ejecutar:
    ros2 launch bootcamp_pipeline rgbd.launch.py
"""

import numpy as np
import rclpy                                    # [BASE]
import tf2_geometry_msgs  # noqa: F401  [TÍPICO] registra PointStamped en tf2 para que tf_buffer.transform lo acepte
from cv_bridge import CvBridge                  # [TÍPICO]
from geometry_msgs.msg import PointStamped, Pose, PoseArray  # [TÍPICO]
# [TÍPICO] en cualquier nodo RGBD. Subscriber es un suscriptor que, en vez de llamar a un callback,
# entrega los mensajes al sincronizador. ApproximateTimeSynchronizer junta mensajes con stamps parecidos.
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration             # [TÍPICO]
from rclpy.node import Node                     # [BASE]
from rclpy.qos import qos_profile_sensor_data   # [BUENA]
from rclpy.executors import ExternalShutdownException  # [BUENA]
from sensor_msgs.msg import CameraInfo, Image   # [TÍPICO]
from tf2_ros import Buffer, TransformException, TransformListener  # [TÍPICO]

from .vision import detect_colors, intrinsics_from_camera_info, median_depth, pixel_to_3d


# FLUJO: no hay callbacks por topic. Los tres Subscriber de message_filters entregan sus mensajes al
# ApproximateTimeSynchronizer, que solo llama a on_rgbd(color, depth, info) cuando tiene un trío con stamps
# a menos de slop segundos. on_rgbd detecta en color, lee la profundidad de cada objeto, retroproyecta a 3D
# y publica. La alternativa ingenua (tres suscripciones normales que guardan "el último" de cada uno)
# mezcla una imagen con la profundidad de otro instante cuando la escena se mueve.
class RgbdLocator(Node):                        # [BASE]
    def __init__(self):
        super().__init__("rgbd_locator")        # [BASE]
        self.declare_parameter("colors", ["red", "green", "blue"])  # [TÍPICO]
        self.declare_parameter("min_area", 300.0)                   # [TÍPICO]
        self.declare_parameter("target_frame", "base_link")         # [TÍPICO]
        self.declare_parameter("slop", 0.05)          # [TÍPICO] diferencia máxima de stamp en segundos

        self.bridge = CvBridge()                # [TÍPICO]
        qos = qos_profile_sensor_data           # [BUENA] best effort, recibe también de publicadores reliable
        # Subscriber(nodo, tipo, topic, qos_profile=...). El orden de esta lista es el orden de los argumentos del callback.
        subs = [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos),
                Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos),
                Subscriber(self, CameraInfo, "/camera/camera_info", qos_profile=qos)]
        # queue_size=10: cuántos mensajes guarda de cada topic mientras busca pareja.
        # slop: si los tres stamps están a menos de slop segundos entre sí, se consideran el mismo instante.
        # Con stamps idénticos se podría usar TimeSynchronizer (exacto), pero el aproximado es más robusto.
        self.sync = ApproximateTimeSynchronizer(subs, queue_size=10, slop=float(self.get_parameter("slop").value))  # [TÍPICO]
        # El sincronizador sí hay que guardarlo en self: si se destruye deja de llamar al callback.
        self.sync.registerCallback(self.on_rgbd)  # [TÍPICO] on_rgbd(color, depth, info) cuando hay un trío

        self.points_pub = self.create_publisher(PoseArray, "/objects/points", 10)          # [TÍPICO] 10 = cola, QoS reliable
        self.nearest_pub = self.create_publisher(PointStamped, "/objects/nearest", 10)     # [TÍPICO]
        self.base_pub = self.create_publisher(PointStamped, "/objects/nearest_base", 10)   # [EXTRA]
        self.tf_buffer = Buffer()               # [TÍPICO] almacén de transformaciones
        self.tf_listener = TransformListener(self.tf_buffer, self)  # [TÍPICO] lo rellena desde /tf y /tf_static

    def on_rgbd(self, color_msg: Image, depth_msg: Image, info_msg: CameraInfo):  # [TÍPICO] callback sincronizado
        frame = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
        # "passthrough" no convierte nada: devuelve uint16 si era 16UC1 o float32 si era 32FC1
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")
        scale = 0.001 if depth.dtype == np.uint16 else 1.0          # 16UC1 está en mm, 32FC1 en m
        valid = (1, 20000) if depth.dtype == np.uint16 else (0.01, 20.0)  # rango válido en las unidades del array (0 = sin dato)
        fx, fy, cx, cy = intrinsics_from_camera_info(info_msg.k)    # focales y centro óptico en píxeles

        dets = detect_colors(frame, list(self.get_parameter("colors").value),
                             float(self.get_parameter("min_area").value))
        out = PoseArray(header=color_msg.header)  # [BUENA] mismo frame (óptico) y stamp que la imagen
        points = []
        for d in dets:
            z = median_depth(depth, d.bbox, valid)  # mediana de la mitad central de la caja, robusta a bordes y ceros
            if z is None:                       # no hay profundidad válida en este objeto
                continue
            # Retroproyección pinhole: x = (u - cx) / fx * z, y = (v - cy) / fy * z. z en metros.
            p = pixel_to_3d(d.cx, d.cy, z * scale, fx, fy, cx, cy)
            points.append(p)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p)
            pose.orientation.w = 1.0            # cuaternión identidad
            out.poses.append(pose)
        self.points_pub.publish(out)
        if not points:
            return

        nearest = min(points, key=lambda p: np.linalg.norm(p))  # distancia euclídea a la cámara
        pt = PointStamped(header=color_msg.header)
        pt.point.x, pt.point.y, pt.point.z = (float(v) for v in nearest)
        self.nearest_pub.publish(pt)
        target = str(self.get_parameter("target_frame").value)
        try:
            # transform(objeto, frame destino, timeout): busca la TF en el stamp del punto, espera hasta 50 ms
            self.base_pub.publish(self.tf_buffer.transform(pt, target, timeout=Duration(seconds=0.05)))  # [TÍPICO]
        except TransformException as e:        # [BUENA] sin TF de la cámara no se puede, avisar y seguir
            self.get_logger().warn(f"no TF to {target}: {e}", throttle_duration_sec=2.0)


def main():                                     # [BASE]
    rclpy.init()                                # [BASE]
    node = RgbdLocator()                        # [BASE]
    try:
        rclpy.spin(node)                        # [BASE]
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM
        pass
    finally:
        try:
            node.destroy_node()                 # [BUENA]
        except KeyboardInterrupt:               # [EXTRA] bajo ros2 launch, Ctrl+C manda SIGINT dos veces
            pass
        rclpy.try_shutdown()                    # [BUENA]


if __name__ == "__main__":                      # [BASE]
    main()
