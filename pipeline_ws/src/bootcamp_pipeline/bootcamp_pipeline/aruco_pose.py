"""Marcadores ArUco a poses 3D: detección, PnP, TF y transformación al frame del robot.

Se suscribe a:
    /camera/image_raw    (sensor_msgs/Image)
    /camera/camera_info  (sensor_msgs/CameraInfo, de aquí salen K y la distorsión. Se guarda la última.)
Publica:
    /aruco/pose          (geometry_msgs/PoseStamped, el primer marcador, en el frame óptico de la cámara)
    /aruco/pose_base     (geometry_msgs/PoseStamped, la misma pose en target_frame, si existe la TF)
    /aruco/debug_image   (sensor_msgs/Image, marcadores y ejes dibujados)
    TF  <frame de la cámara> -> aruco_<id>  por cada marcador visto

Parámetros:
    marker_size   lado del cuadrado negro en metros (sin el margen blanco)
    dictionary    nombre del diccionario de OpenCV, por ejemplo DICT_4X4_50
    target_frame  frame al que se transforma la pose (por defecto base_link)

Frame óptico de cámara (REP 103): z hacia delante, x a la derecha, y hacia abajo.
base_link: x hacia delante, y a la izquierda, z hacia arriba.
Nunca conviertas entre ellos a mano: publica la TF de la cámara y deja que tf2 lo haga.

Ejecutar:
    ros2 launch bootcamp_pipeline aruco.launch.py
"""

import cv2
import numpy as np
import rclpy                                    # [BASE]
# [TÍPICO] Este import no se usa por nombre, pero al importarlo registra los tipos de geometry_msgs
# (PoseStamped, PointStamped...) en tf2. Sin él, tf_buffer.transform(pose, ...) falla con TypeException.
import tf2_geometry_msgs  # noqa: F401
from cv_bridge import CvBridge                  # [TÍPICO]
from geometry_msgs.msg import PoseStamped, TransformStamped  # [TÍPICO]
from rclpy.duration import Duration             # [TÍPICO] duración de ROS (para timeouts de tf2)
from rclpy.node import Node                     # [BASE]
from rclpy.qos import qos_profile_sensor_data   # [BUENA]
from rclpy.executors import ExternalShutdownException  # [BUENA]
from sensor_msgs.msg import CameraInfo, Image   # [TÍPICO]
# [TÍPICO] Buffer guarda las transformaciones recibidas, TransformListener las escucha de /tf y /tf_static,
# TransformBroadcaster publica en /tf, TransformException es la excepción base cuando no hay transformación.
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .vision import detect_aruco, marker_pose, rvec_to_quaternion


# FLUJO: dos suscripciones independientes. on_info() solo guarda K y la distorsión de la última
# CameraInfo. on_image() se ejecuta con cada imagen: si aún no hay K, avisa y sale. Si hay, detecta
# marcadores, resuelve PnP por cada uno (pose en el frame de la cámara), publica la TF aruco_<id>,
# publica la pose del primero y la transforma a target_frame con tf2.
# Por qué no se sincronizan imagen y CameraInfo (como en rgbd_locator): K no cambia, basta la última.
class ArucoPose(Node):                          # [BASE]
    def __init__(self):
        super().__init__("aruco_pose")          # [BASE]
        self.declare_parameter("marker_size", 0.1)          # [TÍPICO] 10 cm. Si está mal, la distancia sale escalada.
        self.declare_parameter("dictionary", "DICT_4X4_50")  # [TÍPICO] 4x4 bits, 50 ids posibles
        self.declare_parameter("target_frame", "base_link")  # [TÍPICO]

        self.bridge = CvBridge()                # [TÍPICO]
        self.K = None                           # matriz intrínseca 3x3, llega por camera_info
        self.dist = None                        # coeficientes de distorsión
        # Suscripciones sin guardar en self: en rclpy el nodo guarda la referencia y no se destruyen.
        # QoS de sensor (best effort) porque las cámaras reales suelen publicar así.
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)  # [TÍPICO]
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)        # [TÍPICO]
        self.pose_pub = self.create_publisher(PoseStamped, "/aruco/pose", 10)        # [TÍPICO] 10 = cola, QoS reliable
        self.base_pub = self.create_publisher(PoseStamped, "/aruco/pose_base", 10)   # [EXTRA]
        self.debug_pub = self.create_publisher(Image, "/aruco/debug_image", 10)      # [BUENA]
        self.tf_broadcaster = TransformBroadcaster(self)  # [TÍPICO] publica TF dinámicas en /tf
        self.tf_buffer = Buffer()               # [TÍPICO] almacén de TF (por defecto guarda los últimos 10 s)
        # [TÍPICO] rellena el buffer escuchando /tf y /tf_static. Guardarlo en self es la convención.
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_info(self, msg: CameraInfo):         # [TÍPICO]
        self.K = np.array(msg.k, float).reshape(3, 3)  # k viene aplanado (9 valores por filas), se pasa a 3x3
        self.dist = np.array(msg.d, float)      # 5 coeficientes con plumb_bob

    def on_image(self, msg: Image):             # [TÍPICO]
        if self.K is None:                      # [BUENA] sin intrínsecos no se puede resolver PnP
            self.get_logger().warn("waiting for camera_info", throttle_duration_sec=2.0)  # como mucho un aviso cada 2 s
            return
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")  # segundo argumento posicional = desired_encoding
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)  # el detector ArUco trabaja en gris
        # getattr(cv2.aruco, "DICT_4X4_50") devuelve la constante entera con ese nombre
        dictionary = getattr(cv2.aruco, str(self.get_parameter("dictionary").value))
        corners, ids = detect_aruco(gray, dictionary)  # ids es None si no hay ninguno, si no un array (N, 1)
        debug = frame.copy()                    # copia para dibujar sin tocar la original
        size = float(self.get_parameter("marker_size").value)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(debug, corners, ids)  # (imagen, esquinas, ids) dibuja el contorno y el id
            # ids.ravel() aplana (N, 1) a (N,). enumerate da también el índice i.
            for i, (c, marker_id) in enumerate(zip(corners, ids.ravel())):
                ok, rvec, tvec = marker_pose(c, size, self.K, self.dist)  # solvePnP: rotación (eje por ángulo) y traslación en m
                if not ok:
                    continue
                # drawFrameAxes(img, K, dist, rvec, tvec, longitud). Longitud en las mismas unidades que tvec (metros).
                # Ejes: x rojo, y verde, z azul.
                cv2.drawFrameAxes(debug, self.K, self.dist, rvec, tvec, size / 2)
                pose = self.to_pose(msg.header, rvec, tvec)
                self.broadcast(pose, f"aruco_{marker_id}")  # un frame TF por marcador
                if i == 0:                      # solo el primero se publica como pose
                    self.pose_pub.publish(pose)
                    self.publish_in_target_frame(pose)

        out = self.bridge.cv2_to_imgmsg(debug, "bgr8")
        out.header = msg.header                 # [BUENA]
        self.debug_pub.publish(out)

    @staticmethod
    def to_pose(header, rvec, tvec) -> PoseStamped:
        """PoseStamped en el frame de la imagen a partir de rvec y tvec de OpenCV."""
        pose = PoseStamped()
        pose.header = header                       # [BUENA] stamp y frame de la imagen, no now(): la pose es de ese instante
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in tvec)
        q = rvec_to_quaternion(rvec)               # ROS usa cuaterniones (x, y, z, w), OpenCV vectores de rotación
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return pose

    def broadcast(self, pose: PoseStamped, child: str):
        """Publica en /tf la transformación padre (frame de la cámara) -> hijo (child)."""
        t = TransformStamped()                  # [TÍPICO]
        t.header = pose.header                  # header.frame_id es el PADRE de la transformación
        t.child_frame_id = child                # el frame nuevo que aparece en el árbol TF
        # TransformStamped usa translation/rotation en vez de position/orientation, hay que copiar campo a campo
        t.transform.translation.x = pose.pose.position.x
        t.transform.translation.y = pose.pose.position.y
        t.transform.translation.z = pose.pose.position.z
        t.transform.rotation = pose.pose.orientation  # aquí sí coinciden los tipos (Quaternion)
        self.tf_broadcaster.sendTransform(t)    # [TÍPICO]

    def publish_in_target_frame(self, pose: PoseStamped):
        target = str(self.get_parameter("target_frame").value)
        try:
            # transform(objeto, frame destino, timeout). Usa el stamp del objeto para buscar la TF de ese instante
            # y espera como mucho 50 ms a que esté disponible.
            self.base_pub.publish(self.tf_buffer.transform(pose, target, timeout=Duration(seconds=0.05)))  # [TÍPICO]
        except TransformException as e:     # [BUENA] árbol TF aún no listo: avisa y prueba con la siguiente imagen
            self.get_logger().warn(f"no TF {pose.header.frame_id} -> {target}: {e}", throttle_duration_sec=2.0)


def main():                                     # [BASE]
    rclpy.init()                                # [BASE]
    node = ArucoPose()                          # [BASE]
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
