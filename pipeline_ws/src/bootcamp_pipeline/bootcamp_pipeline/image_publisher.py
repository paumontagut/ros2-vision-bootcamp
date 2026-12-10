"""Cámara falsa: publica imágenes desde un archivo, una carpeta, una webcam o una escena sintética.

Sirve para probar el resto del pipeline sin tener la cámara real conectada.

Publica:
    /camera/image_raw        (sensor_msgs/Image, codificación bgr8)
    /camera/camera_info      (sensor_msgs/CameraInfo, pinhole ideal, sin distorsión)
    /camera/depth/image_raw  (sensor_msgs/Image, 16UC1 en milímetros, alineada con el color)
                             solo si publish_depth es True

Parámetros:
    source               ruta a imagen, ruta a carpeta (*.png y *.jpg), índice de webcam ("0")
                         o "" para escena sintética
    scene                escena sintética, "colors" o "aruco"
    rate_hz              imágenes por segundo
    frame_id             frame que va en la cabecera de cada mensaje
    fx                   focal en píxeles para CameraInfo (se usa también como fy)
    publish_depth        si True publica también una profundidad falsa
    depth_background_mm  distancia del fondo en la profundidad falsa
    depth_object_mm      distancia de los objetos de color en la profundidad falsa

Ejecutar:
    ros2 run bootcamp_pipeline image_publisher --ros-args -p source:=/ruta/img.png
    ros2 run bootcamp_pipeline image_publisher --ros-args -p source:=0           # webcam
    ros2 run bootcamp_pipeline image_publisher                                  # escena de colores
    ros2 run bootcamp_pipeline image_publisher --ros-args -p scene:=aruco       # marcador ArUco en movimiento
"""

import glob                                     # buscar archivos con comodines (*.png)
import os

import cv2
import numpy as np
import rclpy                                    # [BASE] librería de ROS 2 para Python
from cv_bridge import CvBridge                  # [TÍPICO] convierte entre sensor_msgs/Image y arrays de OpenCV
from rclpy.node import Node                     # [BASE] clase de la que hereda todo nodo
from rclpy.executors import ExternalShutdownException  # [BUENA] para cerrar limpio con SIGTERM
from sensor_msgs.msg import CameraInfo, Image   # [TÍPICO] tipos estándar de cámara

from .vision import aruco_marker_image          # import relativo: vision.py está en este mismo paquete


def colors_scene(t: int) -> np.ndarray:
    """Un cuadrado rojo que se mueve y un círculo azul fijo sobre fondo oscuro. t es el número de frame."""
    # np.full(forma, valor, tipo). La forma es (alto, ancho, canales), en ese orden: filas primero.
    # 40 es el gris oscuro de fondo y uint8 es el tipo de imagen normal (0 a 255 por canal).
    img = np.full((480, 640, 3), 40, np.uint8)
    x = 100 + (t * 5) % 400                     # avanza 5 px por frame y vuelve a empezar al llegar a 400
    # cv2.rectangle(img, esquina1 (x, y), esquina2 (x, y), color, grosor). Ojo, OpenCV usa BGR,
    # así que (0, 0, 255) es ROJO. Grosor -1 significa relleno.
    cv2.rectangle(img, (x, 200), (x + 60, 260), (0, 0, 255), -1)
    # cv2.circle(img, centro (x, y), radio en px, color BGR, grosor). (255, 0, 0) es AZUL.
    cv2.circle(img, (500, 120), 35, (255, 0, 0), -1)
    return img


def aruco_scene(t: int, marker_id: int = 7, side_px: int = 120) -> np.ndarray:
    """Marcador ArUco (con su margen blanco) moviéndose de izquierda a derecha."""
    img = np.full((480, 640, 3), 90, np.uint8)  # fondo gris medio
    x = 120 + int(150 * np.sin(t * 0.05)) + 140  # vaivén senoidal de ±150 px alrededor de x = 260
    y = 180
    # Margen blanco ("quiet zone") alrededor del marcador. Sin él el detector no encuentra el borde negro.
    pad = side_px // 6
    cv2.rectangle(img, (x - pad, y - pad), (x + side_px + pad, y + side_px + pad), (255, 255, 255), -1)
    # Pega el marcador en la imagen. Con arrays de NumPy se indexa [filas (y), columnas (x)].
    # El marcador sale en gris (1 canal) y la imagen es BGR (3 canales), por eso se convierte con GRAY2BGR.
    img[y:y + side_px, x:x + side_px] = cv2.cvtColor(aruco_marker_image(marker_id, side_px), cv2.COLOR_GRAY2BGR)
    return img


# FLUJO: __init__ declara parámetros, crea publicadores, abre la fuente y crea un timer. Después
# rclpy.spin() llama a tick() cada 1/rate_hz segundos. tick() pide una imagen a next_frame(), monta
# Image, CameraInfo y (opcional) profundidad con el mismo stamp y las publica.
# Por qué un timer y no un `while rclpy.ok():` con publicar() y time.sleep(0.1): el timer deja a spin() atender
# todo lo demás (parámetros, servicios) entre frame y frame. Ver detector.py para más alternativas.
class ImagePublisher(Node):                     # [BASE] el nodo es una clase hija de Node
    def __init__(self):
        super().__init__("image_publisher")     # [BASE] nombre del nodo en `ros2 node list`
        # Parámetros: declare_parameter(nombre, valor por defecto). El tipo del valor fija el tipo del parámetro
        # ("" es string, 10.0 es double, False es bool, 1500 es int).
        self.declare_parameter("source", "")          # [TÍPICO] archivo, carpeta, índice de webcam o "" para sintético
        self.declare_parameter("scene", "colors")     # [TÍPICO] escena sintética, colors o aruco
        self.declare_parameter("rate_hz", 10.0)       # [TÍPICO]
        self.declare_parameter("frame_id", "camera_optical_frame")  # [BUENA] frame óptico (z hacia delante, x a la derecha, y hacia abajo, REP 103)
        self.declare_parameter("fx", 600.0)           # [EXTRA] focal en píxeles para CameraInfo
        self.declare_parameter("publish_depth", False)  # [EXTRA]
        self.declare_parameter("depth_background_mm", 1500)  # [EXTRA]
        self.declare_parameter("depth_object_mm", 800)       # [EXTRA]

        # Publicadores: (tipo, topic, profundidad de cola 10). Un entero equivale a QoS reliable con historial de 10.
        self.pub = self.create_publisher(Image, "/camera/image_raw", 10)             # [TÍPICO]
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 10)  # [TÍPICO] toda cámara publica su CameraInfo al lado
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", 10)  # [EXTRA]
        self.bridge = CvBridge()                # [TÍPICO] un solo objeto para todas las conversiones
        self.t = 0                              # contador de frames
        self.cap = None                         # webcam abierta, si la hay
        self.files = []                         # lista de imágenes a publicar en bucle

        source = str(self.get_parameter("source").value)  # [TÍPICO] leer parámetro (.value da el valor Python)
        if source.isdigit():                    # "0", "1"... es el índice de una webcam
            self.cap = cv2.VideoCapture(int(source))  # abre /dev/video<N>
        elif os.path.isdir(source):
            self.files = sorted(glob.glob(os.path.join(source, "*.png")) + glob.glob(os.path.join(source, "*.jpg")))
        elif source:                            # cualquier otra cadena no vacía se toma como una imagen suelta
            self.files = [source]
        self.get_logger().info(f"source={source or 'synthetic ' + str(self.get_parameter('scene').value)} "
                               f"files={len(self.files)}")  # [TÍPICO]
        # Temporizador: (periodo en segundos, callback). No hace falta guardarlo en self en rclpy
        # porque el nodo ya guarda una referencia. Si quisieras pararlo luego sí te convendría guardarlo.
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self.tick)  # [TÍPICO]

    def next_frame(self):
        """Devuelve la siguiente imagen BGR según la fuente, o None si la webcam falla."""
        if self.cap is not None:
            ok, frame = self.cap.read()         # read() devuelve (éxito, imagen)
            return frame if ok else None
        if self.files:
            return cv2.imread(self.files[self.t % len(self.files)])  # imread devuelve BGR, o None si no puede leer
        if self.get_parameter("scene").value == "aruco":
            return aruco_scene(self.t)
        return colors_scene(self.t)

    def camera_info(self, w: int, h: int) -> CameraInfo:
        """CameraInfo de una cámara pinhole ideal con focal fx = fy y centro óptico en el centro de la imagen."""
        f = float(self.get_parameter("fx").value)
        info = CameraInfo()
        info.width, info.height = w, h
        info.distortion_model = "plumb_bob"     # el modelo estándar de ROS: 5 coeficientes k1, k2, t1, t2, k3
        info.d = [0.0] * 5                      # todo a cero = sin distorsión
        # K es la matriz intrínseca 3x3 aplanada por filas: [fx 0 cx, 0 fy cy, 0 0 1]
        info.k = [f, 0.0, w / 2, 0.0, f, h / 2, 0.0, 0.0, 1.0]
        # R es la rotación de rectificación (solo importa en estéreo). Identidad en monocular.
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        # P es la matriz de proyección 3x4 por filas: [fx 0 cx Tx, 0 fy cy Ty, 0 0 1 0]. Tx = Ty = 0 en monocular.
        info.p = [f, 0.0, w / 2, 0.0, 0.0, f, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def fake_depth(self, frame: np.ndarray) -> np.ndarray:
        """Fondo a una distancia y todo lo saturado (los objetos de color) más cerca."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)  # en HSV el canal 1 (S) es la saturación, 0 a 255
        # frame.shape[:2] es (alto, ancho). uint16 porque la profundidad estándar es 16UC1 en milímetros.
        depth = np.full(frame.shape[:2], int(self.get_parameter("depth_background_mm").value), np.uint16)
        # Máscara booleana: donde la saturación pasa de 100 se pone la distancia de objeto.
        depth[hsv[:, :, 1] > 100] = int(self.get_parameter("depth_object_mm").value)
        return depth

    def tick(self):                             # [TÍPICO] callback del temporizador
        frame = self.next_frame()
        self.t += 1
        if frame is None:
            # throttle_duration_sec: como mucho un aviso cada 2 s, para no inundar la consola
            self.get_logger().warn("no frame", throttle_duration_sec=2.0)  # [BUENA]
            return
        stamp = self.get_clock().now().to_msg()  # [TÍPICO] hora actual del nodo como builtin_interfaces/Time
        frame_id = str(self.get_parameter("frame_id").value)

        # cv2_to_imgmsg(array, encoding). "bgr8" = 3 canales de 8 bits en orden BGR, lo que da OpenCV.
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")  # [TÍPICO]
        info = self.camera_info(frame.shape[1], frame.shape[0])  # shape es (alto, ancho, canales), así que [1] es el ancho
        msgs = [msg, info]
        if self.get_parameter("publish_depth").value:
            # "16UC1" = 1 canal de enteros sin signo de 16 bits, la convención de ROS para profundidad en mm
            msgs.append(self.bridge.cv2_to_imgmsg(self.fake_depth(frame), encoding="16UC1"))
        for m in msgs:                         # [BUENA] mismo stamp en todos: los sincronizadores (message_filters) lo usan para emparejar
            m.header.stamp = stamp
            m.header.frame_id = frame_id       # [BUENA] sin frame_id, TF y RViz no saben dónde está la imagen
        self.pub.publish(msg)                  # [TÍPICO]
        self.info_pub.publish(info)
        if len(msgs) == 3:                     # hay profundidad
            self.depth_pub.publish(msgs[2])


def main():                                     # [BASE] punto de entrada, lo apunta entry_points en setup.py
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    node = ImagePublisher()                     # [BASE]
    try:
        rclpy.spin(node)                        # [BASE] bucle que reparte timers y mensajes a los callbacks
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM sin Traceback
        pass
    finally:                                    # [BUENA] limpiar siempre
        try:
            node.destroy_node()                 # [BUENA] libera publicadores, suscriptores y timers
        except KeyboardInterrupt:               # [EXTRA] con ros2 launch, Ctrl+C llega dos veces (terminal y launch) y el segundo cae aquí
            pass
        rclpy.try_shutdown()                    # [BUENA] cierra ROS 2 sin fallar si ya estaba cerrado


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con python3 image_publisher.py
    main()
