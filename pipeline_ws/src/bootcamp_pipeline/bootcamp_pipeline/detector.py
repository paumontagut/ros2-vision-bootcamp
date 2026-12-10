"""Detector de colores: entra una imagen, salen detecciones y una imagen de depuración.

Se suscribe a:
    /camera/image_raw       (sensor_msgs/Image)
Publica:
    /detections             (geometry_msgs/PoseArray). Truco para no crear un mensaje propio:
                            position.x y position.y son el centroide en píxeles y position.z el área.
    /blobs                  (bootcamp_interfaces/BlobArray). Los mismos datos con etiqueta y ángulo,
                            ejemplo de mensaje propio.
    /detector/debug_image   (sensor_msgs/Image). La imagen con las detecciones dibujadas.

Parámetros (se pueden cambiar en vivo con `ros2 param set /detector <nombre> <valor>`):
    colors          lista de strings con los colores a buscar (claves de HSV_RANGES en vision.py)
    min_area        área mínima en píxeles para aceptar un blob
    use_sensor_qos  True para suscribirse con QoS de sensor (best effort). Solo se lee al arrancar.

Ejecutar:
    ros2 run bootcamp_pipeline detector
    ros2 run bootcamp_pipeline detector --ros-args -p colors:="[red]" -p min_area:=500.0

    ros2 run <paquete> <ejecutable> busca el ejecutable en install/<paquete>/lib/<paquete>/ (lo crea
    entry_points de setup.py). Antes hay que compilar y hacer `source install/setup.bash` en la terminal.
    --ros-args          lo que sigue son argumentos para ROS, no para el programa
    -p nombre:=valor    fija un parámetro al arrancar. El valor se lee como YAML: "[red]" es una lista,
                        500.0 un double. Las comillas son para que bash no interprete los corchetes.
    -r viejo:=nuevo     (no usado aquí) renombra un topic, por ejemplo -r /camera/image_raw:=/cam/img
"""

import rclpy                                    # [BASE]
from bootcamp_interfaces.msg import Blob, BlobArray  # [EXTRA] mensajes propios (paquete bootcamp_interfaces)
from cv_bridge import CvBridge                  # [TÍPICO] Image <-> array de OpenCV
from geometry_msgs.msg import Pose, PoseArray   # [TÍPICO]
from rclpy.node import Node                     # [BASE]
from rclpy.qos import qos_profile_sensor_data   # [BUENA] perfil QoS pensado para sensores
from rclpy.executors import ExternalShutdownException  # [BUENA]
from sensor_msgs.msg import Image               # [TÍPICO]

from .vision import detect_colors, draw_detections  # la visión pura (sin ROS) vive en vision.py


# ESTRUCTURA Y FLUJO
#   main() crea el nodo y llama a rclpy.spin(). __init__ solo PREPARA (parámetros, suscripción, publicadores)
#   y termina. Después spin() espera mensajes y, cada vez que llega una imagen a /camera/image_raw, llama
#   a on_image(msg). on_image detecta, publica tres topics y vuelve. Nadie llama a on_image a mano.
#
# POR QUÉ UNA CLASE QUE HEREDA DE Node (y no otras formas que verás)
#   Es la forma de la documentación oficial: el estado (bridge, publicadores) vive en self y los callbacks
#   son métodos. La alternativa sin clase, típica de ejemplos cortos o de ROS 1, es:
#       node = rclpy.create_node("detector")
#       pub = node.create_publisher(PoseArray, "/detections", 10)
#       def on_image(msg): ...           # usa pub como variable global
#       node.create_subscription(Image, "/camera/image_raw", on_image, 10)
#   Funciona igual, pero con varios callbacks y estado acaba lleno de variables globales.
#
# POR QUÉ rclpy.spin() (y no un bucle propio)
#   spin() es un bucle infinito que atiende callbacks hasta Ctrl+C. Lo alternativo es
#       while rclpy.ok():
#           rclpy.spin_once(node, timeout_sec=0.1)   # atiende como mucho un callback y vuelve
#           ... tu código ...
#   Útil si necesitas hacer algo entre callbacks, pero con spin() + timers queda más limpio. Igual con el
#   clásico de ROS 1, un `while rclpy.ok():` con publicar() y time.sleep(0.1) dentro. En ROS 2 se sustituye
#   por create_timer(0.1, callback), porque un sleep bloquea y mientras tanto no se atienden mensajes.
class Detector(Node):                           # [BASE]
    def __init__(self):
        super().__init__("detector")            # [BASE]
        self.declare_parameter("colors", ["red", "green", "blue"])  # [TÍPICO] una lista de str declara un parámetro STRING_ARRAY
        self.declare_parameter("min_area", 300.0)                   # [TÍPICO] 300.0 (no 300) para que sea double
        self.declare_parameter("use_sensor_qos", True)              # [EXTRA]
        # qos_profile_sensor_data es best effort con historial 5: si se pierde un frame no se reenvía,
        # lo que conviene con imágenes. Ojo, un suscriptor best effort sí recibe de un publicador reliable,
        # pero al revés no. Con 10 se usa reliable con cola de 10.
        qos = qos_profile_sensor_data if self.get_parameter("use_sensor_qos").value else 10  # [BUENA]

        self.bridge = CvBridge()                # [TÍPICO]
        # create_subscription(tipo, topic, callback, qos). Guardarlo en self es convención, en rclpy no es obligatorio.
        self.sub = self.create_subscription(Image, "/camera/image_raw", self.on_image, qos)  # [TÍPICO]
        # create_publisher(tipo, topic, 10). El 10 es la profundidad de cola con QoS reliable.
        self.pub = self.create_publisher(PoseArray, "/detections", 10)                      # [TÍPICO]
        self.blob_pub = self.create_publisher(BlobArray, "/blobs", 10)                      # [EXTRA]
        self.debug_pub = self.create_publisher(Image, "/detector/debug_image", 10)          # [BUENA] imagen de debug para verla en rqt_image_view

    def on_image(self, msg: Image):             # [TÍPICO] callback, se llama con cada imagen recibida
        # imgmsg_to_cv2(msg, desired_encoding). "bgr8" convierte si hace falta (por ejemplo desde rgb8).
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")  # [TÍPICO]
        # [BUENA] leer los parámetros en cada callback hace que `ros2 param set` tenga efecto al momento
        colors = list(self.get_parameter("colors").value)
        min_area = float(self.get_parameter("min_area").value)
        dets = detect_colors(frame, colors, min_area)  # lista de Detection (cx, cy, area, bbox, angle, label)

        out = PoseArray()
        out.header = msg.header                 # [BUENA] copia stamp y frame_id de la imagen original
        for d in dets:
            p = Pose()
            # Los campos de los mensajes son float64 estrictos: hay que pasar float, no int ni np.float32.
            p.position.x, p.position.y, p.position.z = float(d.cx), float(d.cy), float(d.area)
            p.orientation.w = 1.0               # cuaternión identidad (x = y = z = 0, w = 1). Todo a cero no es válido.
            out.poses.append(p)
        self.pub.publish(out)                   # [TÍPICO] se publica aunque esté vacío, así los demás saben que no hay nada

        # Un mensaje se puede construir pasando sus campos como argumentos con nombre
        blobs = BlobArray(header=msg.header)    # [EXTRA]
        blobs.blobs = [Blob(label=d.label, cx=float(d.cx), cy=float(d.cy), area=float(d.area), angle=float(d.angle))
                       for d in dets]
        self.blob_pub.publish(blobs)

        debug = self.bridge.cv2_to_imgmsg(draw_detections(frame, dets), encoding="bgr8")  # [BUENA]
        debug.header = msg.header
        self.debug_pub.publish(debug)
        # throttle_duration_sec=2.0: como mucho un mensaje cada 2 s aunque lleguen 30 imágenes por segundo
        self.get_logger().info(f"{len(dets)} detections", throttle_duration_sec=2.0)  # [BUENA]


def main():                                     # [BASE] punto de entrada (entry_points en setup.py)
    rclpy.init()                                # [BASE]
    node = Detector()                           # [BASE]
    try:
        rclpy.spin(node)                        # [BASE]
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM sin Traceback
        pass
    finally:
        try:
            node.destroy_node()                 # [BUENA]
        except KeyboardInterrupt:               # [EXTRA] bajo ros2 launch, Ctrl+C manda SIGINT dos veces (terminal y launch)
            pass
        rclpy.try_shutdown()                    # [BUENA]


if __name__ == "__main__":                      # [BASE]
    main()
