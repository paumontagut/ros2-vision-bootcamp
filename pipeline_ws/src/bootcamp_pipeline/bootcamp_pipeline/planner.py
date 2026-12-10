"""Planificador: convierte detecciones en píxeles en un único objetivo en coordenadas del mundo.

Se suscribe a:
    /detections     (geometry_msgs/PoseArray, centroides en píxeles en position.x/y)
Publica:
    /target         (geometry_msgs/PointStamped, coordenadas del mundo sobre el plano de trabajo, en metros)
    /target_marker  (visualization_msgs/Marker, una esfera para ver el objetivo en RViz)

Parámetros:
    pixel_points, world_points  4 o más puntos de referencia aplanados como [u1, v1, u2, v2, ...]
                                y [x1, y1, x2, y2, ...]. Con ellos se calcula una homografía.
    meters_per_pixel            escala simple que se usa si no hay homografía (origen en la esquina de la imagen)
    robot_origin                [x, y] del robot en el mundo. Se elige la detección más cercana a este punto.
    world_frame                 frame_id que se pone en /target
    smoothing_alpha             0 a 1. Peso de la medida nueva en el filtro exponencial (1 = sin suavizar).

Política: la detección más cercana a robot_origin, suavizada en el tiempo.
Solo se calcula la homografía al arrancar, así que cambiar pixel_points en vivo no tiene efecto.

Ejecutar:
    ros2 run bootcamp_pipeline planner --ros-args --params-file config/params.yaml
"""

import numpy as np
import rclpy                                    # [BASE]
from geometry_msgs.msg import PointStamped, PoseArray  # [TÍPICO]
from rclpy.node import Node                     # [BASE]
from rclpy.executors import ExternalShutdownException  # [BUENA]
from visualization_msgs.msg import Marker       # [BUENA] para dibujar cosas en RViz

from .algo import ExpFilter, nearest_first      # algoritmos puros, sin ROS
from .vision import pixel_to_plane, plane_homography


# FLUJO: __init__ lee los parámetros, calcula la homografía una sola vez y se suscribe a /detections.
# Cada PoseArray que llega dispara on_detections(): pasa cada centroide a metros (to_world), elige el más
# cercano a robot_origin, lo suaviza y publica /target y /target_marker. No hay timer: publica al ritmo
# al que llegan las detecciones.
class Planner(Node):                            # [BASE]
    def __init__(self):
        super().__init__("planner")             # [BASE]
        # [0.0] es un relleno: ROS 2 no deja declarar una lista vacía porque no sabría su tipo.
        # Una lista de floats declara un parámetro DOUBLE_ARRAY. Con menos de 8 valores se ignora.
        self.declare_parameter("pixel_points", [0.0])       # [TÍPICO]
        self.declare_parameter("world_points", [0.0])       # [TÍPICO]
        self.declare_parameter("meters_per_pixel", 0.001)   # [TÍPICO] 1 mm por píxel
        self.declare_parameter("robot_origin", [0.0, 0.0])  # [TÍPICO]
        self.declare_parameter("world_frame", "base_link")  # [TÍPICO] base_link es el frame estándar del cuerpo del robot (REP 105)
        self.declare_parameter("smoothing_alpha", 0.4)      # [TÍPICO]

        self.H = self._load_homography()        # matriz 3x3 o None
        self.filter = ExpFilter(float(self.get_parameter("smoothing_alpha").value))
        # (tipo, topic, callback, cola 10)
        self.sub = self.create_subscription(PoseArray, "/detections", self.on_detections, 10)  # [TÍPICO]
        self.pub = self.create_publisher(PointStamped, "/target", 10)                          # [TÍPICO]
        self.marker_pub = self.create_publisher(Marker, "/target_marker", 10)                  # [BUENA]

    def _load_homography(self):
        """Homografía píxel a plano si hay 4 o más pares de puntos válidos, si no None."""
        px = list(self.get_parameter("pixel_points").value)
        wd = list(self.get_parameter("world_points").value)
        if len(px) >= 8 and len(px) == len(wd):  # 8 números = 4 puntos (u, v), el mínimo para una homografía
            self.get_logger().info("using homography from parameters")
            # np.reshape(lista, (-1, 2)): de [u1, v1, u2, v2...] a una tabla de N filas y 2 columnas.
            # El -1 significa "las filas que salgan".
            return plane_homography(np.reshape(px, (-1, 2)), np.reshape(wd, (-1, 2)))
        self.get_logger().info("no homography, using meters_per_pixel scale")
        return None

    def to_world(self, u: float, v: float) -> np.ndarray:
        """Píxel (u, v) a punto (x, y) del plano en metros."""
        if self.H is not None:
            return pixel_to_plane(self.H, u, v)
        s = float(self.get_parameter("meters_per_pixel").value)
        return np.array([u * s, v * s])         # ojo, aquí x crece a la derecha e y hacia abajo, como en la imagen

    def on_detections(self, msg: PoseArray):    # [TÍPICO] callback del suscriptor
        if not msg.poses:                       # sin detecciones no se publica nada
            return
        world = [self.to_world(p.position.x, p.position.y) for p in msg.poses]
        origin = list(self.get_parameter("robot_origin").value)
        best = world[nearest_first(world, origin)[0]]  # nearest_first devuelve índices ordenados por distancia, [0] es el más cercano
        x, y = self.filter.update(best)         # media exponencial: alpha * nuevo + (1 - alpha) * anterior

        out = PointStamped()
        out.header.stamp = msg.header.stamp     # [BUENA] conserva la hora de la imagen original, no la de ahora
        out.header.frame_id = str(self.get_parameter("world_frame").value)  # [BUENA] el punto ya no está en el frame de la cámara
        out.point.x, out.point.y, out.point.z = float(x), float(y), 0.0     # float(): los campos float64 rechazan np.float32 (la homografía devuelve float32) con un AssertionError
        self.pub.publish(out)                   # [TÍPICO]
        self.marker_pub.publish(self.make_marker(out))

    @staticmethod
    def make_marker(point: PointStamped) -> Marker:
        """Esfera en el objetivo. En RViz: Add, By topic, /target_marker, con Fixed Frame = world_frame."""
        m = Marker()
        m.header = point.header
        m.ns, m.id = "target", 0                  # el mismo ns + id sustituye al marcador anterior en vez de acumular
        m.type, m.action = Marker.SPHERE, Marker.ADD  # ADD también sirve para modificar uno existente
        m.pose.position = point.point
        m.pose.orientation.w = 1.0                # cuaternión válido. Todo a cero da un aviso en RViz y no se dibuja bien.
        m.scale.x = m.scale.y = m.scale.z = 0.05  # diámetro en metros en cada eje
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.0, 1.0   # RGBA de 0 a 1. a = 0 es invisible (error clásico).
        return m


def main():                                     # [BASE]
    rclpy.init()                                # [BASE]
    node = Planner()                            # [BASE]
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
