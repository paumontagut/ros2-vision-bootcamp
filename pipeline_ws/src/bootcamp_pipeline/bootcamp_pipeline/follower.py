"""Seguidor visual: entran blobs, salen comandos de velocidad, con máquina de estados y watchdog.

Se suscribe a:
    /blobs                 (bootcamp_interfaces/BlobArray, lo publica el detector)
Publica:
    /cmd_vel               (geometry_msgs/Twist, linear.x en m/s y angular.z en rad/s)
    /follower/state        (std_msgs/String: SEARCH, CENTER, APPROACH, DONE)
Servicio:
    /follower/set_target   (bootcamp_interfaces/SetTarget, cambia el color a seguir)

Parámetros:
    target_label   color a seguir
    image_width    ancho de la imagen en píxeles (para normalizar el error horizontal)
    target_area    área aparente en píxeles a la distancia objetivo (se puede ajustar en vivo)
    control_hz     frecuencia del bucle de control
    lost_timeout   segundos sin ver el objeto antes de volver a SEARCH

Probar:
    ros2 service call /follower/set_target bootcamp_interfaces/srv/SetTarget "{label: blue}"
    ros2 param set /follower target_area 8000.0

Diseño: el suscriptor solo guarda la última detección y un temporizador a control_hz
decide y publica. Así el control va a ritmo fijo aunque las imágenes lleguen lentas,
y el watchdog para el robot cuando dejan de llegar detecciones.
"""

import rclpy                                    # [BASE]
from bootcamp_interfaces.msg import BlobArray   # [EXTRA] mensaje propio
from bootcamp_interfaces.srv import SetTarget   # [EXTRA] servicio propio
from geometry_msgs.msg import Twist             # [TÍPICO] el mensaje estándar de velocidad de una base móvil
from rclpy.node import Node                     # [BASE]
from rclpy.parameter import Parameter           # [EXTRA] para cambiar un parámetro propio desde el código
from rclpy.executors import ExternalShutdownException  # [BUENA]
from std_msgs.msg import String                 # [TÍPICO]

from .control import FollowerLogic              # la máquina de estados, sin ROS, testeable por separado


# FLUJO: tres puntos de entrada que llama rclpy.spin(), nunca tu código:
#   on_blobs()       con cada BlobArray. Solo guarda (cx, area) y la hora. No publica nada.
#   on_timer()       control_hz veces por segundo. Decide con FollowerLogic y publica /cmd_vel y el estado.
#   on_set_target()  cuando alguien llama al servicio. Cambia el color y reinicia la máquina de estados.
# Como spin() es de un solo hilo, estos callbacks nunca se ejecutan a la vez y no hacen falta locks.
class Follower(Node):                           # [BASE]
    def __init__(self):
        super().__init__("follower")            # [BASE]
        self.declare_parameter("target_label", "red")    # [TÍPICO]
        self.declare_parameter("image_width", 640)       # [TÍPICO] int, sin decimales
        self.declare_parameter("target_area", 6000.0)    # [TÍPICO] área aparente (px) a la distancia objetivo
        self.declare_parameter("control_hz", 20.0)       # [TÍPICO]
        self.declare_parameter("lost_timeout", 0.5)      # [BUENA] en segundos

        self.logic = self.new_logic()
        self.latest = None           # (cx, area) del blob elegido, o None
        self.latest_time = None      # en segundos, cuándo llegó el último BlobArray
        self.last_state = None       # para loguear solo los cambios de estado

        # (tipo, topic, callback, cola 10). No se guarda en self: en rclpy el nodo mantiene la referencia.
        self.create_subscription(BlobArray, "/blobs", self.on_blobs, 10)          # [TÍPICO]
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)               # [TÍPICO]
        self.state_pub = self.create_publisher(String, "/follower/state", 10)     # [BUENA] publicar el estado ayuda a depurar
        # create_service(tipo, nombre, callback). El callback recibe (request, response) y debe devolver response.
        self.create_service(SetTarget, "/follower/set_target", self.on_set_target)  # [TÍPICO]
        self.create_timer(1.0 / float(self.get_parameter("control_hz").value), self.on_timer)  # [TÍPICO] periodo en segundos

    def new_logic(self) -> FollowerLogic:
        """Crea una máquina de estados nueva (empieza en SEARCH) con los parámetros actuales."""
        return FollowerLogic(image_width=int(self.get_parameter("image_width").value),
                             target_area=float(self.get_parameter("target_area").value),
                             lost_timeout=float(self.get_parameter("lost_timeout").value))

    def now(self) -> float:
        """Hora del reloj del nodo en segundos (float). Respeta use_sim_time si está activo."""
        return self.get_clock().now().nanoseconds * 1e-9  # Time de rclpy guarda nanosegundos enteros

    def on_blobs(self, msg: BlobArray):         # [TÍPICO] callback corto: solo guarda el dato
        label = str(self.get_parameter("target_label").value)
        mine = [b for b in msg.blobs if b.label == label]  # solo los blobs del color que se sigue
        self.latest = None
        if mine:
            best = max(mine, key=lambda b: b.area)      # el más grande suele ser el más cercano
            self.latest = (best.cx, best.area)
        self.latest_time = self.now()           # también se marca la hora si no había nada: "llegó un mensaje vacío"

    def on_timer(self):                         # [TÍPICO] bucle de control a ritmo fijo
        # Una detección de hace más de 0.25 s no cuenta como "vista" en este paso.
        fresh = self.latest if self.latest_time and self.now() - self.latest_time < 0.25 else None
        self.logic.target_area = float(self.get_parameter("target_area").value)   # [BUENA] ajuste en vivo con ros2 param set
        state, lin, ang = self.logic.step(fresh, self.now())
        cmd = Twist()                           # todo a cero por defecto
        # linear.x avanza (m/s), angular.z gira (rad/s, positivo = a la izquierda en base_link)
        cmd.linear.x, cmd.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=state))
        if state != self.last_state:            # loguear solo transiciones, no 20 veces por segundo
            self.get_logger().info(f"state {self.last_state} -> {state}")
            self.last_state = state

    def on_set_target(self, request, response):  # [TÍPICO] callback de servicio
        # request.label viene del cliente. response ya viene creado vacío, se rellena y se devuelve.
        if request.label not in ("red", "orange", "yellow", "green", "blue"):  # [BUENA] validar la petición
            response.success = False
            response.message = f"unknown label {request.label}"
            return response
        # [EXTRA] cambiar un parámetro propio desde código. Parameter(nombre, value=...) deduce el tipo del valor.
        # Así `ros2 param get /follower target_label` también refleja el cambio.
        self.set_parameters([Parameter("target_label", value=request.label)])
        self.logic = self.new_logic()            # vuelve a SEARCH para buscar el nuevo objetivo
        response.success = True
        response.message = f"following {request.label}"
        return response                          # [BASE] sin return el cliente recibe un error

    def stop(self):
        """Publica todo a cero: nunca dejes el robot moviéndose. Tras Ctrl+C el contexto puede no existir ya."""
        try:
            self.cmd_pub.publish(Twist())       # [BUENA] parada de seguridad al salir
        except Exception:  # noqa: BLE001  si ROS ya se cerró, publish lanza excepción y da igual
            pass


def main():                                     # [BASE]
    rclpy.init()                                # [BASE]
    node = Follower()                           # [BASE]
    try:
        rclpy.spin(node)                        # [BASE]
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM
        pass
    finally:
        node.stop()                             # [BUENA] antes de destruir el nodo, mandar velocidad cero
        try:
            node.destroy_node()                 # [BUENA]
        except KeyboardInterrupt:               # [EXTRA] bajo ros2 launch, Ctrl+C manda SIGINT dos veces
            pass
        rclpy.try_shutdown()                    # [BUENA]


if __name__ == "__main__":                      # [BASE]
    main()
