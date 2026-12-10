"""TF2 en un archivo: TF estático, listener con lookup y transformar puntos y poses.

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no hay TF en ROS 2. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los nodos reales lo tienen.
  [BUENA]     Buena práctica. El nodo funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

La versión mínima de este patrón son solo las líneas [BASE]. Publicar un TF estático:

    from geometry_msgs.msg import TransformStamped
    from tf2_ros import StaticTransformBroadcaster

    self.static = StaticTransformBroadcaster(self)
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = "base_link", "camera_link"
    t.transform.rotation.w = 1.0
    self.static.sendTransform(t)

Leer una transformación (dentro de un callback, nunca en __init__):

    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException

    self.buffer = Buffer()
    self.listener = TransformListener(self.buffer, self)
    try:
        t = self.buffer.lookup_transform("base_link", "camera_link", Time())
    except TransformException:
        return

Ejecutar:  python3 tf_example.py
Publica base_link, camera_link y camera_optical_frame (estáticos, en cadena) y cada
segundo pasa a base_link un punto que la cámara ve 1 m delante.

Reglas:
  * lookup_transform(destino, origen, tiempo) significa "dame el frame origen expresado en destino".
  * Time() (cero) significa "la más reciente disponible". Usa el stamp del mensaje si los objetos se mueven.
  * Captura siempre TransformException. Al arrancar el árbol todavía no está completo.
  * Transforma el mensaje stamped entero (con su header), no números sueltos.

Cómo funciona por dentro:
  TF son dos topics normales con mensajes tf2_msgs/TFMessage (listas de TransformStamped).
    /tf         transformaciones que cambian (odometría, articulaciones). Hay que republicarlas
                todo el rato, cada una con su hora.
    /tf_static  transformaciones fijas (dónde está atornillada la cámara). Se publican una vez
                con QoS transient_local, que guarda el último mensaje para quien llegue tarde.
  El Buffer junta todo en un árbol (cada frame tiene un solo padre) con historial de los
  últimos 10 s. lookup_transform busca el camino entre los dos frames en el árbol, encadena
  las transformaciones del camino e interpola en el tiempo pedido. Si falta un eslabón o la
  hora pedida queda fuera del historial, lanza una TransformException.
  El TransformListener es solo el suscriptor a esos dos topics que va llenando el Buffer, así
  que solo recibe algo mientras el nodo gira (spin).

  Flujo en este archivo:
    __init__   publica los dos TF estáticos y crea Buffer y listener.
    spin       el listener recibe /tf_static y llena el Buffer.
    on_timer   cada segundo, lookup_transform y buffer.transform. Los primeros ticks pueden
               fallar porque el Buffer aún está vacío, por eso el try.

Por qué está escrito así y qué alternativas verás en otros sitios:

  TF estático desde código (lo que usamos) frente a la herramienta de terminal o de launch:

        ros2 run tf2_ros static_transform_publisher --x 0.1 --z 0.5 --pitch 0.3 \\
            --frame-id base_link --child-frame-id camera_link

    En Humble cada opción va con nombre (--x, --y, --z, --roll, --pitch, --yaw, --frame-id,
    --child-frame-id) y las que no pongas valen 0. La forma antigua, que verás en muchos
    tutoriales, es posicional "x y z yaw pitch roll padre hijo". Ojo, el orden es yaw pitch
    roll, al revés de lo habitual. En Humble todavía funciona pero avisa de que está obsoleta.
    En un robot real lo normal es que los TF fijos salgan del URDF con robot_state_publisher.

  euler_to_quaternion propia frente a tf_transformations.quaternion_from_euler.
    Muchos tutoriales usan el paquete tf_transformations, que no viene con ROS 2 y hay que
    instalar aparte. El tutorial oficial de TF2 en Python también define su propia función.

  buffer.transform(mensaje, frame) frente a hacer las cuentas a mano.
    La alternativa es pedir el TransformStamped con lookup_transform y aplicarlo con
    tf2_geometry_msgs.do_transform_point(p, t). buffer.transform hace las dos cosas y además
    usa el frame y la hora del header del mensaje, así no se mezclan frames por error.

  Time() frente a la hora del mensaje.
    Time() pide la última transformación disponible, cómodo para TF estáticos. Para algo que se
    mueve (una detección en una imagen) usa el stamp de la imagen, para ver dónde estaba el
    robot cuando se tomó la foto.
"""

import math                                     # [EXTRA] senos y cosenos para el cuaternión

import rclpy                                    # [BASE] la librería de ROS 2 para Python
import tf2_geometry_msgs  # noqa: F401          # [TÍPICO] solo con importarlo, buffer.transform sabe convertir PointStamped, PoseStamped...
from geometry_msgs.msg import PointStamped, TransformStamped  # [BASE] TransformStamped. [TÍPICO] PointStamped
from rclpy.duration import Duration             # [BUENA] para el timeout de lookup_transform
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo
from rclpy.time import Time                     # [BASE] el tiempo que se pide a TF
from rclpy.executors import ExternalShutdownException   # [BUENA] para cerrar limpio con SIGTERM
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener  # [BASE]


def euler_to_quaternion(roll: float, pitch: float, yaw: float):  # [EXTRA] rclpy no trae esta conversión (tf_transformations es un paquete aparte)
    """(x, y, z, w) a partir de roll, pitch y yaw en radianes (giros sobre X, Y y Z fijos)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


# make_tf(padre, hijo, (x, y, z) en metros, (roll, pitch, yaw) en radianes, stamp) devuelve un TransformStamped.
def make_tf(parent, child, xyz, rpy, stamp) -> TransformStamped:  # [EXTRA] ayuda propia, no es de ROS
    t = TransformStamped()                      # [BASE] el mensaje de una transformación
    t.header.stamp = stamp                      # [BUENA] cuándo es válida (en un TF estático vale para siempre)
    t.header.frame_id, t.child_frame_id = parent, child  # [BASE] frame padre y frame hijo
    # float(): los campos float64 de un mensaje no aceptan int (AssertionError: must be of type 'float').
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)  # [BASE] posición del hijo en el padre
    q = t.transform.rotation                    # [BASE] la rotación va como cuaternión (x, y, z, w)
    q.x, q.y, q.z, q.w = euler_to_quaternion(*rpy)  # [BASE] si la dejas a cero (w=0) el cuaternión no es válido
    return t


class TfExample(Node):                          # [BASE] tu nodo es una clase hija de Node
    def __init__(self):
        super().__init__("tf_example")          # [BASE] nombre del nodo en `ros2 node list`
        stamp = self.get_clock().now().to_msg()  # [BUENA] hora actual del reloj del nodo, como mensaje
        # StaticTransformBroadcaster(nodo) publica en /tf_static con QoS transient_local, así que quien se
        # conecte más tarde también recibe el último envío.
        self.static = StaticTransformBroadcaster(self)  # [BASE] guardarlo en self es la convención (en C++ es obligatorio)
        # sendTransform acepta un TransformStamped o una lista. En Python (Humble) cada envío sustituye
        # al anterior, así que todos los estáticos de un mismo broadcaster van juntos en una sola lista.
        self.static.sendTransform([             # [BASE]
            make_tf("base_link", "camera_link", (0.1, 0.0, 0.5), (0.0, 0.3, 0.0), stamp),   # [EXTRA] cámara inclinada 0.3 rad hacia abajo
            # Frame óptico: z hacia delante, x a la derecha, y hacia abajo (convención de las cámaras).
            make_tf("camera_link", "camera_optical_frame", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2), stamp),  # [EXTRA]
        ])
        # Buffer() guarda las transformaciones recibidas (10 s por defecto). Lo consultas tú, por eso va en self.
        self.buffer = Buffer()                  # [BASE]
        # TransformListener(buffer, nodo) se suscribe a /tf y /tf_static y va llenando el buffer.
        self.listener = TransformListener(self.buffer, self)  # [BASE] guardarlo en self es la convención (en C++ es obligatorio)
        # Timer: (periodo en segundos, función).
        self.create_timer(1.0, self.on_timer)   # [TÍPICO]

    def on_timer(self):                         # [TÍPICO] callback del temporizador
        p = PointStamped()                      # [TÍPICO] un punto con header (frame y stamp)
        p.header.frame_id = "camera_optical_frame"  # [BASE] en qué frame están las coordenadas
        p.header.stamp = Time().to_msg()        # [TÍPICO] stamp cero significa usar la transformación más reciente
        p.point.z = 1.0                         # [EXTRA] 1 m delante de la lente (z óptico)
        try:
            # lookup_transform(destino, origen, tiempo, timeout=espera máxima). Devuelve un TransformStamped.
            t = self.buffer.lookup_transform("base_link", "camera_optical_frame", Time(),  # [BASE]
                                             timeout=Duration(seconds=0.1))  # [BUENA] el timeout corto evita bloquear el callback
            # transform(mensaje stamped, frame destino) usa el frame y el stamp del header del mensaje.
            q = self.buffer.transform(p, "base_link")  # [TÍPICO] necesita el import de tf2_geometry_msgs
        except TransformException as e:         # [BASE] al arrancar el árbol aún no está completo
            self.get_logger().warn(f"TF not ready: {e}")  # [BUENA] avisar y reintentar en el siguiente tick
            return
        tr = t.transform.translation            # [EXTRA] posición de la cámara en base_link
        self.get_logger().info(f"camera at ({tr.x:.2f}, {tr.y:.2f}, {tr.z:.2f}) in base_link, "
                               f"point 1 m ahead -> ({q.point.x:.3f}, {q.point.y:.3f}, {q.point.z:.3f})")  # [TÍPICO] el print de ROS


def main():                                     # [BASE] el punto de entrada
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    node = TfExample()                          # [BASE]
    try:
        rclpy.spin(node)                        # [BASE] sin girar, el listener no recibe nada y el buffer queda vacío
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM no muestran un Traceback
        pass
    finally:                                    # [BUENA] limpiar siempre, aunque haya error
        try:
            node.destroy_node()                 # [BUENA] libera publicadores, suscriptores y timers
        except KeyboardInterrupt:               # [EXTRA] con `ros2 launch`, Ctrl+C manda dos SIGINT y el segundo llega aquí
            pass
        rclpy.try_shutdown()                    # [BUENA] cierra ROS 2 (try_ no falla si ya estaba cerrado)


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con `python3 tf_example.py`
    main()
