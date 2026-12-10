"""Nodo mínimo: publicador, suscriptor, temporizador y parámetros (con validación en vivo).

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no hay nodo de ROS 2. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los nodos reales lo tienen (pub, sub, timer, parámetros).
  [BUENA]     Buena práctica. El nodo funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

El nodo de ROS 2 más pequeño posible son solo las líneas [BASE]:

    import rclpy
    from rclpy.node import Node

    class Minimal(Node):
        def __init__(self):
            super().__init__("minimal")

    def main():
        rclpy.init()
        rclpy.spin(Minimal())

Ejecutar:  python3 node_minimal.py
Probar:    ros2 topic pub --once /in std_msgs/msg/String "{data: hola}"
           ros2 topic echo /out
           ros2 param set /minimal gain 3.0     (aceptado)
           ros2 param set /minimal gain -1.0    (rechazado por on_params)
"""

import rclpy                                    # [BASE] la librería de ROS 2 para Python
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo
from std_msgs.msg import String                 # [TÍPICO] el tipo de mensaje que publicas o recibes
from rclpy.executors import ExternalShutdownException   # [BUENA] para cerrar limpio con SIGTERM
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult  # [EXTRA] descripción y validación de parámetros


class Minimal(Node):                            # [BASE] tu nodo es una clase hija de Node
    def __init__(self):
        super().__init__("minimal")             # [BASE] "minimal" es el nombre que verás en `ros2 node list`

        # Parámetros. Se declaran SIEMPRE antes de leerlos (si no, get_parameter da error).
        # El segundo argumento es el valor por defecto, y su tipo (1.0 es double, 1 sería int) fija el tipo del parámetro.
        self.declare_parameter("gain", 1.0,     # [TÍPICO] declarar parámetro con valor por defecto
                               ParameterDescriptor(description="must be >= 0"))  # [EXTRA] texto que sale en `ros2 param describe`
        self.declare_parameter("rate_hz", 2.0)  # [TÍPICO]
        self.add_on_set_parameters_callback(self.on_params)  # [EXTRA] valida cambios hechos con `ros2 param set`

        # Publicador: (tipo, nombre del topic, profundidad de la cola). El 10 es el valor estándar.
        # Pasar un número equivale a QoS "reliable". Para cámaras usa qos_profile_sensor_data (ver docs/02_ros2.md, QoS).
        self.pub = self.create_publisher(String, "/out", 10)                 # [TÍPICO]
        # Suscriptor: (tipo, topic, función que se llama con cada mensaje, cola).
        self.sub = self.create_subscription(String, "/in", self.on_msg, 10)  # [TÍPICO] guardarlo en self es la convención (en C++ es obligatorio o se destruye)
        # Temporizador: (periodo en segundos, función). Aquí el periodo sale del parámetro rate_hz.
        self.timer = self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.on_timer)  # [TÍPICO]
        self.last = "nothing yet"               # estado propio del nodo, no es de ROS

    def on_params(self, params):                # [EXTRA] se ejecuta ANTES de aceptar un cambio de parámetro
        for p in params:
            if p.name == "gain" and p.value < 0:
                return SetParametersResult(successful=False, reason="gain must be >= 0")  # rechaza el cambio
        return SetParametersResult(successful=True)  # acepta el cambio

    def on_msg(self, msg: String):              # [TÍPICO] callback del suscriptor, recibe el mensaje ya decodificado
        self.last = msg.data                    # [BUENA] callbacks cortos: guarda el dato y procesa en otro sitio
        self.get_logger().info(f"got '{msg.data}'")  # [TÍPICO] el print de ROS (sale con nivel y nombre del nodo)

    def on_timer(self):                         # [TÍPICO] callback del temporizador
        gain = self.get_parameter("gain").value  # [BUENA] leerlo cada vez hace que `ros2 param set` tenga efecto en vivo
        self.pub.publish(String(data=f"{self.last} x{gain}"))  # [TÍPICO] crear el mensaje y publicarlo


def main():                                     # [BASE] el punto de entrada (lo que apunta entry_points en setup.py)
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    node = Minimal()                            # [BASE]
    try:
        rclpy.spin(node)                        # [BASE] bucle infinito que reparte mensajes y timers a los callbacks
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM no muestran un Traceback
        pass
    finally:                                    # [BUENA] limpiar siempre, aunque haya error
        try:
            node.destroy_node()                 # [BUENA] libera publicadores, suscriptores y timers
        except KeyboardInterrupt:               # [EXTRA] con `ros2 launch`, Ctrl+C manda dos SIGINT y el segundo llega aquí
            pass
        rclpy.try_shutdown()                    # [BUENA] cierra ROS 2 (try_ no falla si ya estaba cerrado)


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con `python3 node_minimal.py`
    main()
