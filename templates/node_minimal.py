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

Qué entra y qué sale:
  Suscribe   /in   (std_msgs/String)  guarda el último texto recibido.
  Publica    /out  (std_msgs/String)  cada 1/rate_hz segundos, "<último texto> x<gain>".
  Parámetros gain (double, >= 0, cambiable en vivo) y rate_hz (double, se lee solo al arrancar).

Ejecutar:  python3 node_minimal.py
Probar:    ros2 topic pub --once /in std_msgs/msg/String "{data: hola}"
           ros2 topic echo /out
           ros2 param set /minimal gain 3.0     (aceptado)
           ros2 param set /minimal gain -1.0    (rechazado por on_params)

Qué hace cada comando de prueba:
  ros2 topic pub --once /in std_msgs/msg/String "{data: hola}"
      Publica un mensaje y termina (--once). Los argumentos van en este orden: topic, tipo
      completo (paquete/msg/Tipo) y el contenido en YAML con los nombres de los campos.
      Sin --once lo repite a 1 Hz (cámbialo con -r).
  ros2 topic echo /out
      Se suscribe a /out e imprime cada mensaje. Sale con Ctrl+C.
  ros2 param set /minimal gain 3.0
      Pide al nodo /minimal que cambie gain a 3.0. Funciona porque todo nodo de rclpy crea solo
      unos servicios de parámetros (/minimal/set_parameters, /minimal/get_parameters...).

Cómo funciona por dentro (flujo de ejecución):
  1. rclpy.init() prepara ROS 2 en el proceso (lee los argumentos --ros-args de la línea de
     comandos e instala el manejador de Ctrl+C).
  2. Minimal() ejecuta __init__. super().__init__ crea el nodo de verdad y luego se crean el
     publicador, el suscriptor y el timer. Crearlos no ejecuta nada todavía, solo los registra.
  3. rclpy.spin(node) mete el nodo en un executor (el que reparte el trabajo) y entra en un
     bucle. En cada vuelta espera a que haya algo listo (un mensaje en /in, un timer vencido,
     una petición de parámetro) y llama al callback que toca. Todo ocurre en un solo hilo,
     así que nunca corren dos callbacks a la vez.
  4. Ctrl+C rompe el bucle y el bloque finally limpia.
  Tú nunca llamas a on_msg ni a on_timer. Los llama el executor desde spin.

Por qué está escrito así y qué alternativas verás en otros sitios:

  Clase que hereda de Node (lo que usamos) frente a rclpy.create_node sin clase.
    Los tutoriales oficiales de docs.ros.org usan la clase. El estado (self.last, self.pub)
    queda dentro del objeto y los callbacks son métodos, así que no hacen falta variables
    globales. La alternativa sin clase funciona igual y se ve en ejemplos cortos:

        rclpy.init()
        node = rclpy.create_node("minimal")
        pub = node.create_publisher(String, "/out", 10)
        node.create_timer(0.5, lambda: pub.publish(String(data="hola")))
        rclpy.spin(node)

  Qué hace super().__init__("minimal").
    Llama al constructor de Node, que es quien crea el nodo real en la capa de C (rcl), lo
    registra en el grafo con ese nombre y prepara su logger, su reloj, el parámetro
    use_sim_time y los servicios de parámetros. Sin esa línea, self no es todavía un nodo y
    cualquier create_* falla. Acepta más opciones con nombre, por ejemplo namespace="robot1".

  rclpy.spin (lo que usamos) frente a un bucle con spin_once.
    spin(node) es, por dentro, "mientras ROS siga vivo, spin_once". spin_once(node,
    timeout_sec=0.1) atiende como mucho un callback y vuelve, para que puedas hacer algo
    tuyo entre vuelta y vuelta. Es el estilo que se ve en código antiguo o de clase:

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            hacer_algo()

    Si el trabajo es periódico, mejor un timer y spin. Usa spin_once solo cuando necesites
    salir del bucle por tu cuenta (como el cliente de service_example.py).

  Timer (lo que usamos) frente a while con sleep.
    El estilo de ROS 1 (y de muchos profesores) es un bucle que publica y duerme:

        while rclpy.ok():
            pub.publish(msg)
            time.sleep(0.5)

    Mientras duerme nadie atiende los mensajes, así que los callbacks no se ejecutan nunca
    (salvo que metas spin_once en el bucle). Y node.create_rate(2).sleep(), el equivalente a
    rospy.Rate, se queda bloqueado para siempre si nadie hace spin en otro hilo, porque por
    dentro depende de un timer que despierta el executor. Con create_timer el executor llama
    a tu función a su hora, convive con los demás callbacks y respeta use_sim_time.
"""

import rclpy                                    # [BASE] la librería de ROS 2 para Python
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo
from std_msgs.msg import String                 # [TÍPICO] el tipo de mensaje que publicas o recibes
from rclpy.executors import ExternalShutdownException   # [BUENA] para cerrar limpio con SIGTERM
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult  # [EXTRA] descripción y validación de parámetros


# La clase solo PREPARA el nodo (en __init__) y define los callbacks. El que los ejecuta es el
# executor, desde rclpy.spin en main().
class Minimal(Node):                            # [BASE] tu nodo es una clase hija de Node
    def __init__(self):
        super().__init__("minimal")             # [BASE] crea el nodo real. "minimal" es el nombre que verás en `ros2 node list`

        # Parámetros. Se declaran SIEMPRE antes de leerlos (si no, get_parameter da error).
        # El segundo argumento es el valor por defecto, y su tipo (1.0 es double, 1 sería int) fija el tipo del parámetro.
        # Si lanzas con `--ros-args -p gain:=2.0` o con un YAML, ese valor sustituye al de por defecto.
        self.declare_parameter("gain", 1.0,     # [TÍPICO] declarar parámetro con valor por defecto
                               ParameterDescriptor(description="must be >= 0"))  # [EXTRA] texto que sale en `ros2 param describe`
        self.declare_parameter("rate_hz", 2.0)  # [TÍPICO]
        self.add_on_set_parameters_callback(self.on_params)  # [EXTRA] valida cambios hechos con `ros2 param set`

        # Publicador: (tipo, nombre del topic, profundidad de la cola). El 10 es el valor estándar.
        # La cola guarda los 10 últimos mensajes si el envío va más lento que tú. Pasar un número
        # equivale a QoS "reliable". Para cámaras usa qos_profile_sensor_data (ver docs/02_ros2.md, QoS).
        self.pub = self.create_publisher(String, "/out", 10)                 # [TÍPICO]
        # Suscriptor: (tipo, topic, función que se llama con cada mensaje, cola).
        # Se pasa self.on_msg SIN paréntesis, la función en sí, para que el executor la llame luego.
        self.sub = self.create_subscription(String, "/in", self.on_msg, 10)  # [TÍPICO] guardarlo en self es la convención (en C++ es obligatorio o se destruye)
        # Temporizador: (periodo en segundos, función). Aquí el periodo sale del parámetro rate_hz.
        # Como se lee una sola vez, cambiar rate_hz en vivo no cambia el periodo.
        self.timer = self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.on_timer)  # [TÍPICO]
        self.last = "nothing yet"               # estado propio del nodo, no es de ROS

    # Flujo de un cambio de parámetro: `ros2 param set` llama al servicio del nodo, rclpy llama a
    # on_params con la lista de cambios y solo los aplica si devuelve successful=True.
    def on_params(self, params):                # [EXTRA] se ejecuta ANTES de aceptar un cambio de parámetro
        for p in params:                        # params es una lista de rclpy.parameter.Parameter (con .name y .value)
            if p.name == "gain" and p.value < 0:
                return SetParametersResult(successful=False, reason="gain must be >= 0")  # rechaza el cambio
        return SetParametersResult(successful=True)  # acepta el cambio

    def on_msg(self, msg: String):              # [TÍPICO] callback del suscriptor, recibe el mensaje ya decodificado
        self.last = msg.data                    # [BUENA] callbacks cortos: guarda el dato y procesa en otro sitio
        self.get_logger().info(f"got '{msg.data}'")  # [TÍPICO] el print de ROS (sale con nivel y nombre del nodo)

    def on_timer(self):                         # [TÍPICO] callback del temporizador
        gain = self.get_parameter("gain").value  # [BUENA] leerlo cada vez hace que `ros2 param set` tenga efecto en vivo
        self.pub.publish(String(data=f"{self.last} x{gain}"))  # [TÍPICO] crear el mensaje y publicarlo


# main() es lo que ejecuta `ros2 run` cuando el nodo está en un paquete. En setup.py se enlaza con
# entry_points={"console_scripts": ["minimal = mi_paquete.node_minimal:main"]}
# (formato "nombre del ejecutable = paquete.módulo:función").
def main():                                     # [BASE] el punto de entrada (lo que apunta entry_points en setup.py)
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso (sin argumentos lee sys.argv)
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
