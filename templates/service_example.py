"""Servicio: servidor y cliente (std_srvs/Trigger y std_srvs/SetBool).

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no hay servicio de ROS 2. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los nodos reales lo tienen.
  [BUENA]     Buena práctica. El nodo funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

La versión mínima de este patrón son solo las líneas [BASE]. Servidor:

    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    class Server(Node):
        def __init__(self):
            super().__init__("service_server")
            self.create_service(Trigger, "/capture", self.on_capture)

        def on_capture(self, request, response):
            response.success = True
            return response

    rclpy.init()
    rclpy.spin(Server())

Cliente (pide una vez y espera la respuesta fuera de cualquier callback):

    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    rclpy.init()
    node = Node("service_client")
    cli = node.create_client(Trigger, "/capture")
    cli.wait_for_service()
    future = cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future)
    print(future.result().message)

Ejecutar el servidor:  python3 service_example.py server
Ejecutar el cliente:   python3 service_example.py client
Desde la terminal:     ros2 service call /capture std_srvs/srv/Trigger
                       ros2 service call /enable std_srvs/srv/SetBool "{data: false}"

Un servicio es una petición corta con respuesta. Nunca lo llames y esperes el
resultado dentro de un callback con el executor de un solo hilo, porque se
bloquea para siempre (el único hilo está esperando y nadie procesa la respuesta).
Usa call_async + add_done_callback (como abajo) o mira executors_example.py.
"""

import sys                                      # [EXTRA] solo para leer "server" o "client" de la línea de comandos

import rclpy                                    # [BASE] la librería de ROS 2 para Python
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo
from rclpy.executors import ExternalShutdownException   # [BUENA] para cerrar limpio con SIGTERM
from std_srvs.srv import SetBool, Trigger       # [BASE] el tipo de servicio (define los campos de petición y respuesta)


class Server(Node):                             # [BASE] el servidor es un nodo normal
    def __init__(self):
        super().__init__("service_server")      # [BASE] nombre del nodo en `ros2 node list`
        self.enabled = True                     # estado propio del nodo, no es de ROS
        self.count = 0                          # estado propio del nodo, no es de ROS
        # Servidor: (tipo de servicio, nombre del servicio, función que atiende cada petición).
        # No hace falta guardarlo en self, el nodo ya guarda una referencia (en C++ sí hay que guardarlo).
        self.create_service(Trigger, "/capture", self.on_capture)  # [BASE]
        self.create_service(SetBool, "/enable", self.on_enable)    # [EXTRA] segundo servicio, para ver uno con datos en la petición

    # Callback del servidor: (petición recibida, respuesta vacía ya creada por rclpy que tú rellenas).
    def on_capture(self, request, response):    # [BASE]
        if not self.enabled:                    # [EXTRA] lógica de ejemplo
            response.success, response.message = False, "disabled"  # [BASE] rellenar los campos de la respuesta
            return response
        self.count += 1
        response.success, response.message = True, f"capture {self.count}"  # [BASE] Trigger.Response tiene success y message
        return response                         # [BASE] hay que devolverla siempre. Si devuelves None, rclpy lanza TypeError

    def on_enable(self, request, response):     # [EXTRA] callback de SetBool
        self.enabled = request.data             # SetBool.Request tiene un único campo, data (bool)
        response.success, response.message = True, f"enabled={self.enabled}"
        return response                         # [BASE] igual que arriba, siempre devolver la respuesta


class Client(Node):                             # [BASE] el cliente también es un nodo
    def __init__(self):
        super().__init__("service_client")      # [BASE]
        # Cliente: (tipo de servicio, nombre del servicio). Guárdalo en self porque lo usas para llamar.
        self.cli = self.create_client(Trigger, "/capture")  # [BASE]
        self.done = False                       # [EXTRA] marca para que main() sepa cuándo terminar
        # wait_for_service(timeout_sec) espera a que exista el servidor y devuelve False si se agota el tiempo.
        if not self.cli.wait_for_service(timeout_sec=3.0):  # [BUENA] sin timeout_sec esperaría para siempre
            self.get_logger().error("service /capture not available")  # [BUENA] avisar en vez de colgarse
            self.done = True
            return
        # call_async(petición) envía la petición y devuelve al momento un Future (la respuesta llegará luego).
        future = self.cli.call_async(Trigger.Request())  # [BASE] Trigger.Request() está vacía, no lleva campos
        # add_done_callback(función) hace que se llame a on_reply cuando llegue la respuesta, sin esperar aquí.
        future.add_done_callback(self.on_reply)  # [BUENA] el patrón que nunca bloquea, vale también dentro de un callback

    def on_reply(self, future):                 # [BUENA] recibe el Future ya completado
        res = future.result()                   # [BASE] la respuesta (Trigger.Response)
        self.get_logger().info(f"success={res.success} message='{res.message}'")  # [TÍPICO] el print de ROS
        self.done = True                        # [EXTRA]


def main():                                     # [BASE] el punto de entrada
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    node = Server() if sys.argv[1:2] == ["server"] else Client()  # [EXTRA] elegir el papel según el argumento
    try:
        if isinstance(node, Server):
            rclpy.spin(node)                    # [BASE] el servidor gira para siempre atendiendo peticiones
        else:
            # El cliente gira a pasos de 0.1 s (spin_once con timeout_sec) hasta tener la respuesta.
            # Equivale a rclpy.spin_until_future_complete, pero aquí el Future se crea dentro del nodo.
            while rclpy.ok() and not node.done:  # [EXTRA] rclpy.ok() pasa a False tras Ctrl+C
                rclpy.spin_once(node, timeout_sec=0.1)  # [BASE] sin girar, la respuesta nunca se procesa
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM no muestran un Traceback
        pass
    finally:                                    # [BUENA] limpiar siempre, aunque haya error
        try:
            node.destroy_node()                 # [BUENA] libera servicios, clientes y timers
        except KeyboardInterrupt:               # [EXTRA] con `ros2 launch`, Ctrl+C manda dos SIGINT y el segundo llega aquí
            pass
        rclpy.try_shutdown()                    # [BUENA] cierra ROS 2 (try_ no falla si ya estaba cerrado)


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con `python3 service_example.py`
    main()
