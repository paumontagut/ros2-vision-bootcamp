"""Llamar a un servicio desde dentro de un callback sin que se bloquee.

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no funciona el patrón. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los nodos reales lo tienen.
  [BUENA]     Buena práctica. El nodo funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

La versión mínima de este patrón son solo las líneas [BASE] (opción 1, la preferida):

    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    class Caller(Node):
        def __init__(self):
            super().__init__("caller")
            self.cli = self.create_client(Trigger, "/capture")
            self.create_timer(1.0, self.on_timer)

        def on_timer(self):
            self.cli.call_async(Trigger.Request()).add_done_callback(
                lambda f: print(f.result().message))

    rclpy.init()
    rclpy.spin(Caller())

Ejecutar:  python3 service_example.py server     (terminal 1)
           python3 executors_example.py          (terminal 2)

El problema. Con el executor por defecto (un solo hilo), un callback que se queda
esperando el resultado de un servicio ocupa ese único hilo, así que la respuesta
nunca se procesa y el nodo se queda colgado.

Dos soluciones, las dos están aquí:
  1. call_async + add_done_callback. No se espera nunca. Vale con cualquier executor. Es la preferida.
  2. MultiThreadedExecutor + callbacks en grupos distintos. El timer espera el Future
     mientras otro hilo procesa la respuesta.

Cómo funciona por dentro:
  Executor. Es el que ejecuta los callbacks. En cada vuelta mira qué está listo (timers
  vencidos, mensajes, respuestas de servicio) y llama a sus callbacks. rclpy.spin usa uno de
  un solo hilo (SingleThreadedExecutor), así que hace las cosas de una en una.
  MultiThreadedExecutor reparte los callbacks listos entre varios hilos.

  Grupos de callbacks. Con varios hilos, el grupo decide qué puede solaparse.
    MutuallyExclusiveCallbackGroup  nunca corren dos callbacks del grupo a la vez.
    ReentrantCallbackGroup          sus callbacks pueden correr a la vez, incluso el mismo dos veces.
  Si no indicas grupo, todo va al grupo por defecto del nodo, que es MutuallyExclusive. Por eso
  con varios hilos pero sin grupos la opción 2 seguiría bloqueada: el timer que espera y la
  respuesta que tiene que llegar estarían en el mismo grupo (probado en Humble, sale "timeout").

  Flujo de la opción 2 en este archivo:
    hilo A  fix_blocking_wait (grupo de timers) envía la petición y espera en el while.
    hilo B  procesa la respuesta (grupo del cliente, que está libre) y completa el Future.
    hilo A  ve future.done() y sigue.

Por qué está escrito así y qué alternativas verás en otros sitios:

  Hilo aparte que hace spin y llamadas síncronas desde main (muy habitual en clase):

        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
        resultado = node.cli.call(Trigger.Request())   # bloquea hasta la respuesta

    Funciona porque el hilo de spin procesa la respuesta mientras main espera. Es cómodo para
    scripts que hacen una secuencia de pasos, pero no sirve para llamar desde un callback.

  Por qué preferimos la opción 1. No necesita hilos ni grupos, no puede bloquearse y es la
  que usan los tutoriales oficiales. La opción 2 solo compensa si el código de después de la
  llamada es largo y queda más claro escrito en línea.

  Por qué hay que usar service_is_ready y no wait_for_service en los callbacks.
    wait_for_service duerme en bucle hasta que aparece el servidor y mientras tanto ese
    callback tiene ocupado su hilo. service_is_ready contesta al momento.
"""

import time                                     # [EXTRA] solo para la espera activa de la opción 2

import rclpy                                    # [BASE] la librería de ROS 2 para Python
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup  # [EXTRA] solo hace falta para la opción 2
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # [BUENA] cierre limpio. [EXTRA] varios hilos (opción 2)
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo
from std_srvs.srv import Trigger                # [BASE] el tipo de servicio que se llama


class Caller(Node):                             # [BASE] tu nodo es una clase hija de Node
    def __init__(self):
        super().__init__("caller")              # [BASE] nombre del nodo en `ros2 node list`
        # Un grupo MutuallyExclusive no ejecuta nunca dos de sus callbacks a la vez. Grupos distintos sí
        # pueden correr en paralelo si el executor tiene varios hilos. Sin grupo, todo va al grupo por
        # defecto del nodo, que es MutuallyExclusive (y entonces la opción 2 se bloquearía).
        self.client_group = MutuallyExclusiveCallbackGroup()  # [EXTRA] grupo para la respuesta del cliente
        self.timer_group = MutuallyExclusiveCallbackGroup()   # [EXTRA] grupo para los dos timers
        # Cliente: (tipo de servicio, nombre). callback_group va con nombre, es opcional.
        self.cli = self.create_client(Trigger, "/capture", callback_group=self.client_group)  # [BASE] el cliente. [EXTRA] el grupo
        # Timer: (periodo en segundos, función). Los dos comparten grupo, así que nunca se solapan entre sí.
        self.create_timer(1.0, self.fix_async, callback_group=self.timer_group)          # [BASE] el timer. [EXTRA] el grupo
        self.create_timer(1.5, self.fix_blocking_wait, callback_group=self.timer_group)  # [EXTRA] opción 2

    def fix_async(self):
        """Opción 1: disparar y olvidarse. La respuesta se atiende en otro callback."""
        if not self.cli.service_is_ready():     # [BUENA] comprobar sin esperar (wait_for_service dejaría el callback parado mientras espera)
            # throttle_duration_sec: como mucho un mensaje cada 3 s aunque se llame más a menudo.
            self.get_logger().warn("waiting for /capture", throttle_duration_sec=3.0)  # [BUENA]
            return
        # call_async devuelve un Future al momento. add_done_callback ejecuta la lambda cuando llega la respuesta.
        self.cli.call_async(Trigger.Request()).add_done_callback(  # [BASE]
            lambda f: self.get_logger().info(f"async reply: {f.result().message}"))  # [BASE] f es el Future ya completado

    def fix_blocking_wait(self):
        """Opción 2: esperar dentro del callback. Solo funciona con MultiThreadedExecutor y grupos separados."""
        if not self.cli.service_is_ready():     # [BUENA]
            return
        future = self.cli.call_async(Trigger.Request())  # [EXTRA] el mismo envío que en la opción 1
        start = time.time()                     # [BUENA] para poner un límite a la espera
        while not future.done() and time.time() - start < 2.0:  # [EXTRA] espera activa, con tope de 2 s
            time.sleep(0.01)                    # [EXTRA] mientras tanto otro hilo procesa la respuesta (grupo del cliente)
        msg = future.result().message if future.done() else "timeout"  # [BUENA] no llames a result() si no ha terminado
        self.get_logger().info(f"blocking reply: {msg}")  # [TÍPICO] el print de ROS


def main():                                     # [BASE] el punto de entrada
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    node = Caller()                             # [BASE]
    # MultiThreadedExecutor(num_threads): número de hilos que ejecutan callbacks. Sin argumento, uno por núcleo.
    executor = MultiThreadedExecutor(num_threads=4)  # [EXTRA] solo hace falta para la opción 2. La 1 va con rclpy.spin
    executor.add_node(node)                     # [EXTRA] el executor hará girar este nodo
    try:
        executor.spin()                         # [BASE] girar para siempre (equivale a rclpy.spin, pero con varios hilos)
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM no muestran un Traceback
        pass
    finally:                                    # [BUENA] limpiar siempre, aunque haya error
        try:
            node.destroy_node()                 # [BUENA] libera clientes y timers
        except KeyboardInterrupt:               # [EXTRA] con `ros2 launch`, Ctrl+C manda dos SIGINT y el segundo llega aquí
            pass
        rclpy.try_shutdown()                    # [BUENA] cierra ROS 2 (try_ no falla si ya estaba cerrado)


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con `python3 executors_example.py`
    main()
