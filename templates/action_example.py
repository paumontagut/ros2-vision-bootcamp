"""Acción: servidor y cliente con feedback, resultado y cancelación (example_interfaces/Fibonacci).

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no hay acción de ROS 2. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los servidores y clientes reales lo tienen.
  [BUENA]     Buena práctica. Funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

La versión mínima de este patrón son solo las líneas [BASE]. Servidor:

    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionServer
    from example_interfaces.action import Fibonacci

    class Server(Node):
        def __init__(self):
            super().__init__("fibonacci_server")
            ActionServer(self, Fibonacci, "/fibonacci", self.execute)

        def execute(self, goal_handle):
            goal_handle.succeed()
            return Fibonacci.Result(sequence=[0, 1])

    rclpy.init()
    rclpy.spin(Server())

Cliente (envía un objetivo y espera el resultado fuera de cualquier callback):

    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from example_interfaces.action import Fibonacci

    rclpy.init()
    node = Node("fibonacci_client")
    client = ActionClient(node, Fibonacci, "/fibonacci")
    client.wait_for_server()
    future = client.send_goal_async(Fibonacci.Goal(order=8))
    rclpy.spin_until_future_complete(node, future)
    result_future = future.result().get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    print(result_future.result().result.sequence)

Ejecutar el servidor:  python3 action_example.py server
Ejecutar el cliente:   python3 action_example.py client          (order 8)
                       python3 action_example.py client cancel   (cancela tras el primer feedback)
Desde la terminal:     ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 5}" --feedback

Una acción es una tarea larga con objetivo (goal), avisos de progreso (feedback),
resultado final (result) y la opción de cancelarla. El mismo patrón de cliente sirve
para Nav2 (nav2_msgs/action/NavigateToPose en /navigate_to_pose) o MoveIt. Solo
cambian el tipo de acción, el nombre y los campos del objetivo.
"""

import sys                                      # [EXTRA] para leer "server", "client" o "cancel" de la línea de comandos
import time                                     # [EXTRA] solo para simular trabajo lento con time.sleep

import rclpy                                    # [BASE] la librería de ROS 2 para Python
from example_interfaces.action import Fibonacci  # [BASE] el tipo de acción (define Goal, Feedback y Result)
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse  # [BASE] ActionClient y ActionServer. [TÍPICO] las respuestas
from rclpy.callback_groups import ReentrantCallbackGroup  # [BUENA] para atender la cancelación mientras se ejecuta el objetivo
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # [BUENA] cierre limpio y varios hilos
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo


class Server(Node):                             # [BASE] el servidor de acción vive dentro de un nodo
    def __init__(self):
        super().__init__("fibonacci_server")    # [BASE] nombre del nodo en `ros2 node list`
        # ActionServer(nodo, tipo de acción, nombre de la acción, execute_callback). Esos cuatro van en ese orden.
        # El resto son opcionales y con nombre:
        #   goal_callback    decide si se acepta un objetivo (por defecto acepta todos)
        #   cancel_callback  decide si se acepta una cancelación (por defecto RECHAZA todas)
        #   callback_group   en qué grupo corren sus callbacks
        # Reentrante + MultiThreadedExecutor: la petición de cancelar se atiende mientras execute sigue corriendo.
        # Guardarlo en self es la convención. En rclpy el nodo ya guarda una referencia (en C++ sí es obligatorio).
        self.server = ActionServer(self, Fibonacci, "/fibonacci", execute_callback=self.execute,  # [BASE]
                                   goal_callback=self.on_goal,          # [TÍPICO] validar el objetivo
                                   cancel_callback=self.on_cancel,      # [TÍPICO] sin esto no se puede cancelar nunca
                                   callback_group=ReentrantCallbackGroup())  # [BUENA]

    def on_goal(self, goal_request):            # [TÍPICO] recibe el Goal antes de aceptarlo
        return GoalResponse.ACCEPT if goal_request.order >= 0 else GoalResponse.REJECT  # [TÍPICO] rechazar objetivos sin sentido

    def on_cancel(self, goal_handle):           # [TÍPICO] se llama cuando el cliente pide cancelar
        return CancelResponse.ACCEPT            # [TÍPICO] aceptar solo marca la petición, execute decide cuándo parar

    def execute(self, goal_handle):             # [BASE] el trabajo de verdad. goal_handle.request es el Goal recibido
        seq = [0, 1]
        feedback = Fibonacci.Feedback()         # [TÍPICO] mensaje de progreso
        for i in range(1, goal_handle.request.order):
            if goal_handle.is_cancel_requested:  # [TÍPICO] comprobar a menudo si piden cancelar
                goal_handle.canceled()          # [TÍPICO] estado final CANCELED
                self.get_logger().info("goal canceled")  # [TÍPICO] el print de ROS
                return Fibonacci.Result(sequence=seq)    # [TÍPICO] se devuelve un resultado aunque se cancele
            seq.append(seq[i] + seq[i - 1])
            feedback.sequence = seq
            goal_handle.publish_feedback(feedback)  # [TÍPICO] envía el progreso al cliente
            time.sleep(0.3)                     # [EXTRA] simula trabajo lento (aquí vale porque corre en su propio hilo)
        goal_handle.succeed()                   # [BASE] estado final SUCCEEDED. Si no marcas ninguno, rclpy avisa y lo da por ABORTED
        return Fibonacci.Result(sequence=seq)   # [BASE] execute siempre devuelve un Result


class Client(Node):                             # [BASE] el cliente también es un nodo
    def __init__(self, cancel: bool):
        super().__init__("fibonacci_client")    # [BASE]
        # ActionClient(nodo, tipo de acción, nombre de la acción). Guárdalo en self porque lo usas para enviar.
        self.client = ActionClient(self, Fibonacci, "/fibonacci")  # [BASE]
        self.cancel = cancel                    # [EXTRA] si hay que cancelar tras el primer feedback
        self.goal_handle = None                 # [EXTRA] no lo llames self.handle, ese nombre ya lo usa rclpy.Node
        self.done = False                       # [EXTRA] marca para que main() sepa cuándo terminar

    def send(self, order: int):
        # wait_for_server(timeout_sec) espera al servidor y devuelve False si se agota el tiempo.
        if not self.client.wait_for_server(timeout_sec=3.0):  # [BUENA] sin timeout_sec esperaría para siempre
            self.get_logger().error("action server not available")  # [BUENA] avisar en vez de colgarse
            self.done = True
            return
        goal = Fibonacci.Goal(order=order)      # [BASE] el objetivo, con los campos del tipo de acción
        # send_goal_async(objetivo, feedback_callback=función) devuelve un Future que se completa cuando el
        # servidor acepta o rechaza. add_done_callback encadena la función que mira esa respuesta.
        self.client.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(self.on_goal_response)  # [BASE] el envío. [TÍPICO] el feedback_callback

    def on_goal_response(self, future):         # [BUENA] respuesta del servidor al objetivo, sin bloquear
        self.goal_handle = future.result()      # [BASE] un ClientGoalHandle
        if not self.goal_handle.accepted:       # [BUENA] el servidor puede rechazarlo (on_goal)
            self.get_logger().warn("goal rejected")
            self.done = True
            return
        # get_result_async() pide el resultado y devuelve otro Future, que se completa al terminar el objetivo.
        self.goal_handle.get_result_async().add_done_callback(self.on_result)  # [BASE]

    def on_feedback(self, fb_msg):              # [TÍPICO] llega un FeedbackMessage. El Feedback está en fb_msg.feedback
        self.get_logger().info(f"feedback {list(fb_msg.feedback.sequence)}")  # [TÍPICO]
        if self.cancel and self.goal_handle is not None:  # [EXTRA] cancelar una sola vez
            self.cancel = False
            self.goal_handle.cancel_goal_async()  # [EXTRA] pide cancelar. El servidor decide en on_cancel

    def on_result(self, future):                # [BASE] el resultado final
        # status es una constante de action_msgs/msg/GoalStatus: 4 SUCCEEDED, 5 CANCELED, 6 ABORTED.
        res = future.result()                   # [BASE] tiene .status y .result (el Fibonacci.Result)
        self.get_logger().info(f"result {list(res.result.sequence)} status {res.status}")  # [TÍPICO]
        self.done = True                        # [EXTRA]


def main():                                     # [BASE] el punto de entrada
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    try:
        if sys.argv[1:2] == ["server"]:         # [EXTRA] elegir el papel según el argumento
            # MultiThreadedExecutor() usa por defecto tantos hilos como núcleos tenga el PC.
            executor = MultiThreadedExecutor()  # [BUENA] con rclpy.spin (un hilo) la cancelación esperaría a que execute acabe
            executor.add_node(Server())         # [BUENA] el executor guarda el nodo y lo hace girar
            executor.spin()                     # [BASE] girar para siempre (aquí con el executor de varios hilos)
        else:
            node = Client(cancel="cancel" in sys.argv)  # [EXTRA]
            node.send(8)                        # [EXTRA] objetivo order=8
            # Girar a pasos de 0.1 s hasta tener el resultado. Sin girar, ningún callback se ejecuta.
            while rclpy.ok() and not node.done:  # [EXTRA] rclpy.ok() pasa a False tras Ctrl+C
                rclpy.spin_once(node, timeout_sec=0.1)  # [BASE]
    except (KeyboardInterrupt, ExternalShutdownException):  # [BUENA] Ctrl+C o SIGTERM no muestran un Traceback
        pass
    finally:                                    # [BUENA] limpiar siempre, aunque haya error
        rclpy.try_shutdown()                    # [BUENA] cierra ROS 2 (try_ no falla si ya estaba cerrado)


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con `python3 action_example.py`
    main()
