"""Robot diferencial falso: integra /cmd_vel en odometría y publica el TF odom a base_link.

Cada línea lleva una etiqueta para que sepas si es imprescindible o no:
  [BASE]      Imprescindible. Sin esto no hay TF dinámico ni odometría. Está en cualquier tutorial oficial.
  [TÍPICO]    No es obligatorio, pero casi todos los nodos reales lo tienen.
  [BUENA]     Buena práctica. El nodo funciona sin ello, pero en una prueba o en producción se espera.
  [EXTRA]     Añadido para enseñar una función concreta. Puedes borrarlo sin que nada se rompa.

Muestra un broadcaster de TF dinámico y nav_msgs/Odometry. Sirve para cerrar el lazo
sin simulador. Lánzalo junto al follower o cualquier nodo que publique en /cmd_vel.

La versión mínima de este patrón son solo las líneas [BASE] (publicar un TF que cambia):

    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    self.tf = TransformBroadcaster(self)          # en __init__
    ...
    t = TransformStamped()                        # en cada tick del timer
    t.header.stamp = self.get_clock().now().to_msg()
    t.header.frame_id, t.child_frame_id = "odom", "base_link"
    t.transform.translation.x = self.x
    t.transform.rotation.w = 1.0
    self.tf.sendTransform(t)

Ejecutar:  python3 fake_robot.py
Probar:    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
           ros2 topic echo /odom --once
           ros2 run tf2_ros tf2_echo odom base_link
           rviz2  (Fixed Frame = odom, añade TF)

Qué entra y qué sale:
  Suscribe   /cmd_vel  (geometry_msgs/Twist)  velocidad pedida, solo linear.x y angular.z.
  Publica    /odom     (nav_msgs/Odometry)    pose y velocidad integradas.
  Publica    TF odom a base_link en /tf, a rate_hz.
  Parámetros rate_hz (Hz de integración) y cmd_timeout (s sin órdenes antes de pararse).

Qué hace cada comando de prueba:
  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
      Publica sin parar a 10 Hz (-r 10). Argumentos en orden: topic, tipo y mensaje en YAML.
      Los campos que no pones valen 0. Hay que repetirlo porque el watchdog para el robot
      si pasa más de cmd_timeout sin recibir nada.
  ros2 topic echo /odom --once
      Imprime un solo mensaje de /odom y termina.
  ros2 run tf2_ros tf2_echo odom base_link
      Imprime cada segundo dónde está base_link visto desde odom (primero el frame de
      referencia, luego el que quieres localizar).
  rviz2
      Visualizador. Fixed Frame es el frame desde el que se dibuja todo.

Cómo funciona por dentro (flujo de ejecución):
  on_cmd   cada vez que llega un Twist, guarda v y w y apunta la hora.
  step     el timer lo llama rate_hz veces por segundo. Comprueba el watchdog, avanza la pose
           un paso dt con el modelo uniciclo y publica la misma pose como TF y como /odom.
  Los dos callbacks corren en el mismo hilo (rclpy.spin), así que no hace falta proteger
  self.v ni self.w con locks.

Por qué está escrito así y qué alternativas verás en otros sitios:

  TF y /odom a la vez. Son dos consumidores distintos. TF lo usan rviz y cualquier
  lookup_transform. /odom lo usan los nodos que quieren la velocidad o la covarianza (Nav2,
  robot_localization). Los drivers reales y el plugin diff_drive de Gazebo suelen
  publicar los dos.

  Frames odom y base_link. Son los nombres de la convención REP 105. odom es un frame fijo
  que nace donde arranca el robot y base_link va pegado al robot. Por encima suele haber
  map, que publica el localizador (AMCL, SLAM).

  Watchdog. Si el nodo que manda /cmd_vel se cuelga, el último comando se quedaría aplicado
  para siempre. Pararse sin órdenes recientes es lo que hacen los controladores reales
  (por ejemplo diff_drive_controller de ros2_control, con su parámetro cmd_vel_timeout).

  En un robot real, este nodo lo sustituye el controlador de la base (ros2_control) o el
  plugin del simulador. Aquí existe para cerrar el lazo sin nada de eso.
"""

import math                                     # [BASE] cos, sin y pi para integrar la pose

import rclpy                                    # [BASE] la librería de ROS 2 para Python
from geometry_msgs.msg import TransformStamped, Twist  # [BASE] TransformStamped para el TF. [TÍPICO] Twist es el tipo de /cmd_vel
from nav_msgs.msg import Odometry               # [TÍPICO] el mensaje estándar de odometría
from rclpy.node import Node                     # [BASE] la clase de la que hereda todo nodo
from rclpy.executors import ExternalShutdownException   # [BUENA] para cerrar limpio con SIGTERM
from tf2_ros import TransformBroadcaster        # [BASE] publica TF que cambian con el tiempo (en /tf)


class FakeRobot(Node):                          # [BASE] tu nodo es una clase hija de Node
    def __init__(self):
        super().__init__("fake_robot")          # [BASE] nombre del nodo en `ros2 node list`
        # Parámetros: (nombre, valor por defecto). El tipo del valor (50.0 es double) fija el tipo del parámetro.
        self.declare_parameter("rate_hz", 50.0)       # [TÍPICO] frecuencia de integración y publicación
        self.declare_parameter("cmd_timeout", 0.5)    # [BUENA] watchdog: parar si no llega cmd_vel en este tiempo (s)
        self.x = self.y = self.yaw = 0.0        # estado propio del nodo (pose), no es de ROS
        self.v = self.w = 0.0                   # estado propio del nodo (velocidad lineal y angular)
        self.last_cmd = self.get_clock().now()  # [BUENA] hora del último cmd_vel, para el watchdog
        # Suscriptor: (tipo, topic, función que se llama con cada mensaje, cola).
        # No hace falta guardarlo en self, el nodo ya guarda una referencia (en C++ sí hay que guardarlo).
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)  # [TÍPICO]
        # Publicador: (tipo, nombre del topic, profundidad de la cola). Aquí sí va en self porque se usa luego.
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)  # [TÍPICO]
        # TransformBroadcaster(nodo) crea un publicador en /tf. Va en self porque lo usas en cada tick.
        self.tf = TransformBroadcaster(self)    # [BASE]
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)  # [TÍPICO] paso de integración en segundos
        # Timer: (periodo en segundos, función).
        self.create_timer(self.dt, self.step)   # [BASE] un TF dinámico se publica periódicamente

    def on_cmd(self, msg: Twist):               # [TÍPICO] callback del suscriptor
        self.v, self.w = msg.linear.x, msg.angular.z  # [TÍPICO] un diferencial solo usa linear.x y angular.z
        self.last_cmd = self.get_clock().now()  # [BUENA] para el watchdog

    def step(self):                             # [BASE] callback del timer
        now = self.get_clock().now()            # [BASE] la misma hora para el TF y la odometría
        # Restar dos Time da un Duration. .nanoseconds * 1e-9 lo pasa a segundos.
        if (now - self.last_cmd).nanoseconds * 1e-9 > float(self.get_parameter("cmd_timeout").value):  # [BUENA] watchdog
            self.v = self.w = 0.0               # [BUENA] sin órdenes recientes, el robot se para
        # Modelo uniciclo: x hacia delante, yaw antihorario (angular.z positivo gira a la izquierda).
        self.x += self.v * math.cos(self.yaw) * self.dt  # [EXTRA] integración de Euler
        self.y += self.v * math.sin(self.yaw) * self.dt  # [EXTRA]
        self.yaw = (self.yaw + self.w * self.dt + math.pi) % (2 * math.pi) - math.pi  # [EXTRA] deja el ángulo en [-pi, pi)
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)  # [BASE] cuaternión de un giro solo en z

        t = TransformStamped()                  # [BASE] el mensaje de una transformación
        t.header.stamp = now.to_msg()           # [BASE] la hora actual. TF usa el stamp para interpolar y para descartar datos viejos
        t.header.frame_id, t.child_frame_id = "odom", "base_link"  # [BASE] padre y hijo (REP 105)
        t.transform.translation.x, t.transform.translation.y = self.x, self.y  # [BASE]
        t.transform.rotation.z, t.transform.rotation.w = qz, qw  # [BASE] x e y del cuaternión quedan a 0
        self.tf.sendTransform(t)                # [BASE] publica en /tf

        odom = Odometry()                       # [TÍPICO] la misma pose, más la velocidad, como topic
        odom.header = t.header                  # [TÍPICO] mismo stamp y frame_id (odom)
        odom.child_frame_id = "base_link"       # [TÍPICO] frame en el que se expresa la velocidad (twist)
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y  # [TÍPICO]
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw    # [TÍPICO]
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w  # [TÍPICO]
        self.odom_pub.publish(odom)             # [TÍPICO] publicar en /odom


def main():                                     # [BASE] el punto de entrada
    rclpy.init()                                # [BASE] arranca ROS 2 en este proceso
    node = FakeRobot()                          # [BASE]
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


if __name__ == "__main__":                      # [BASE] permite ejecutarlo con `python3 fake_robot.py`
    main()
