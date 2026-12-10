"""Control y decisión para el paso entre la percepción y la acción (sin ROS).

Qué hace: utilidades básicas (saturar, zona muerta, ángulos y cuaterniones), un PID,
ayudas para decidir sin parpadeos (histéresis, confirmación, watchdog), control
visual hacia un objeto, ir a un punto, una máquina de estados de seguimiento y un
filtro de Kalman de velocidad constante.

Qué entra y qué sale: números y arrays de NumPy. Lo que sale son velocidades
(linear.x en m/s y angular.z en rad/s) listas para meter en un geometry_msgs/Twist,
o decisiones (True/False, estados).

Cómo se usa: todo es Python y NumPy puro, así que se puede probar con tests y luego
llamar desde el callback o el temporizador de un nodo. Tiempos en segundos,
distancias en metros o píxeles (se dice en cada docstring), ángulos en radianes.
Hay una copia idéntica en pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/control.py
(un test exige que sean iguales, así que si cambias este archivo, cópialo allí).

Convención de signos de ROS (REP 103) en la base del robot: x hacia delante, y a la
izquierda, z hacia arriba. angular.z positivo = girar a la izquierda (antihorario visto desde arriba).
"""

# Hace que las anotaciones de tipo no se evalúen al cargar el módulo (se guardan como texto).
from __future__ import annotations

import math

import numpy as np

# --------------------------------------------------------------- básicos


def clamp(x: float, low: float, high: float) -> float:
    """Limita x al intervalo [low, high] (saturación)."""
    return max(low, min(high, x))


def deadzone(x: float, width: float) -> float:
    """0 si |x| < width, x en caso contrario. Evita que el robot tiemble alrededor de la consigna."""
    return 0.0 if abs(x) < width else x


def wrap_angle(a: float) -> float:
    """Ángulo llevado al intervalo [-pi, pi), en radianes.

    Imprescindible al restar ángulos: la diferencia entre 179 y -179 grados son 2 grados, no 358.
    Funciona con ángulos negativos porque en Python el % con divisor positivo siempre da
    un resultado no negativo (en C, fmod no se comporta así).
    Alternativa que verás mucho: math.atan2(math.sin(a), math.cos(a)), que da (-pi, pi].
    Un bucle `while a > pi: a -= 2 * pi` también funciona, pero es más largo.
    """
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Cuaternión (x, y, z, w) de un giro solo alrededor de Z, yaw en radianes.

    Es el orden de geometry_msgs/Quaternion. Giro de ángulo a sobre el eje Z = (0, 0, sin(a/2), cos(a/2)).
    """
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Yaw (giro alrededor de Z) de un cuaternión, en radianes en [-pi, pi].

    Fórmula estándar de la convención ZYX (yaw, pitch, roll). atan2(y, x) da el ángulo
    con el cuadrante correcto, cosa que atan(y / x) no hace.
    Alternativas: tf_transformations.euler_from_quaternion([x, y, z, w])[2] (muy común en
    tutoriales de ROS 1 y ROS 2, pero en Humble hay que instalar ros-humble-tf-transformations)
    o scipy.spatial.transform.Rotation.from_quat([x, y, z, w]).as_euler("xyz")[2].
    Aquí va a mano para no añadir dependencias.
    """
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# --------------------------------------------------------------- PID


class PID:
    """PID con saturación de la salida y anti-windup (la integral se limita).

    u = kp * e + ki * integral(e dt) + kd * de/dt, con e el error (consigna menos medida).
    P reacciona al error actual, I quita el error que queda fijo, D frena los cambios rápidos.
    En una prueba suele bastar un P bien saturado (o un PI suave).

    kp, ki, kd: ganancias. Sus unidades son (unidades de salida) / (unidades del error),
        por segundo de error en ki y por error/segundo en kd.
    out_limit: |salida| máxima (por ejemplo la velocidad máxima del robot).
    i_limit: |integral| máxima, en unidades de error por segundo. Es el anti-windup: sin él,
        si la salida está saturada mucho rato la integral crece sin fin y luego el sistema
        se pasa de largo.
    """

    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 out_limit: float = math.inf, i_limit: float = math.inf):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit, self.i_limit = out_limit, i_limit
        self.reset()

    def reset(self):
        """Borra la memoria (integral y último error). Llámalo al cambiar de objetivo."""
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        """Orden para este error. dt: segundos desde la llamada anterior (> 0)."""
        # Integral por el método de Euler (suma de error * dt), saturada a +-i_limit.
        self.integral = clamp(self.integral + error * dt, -self.i_limit, self.i_limit)
        # Derivada por diferencias finitas. La primera vez no hay error anterior y vale 0,
        # así se evita un pico enorme en el arranque.
        # Alternativa frecuente en PID industriales: derivar la medida y no el error
        # (deriv = -(medida - medida_anterior) / dt), que no da un pico cuando cambia la
        # consigna. Aquí solo se recibe el error, así que se deriva el error.
        deriv = 0.0 if self.prev_error is None or dt <= 0 else (error - self.prev_error) / dt
        self.prev_error = error
        u = self.kp * error + self.ki * self.integral + self.kd * deriv
        return clamp(u, -self.out_limit, self.out_limit)


# --------------------------------------------------------------- ayudas para decidir


class Hysteresis:
    """Decisión sí/no con umbrales distintos para encender y apagar (sin parpadeo).

    Ejemplo: el objeto está "cerca" cuando la distancia < 0.30 y deja de estarlo solo
    cuando la distancia > 0.40. Con below=True (señales de "menor que") usa on < off.
    Con below=False (señales de "mayor que") se enciende con x > on y se apaga con x < off,
    así que usa on > off.
    """

    def __init__(self, on: float, off: float, below: bool = True):
        self.on, self.off, self.below = on, off, below
        self.state = False

    def update(self, x: float) -> bool:
        """Mete un valor y devuelve el estado actual."""
        if self.below:
            # Apagado: se enciende si x < on. Encendido: sigue encendido mientras x no pase de off.
            self.state = x < self.on if not self.state else not (x > self.off)
        else:
            self.state = x > self.on if not self.state else not (x < self.off)
        return self.state


class ConfirmCounter:
    """True solo después de n frames positivos seguidos. Un fallo lo pone a cero.

    Filtra falsos positivos sueltos a costa de n frames de retraso.
    """

    def __init__(self, n: int = 4):
        self.n = n
        self.count = 0

    def update(self, detected: bool) -> bool:
        self.count = self.count + 1 if detected else 0
        return self.count >= self.n


class Watchdog:
    """Avisa cuando una señal ha dejado de llegar. Llama a feed(t) con cada mensaje y a expired(t) en un temporizador.

    timeout: segundos sin mensajes para darla por perdida. t: tiempo actual en segundos,
    por ejemplo self.get_clock().now().nanoseconds * 1e-9 en un nodo (usa siempre el mismo reloj).
    """

    def __init__(self, timeout: float = 0.5):
        self.timeout = timeout
        self.last = None  # momento del último mensaje, None si aún no ha llegado ninguno

    def feed(self, t: float):
        self.last = t

    def expired(self, t: float) -> bool:
        # Sin ningún mensaje todavía también cuenta como caducado.
        return self.last is None or t - self.last > self.timeout


# --------------------------------------------------------------- control visual


def servo_command(cx: float, area: float, image_width: int, target_area: float,
                  k_ang: float = 1.0, k_lin: float = 0.3, max_ang: float = 0.6,
                  max_lin: float = 0.15, dead: float = 0.07) -> tuple[float, float]:
    """(linear.x, angular.z) para centrar un objeto en la imagen y acercarse según su tamaño aparente.

    cx: x del centro del objeto en píxeles. area: su área en píxeles cuadrados.
    image_width: ancho de la imagen en píxeles. target_area: área (px^2) a la que hay que parar.
    k_ang: rad/s por unidad de error normalizado. k_lin: m/s por unidad de error de tamaño.
    max_ang (rad/s) y max_lin (m/s): saturaciones. dead: zona muerta del error horizontal
    normalizado (0.07 = 7 % de media imagen).

    El error horizontal se normaliza a [-1, 1] (positivo = objeto a la derecha).
    Objeto a la derecha significa girar a la derecha, que es angular.z negativo en el frame
    de la base de ROS (z hacia arriba). Comprueba el signo en el robot real con una prueba corta.
    """
    half = image_width / 2
    # Error horizontal normalizado: -1 en el borde izquierdo, 0 en el centro, 1 en el derecho.
    ex = deadzone((cx - half) / half, dead)
    # El signo menos convierte "objeto a la derecha" en giro horario (angular.z negativo).
    ang = clamp(-k_ang * ex, -max_ang, max_ang)
    # Error de tamaño relativo: positivo si el objeto se ve más pequeño de lo deseado (está lejos).
    # Zona muerta del 10 % para no oscilar adelante y atrás.
    size_err = deadzone((target_area - area) / target_area, 0.1)
    lin = clamp(k_lin * size_err, -max_lin, max_lin)
    if abs(ex) > 0.5:  # muy descentrado: primero girar, no avanzar a ciegas
        lin = 0.0
    return lin, ang


def go_to_point(x: float, y: float, k_lin: float = 0.5, k_ang: float = 1.5,
                max_lin: float = 0.2, max_ang: float = 1.0, tol: float = 0.05) -> tuple[float, float, bool]:
    """(linear.x, angular.z, llegado) para ir a (x, y) dado en el frame del robot (x delante, y izquierda).

    x, y y tol en metros. k_lin en (m/s) por metro, k_ang en (rad/s) por radián.
    max_lin en m/s y max_ang en rad/s. Si el punto está en el frame del mapa, pásalo
    antes al del robot (con tf2 o con invert_transform de algo_utils).
    """
    dist = math.hypot(x, y)  # sqrt(x^2 + y^2): distancia en línea recta al objetivo
    if dist <= tol:
        return 0.0, 0.0, True
    # Ángulo hacia el objetivo visto desde el robot. Positivo = está a la izquierda = girar a la izquierda.
    angle = math.atan2(y, x)
    ang = clamp(k_ang * angle, -max_ang, max_ang)
    # Solo avanza si está más o menos de cara (|ángulo| < 0.5 rad, unos 29 grados). Si no, gira en el sitio.
    lin = clamp(k_lin * dist, 0.0, max_lin) if abs(angle) < 0.5 else 0.0
    return lin, ang, False


class FollowerLogic:
    """Máquina de estados SEARCH -> CENTER -> APPROACH -> DONE con confirmación y timeout.

    SEARCH: gira en el sitio buscando. CENTER: gira hasta tener el objeto centrado.
    APPROACH: avanza corrigiendo el rumbo. DONE: parado delante del objeto.

    step() recibe la detección actual (cx, area) o None y el tiempo, y devuelve
    (estado, linear, angular). Nunca se queda atascada: si pierde el objeto más de
    lost_timeout segundos vuelve a SEARCH desde cualquier estado.

    image_width (px), target_area (px^2): como en servo_command.
    confirm_frames: frames seguidos viéndolo para salir de SEARCH.
    center_tol: error horizontal normalizado para darlo por centrado.
    lost_timeout: segundos. search_speed: rad/s de giro mientras busca (positivo = izquierda).

    Flujo: el nodo llama a step() en cada imagen (o en un temporizador) y publica en /cmd_vel
    el (linear, angular) que devuelve. Los estados son cadenas de texto para que se lean
    bien en los logs. En otros sitios verás un Enum de Python o la librería SMACH/FlexBE,
    que se usan cuando hay muchos estados.
    """

    SEARCH, CENTER, APPROACH, DONE = "SEARCH", "CENTER", "APPROACH", "DONE"

    def __init__(self, image_width: int, target_area: float, confirm_frames: int = 3,
                 center_tol: float = 0.07, lost_timeout: float = 0.5, search_speed: float = 0.3):
        self.w = image_width
        self.target_area = target_area
        self.confirm = ConfirmCounter(confirm_frames)
        self.center_tol = center_tol
        self.watchdog = Watchdog(lost_timeout)
        self.search_speed = search_speed
        self.state = self.SEARCH

    def step(self, detection, t: float) -> tuple[str, float, float]:
        """Un paso de la máquina. detection: (cx, area) o None. t: tiempo actual en segundos."""
        seen = detection is not None
        confirmed = self.confirm.update(seen)
        if seen:
            self.watchdog.feed(t)
        # Perdido demasiado rato: vuelta a buscar, esté donde esté.
        if self.state != self.SEARCH and self.watchdog.expired(t):
            self.state = self.SEARCH
        if self.state == self.SEARCH:
            if confirmed:
                self.state = self.CENTER  # y sigue abajo en este mismo paso
            else:
                return self.state, 0.0, self.search_speed
        if not seen:  # dentro del timeout: quieto y a esperar
            return self.state, 0.0, 0.0
        cx, area = detection
        ex = (cx - self.w / 2) / (self.w / 2)  # error horizontal normalizado a [-1, 1]
        if self.state == self.CENTER and abs(ex) < self.center_tol:
            self.state = self.APPROACH
        # Al 90 % del área objetivo se da por llegado (antes de que la zona muerta de servo_command lo pare).
        if self.state == self.APPROACH and area >= 0.9 * self.target_area:
            self.state = self.DONE
        if self.state == self.DONE:
            return self.state, 0.0, 0.0
        lin, ang = servo_command(cx, area, self.w, self.target_area, dead=self.center_tol)
        if self.state == self.CENTER:  # centrando: solo girar
            lin = 0.0
        return self.state, lin, ang


# --------------------------------------------------------------- Kalman


class KalmanCV2D:
    """Filtro de Kalman de velocidad constante para un punto 2D. Estado [x, y, vx, vy].

    predict(dt) adelanta la estimación en el tiempo y update(z) la corrige con una medida.
    Si en un frame no hay detección, llama solo a predict().

    q: varianza de la aceleración aleatoria que se supone (ruido de proceso), en
       (unidades/s^2)^2. Más grande = confía menos en el modelo y sigue antes los giros bruscos.
    r: varianza del ruido de la medida, en unidades^2 (con píxeles, r = 4 es unos 2 px de
       desviación típica). Más grande = confía menos en las medidas y suaviza más.
    Las unidades (píxeles o metros) son las de las medidas que le metas.

    Flujo en un nodo: en cada imagen, primero predict(dt) con el tiempo desde la anterior y
    después update(z) si hay detección. Sin detección, solo predict().
    Alternativas: cv2.KalmanFilter (la de OpenCV, con las mismas matrices pero rellenándolas
    a mano como atributos transitionMatrix, measurementMatrix...) o la librería filterpy.
    Aquí va escrito con NumPy para que se vean las cinco ecuaciones del filtro.
    """

    def __init__(self, q: float = 1.0, r: float = 4.0):
        self.x = None                   # estado [x, y, vx, vy], None hasta la primera medida
        self.P = np.eye(4) * 100.0      # covarianza del estado: incertidumbre inicial grande
        self.q, self.R = q, np.eye(2) * r  # R: covarianza 2x2 del ruido de medida
        # H: matriz de observación. La medida z = H @ estado = [x, y] (la velocidad no se mide).
        self.H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], float)

    def predict(self, dt: float) -> np.ndarray:
        """Adelanta dt segundos. Devuelve la posición predicha [x, y], o None si aún no se ha inicializado."""
        if self.x is None:
            return None
        # F: modelo de movimiento. x_nuevo = x + vx * dt, y_nuevo = y + vy * dt, velocidades iguales.
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        # G: cómo afecta una aceleración (ax, ay) desconocida al estado en dt segundos:
        # posición += a * dt^2 / 2, velocidad += a * dt. Q = G @ G^T * q es la covarianza del ruido de proceso.
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x                           # predicción del estado
        self.P = F @ self.P @ F.T + G @ G.T * self.q  # la incertidumbre crece al predecir
        return self.x[:2].copy()  # copy() para que quien lo reciba no modifique el estado interno

    def update(self, z) -> np.ndarray:
        """Corrige con una medida z = (x, y). Devuelve la posición filtrada [x, y]."""
        z = np.asarray(z, float)
        if self.x is None:
            # Primera medida: arranca en ella con velocidad cero.
            self.x = np.array([z[0], z[1], 0.0, 0.0])
            return self.x[:2].copy()
        y = z - self.H @ self.x                    # innovación: medida menos lo que se esperaba medir
        S = self.H @ self.P @ self.H.T + self.R    # covarianza de la innovación (2x2)
        K = self.P @ self.H.T @ np.linalg.inv(S)   # ganancia de Kalman (4x2): cuánto creer a la medida
        self.x = self.x + K @ y                    # estado corregido
        self.P = (np.eye(4) - K @ self.H) @ self.P  # la incertidumbre baja tras medir
        return self.x[:2].copy()
