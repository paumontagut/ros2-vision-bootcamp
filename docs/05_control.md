# Control y decisión · chuleta

Lo que va entre "tengo una detección" y "el robot hace algo". Funciones probadas en [`snippets/control_utils.py`](../snippets/control_utils.py) (y `ExpFilter` en [`algo_utils.py`](../snippets/algo_utils.py)). El nodo completo está en [`follower.py`](../pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/follower.py).

## Reglas que evitan el 90% de los problemas

1. **Nunca decidas con un solo frame.** Pide N detecciones seguidas (`ConfirmCounter`), filtra (`ExpFilter`, `KalmanCV2D`) y usa histéresis en las decisiones on/off.
2. **Watchdog siempre.** Si no llega detección en 0,5 s, para el robot (`Watchdog`). Un robot que sigue con el último comando es el fallo más peligroso.
3. **Satura todo y pon zona muerta.** `clamp` en cada velocidad, `deadzone` en el error. Sin zona muerta el robot tiembla alrededor del objetivo.
4. **Separa percibir de controlar.** El callback de imagen solo guarda la última detección. Un timer a frecuencia fija decide y publica. Así el control no depende de lo que tarde la visión.
5. **Al terminar, publica `Twist()` a cero.** También al cerrar el nodo.

## Convenciones de `cmd_vel` (`geometry_msgs/Twist`)

| Campo | Unidad | Sentido (REP 103, `base_link`) |
| --- | --- | --- |
| `linear.x` | m/s | + hacia delante |
| `linear.y` | m/s | + hacia la izquierda (solo robots holonómicos) |
| `angular.z` | rad/s | + gira a la izquierda (antihorario visto desde arriba) |

**Signo del giro con visión:** objeto a la derecha de la imagen → `cx > ancho/2` → hay que girar a la derecha → `angular.z` **negativo**. Por eso `angular.z = -k * error_x`. Compruébalo con 2 segundos en el robot real antes de fiarte. Si el error crece en vez de bajar, el signo está al revés.

Valores prudentes para empezar: lineal 0,1 a 0,2 m/s y angular 0,3 a 0,6 rad/s.

## Visual servoing (centrar y acercarse)

```python
from control_utils import servo_command
lin, ang = servo_command(cx, area, image_width=640, target_area=6000)
```

- **Error horizontal** normalizado a [-1, 1]: `ex = (cx - w/2) / (w/2)`.
- **Distancia por tamaño aparente**: si el área es menor que la deseada, avanza. Con profundidad, usa la distancia real.
- Si el objeto está muy descentrado (`|ex| > 0,5`), primero gira y no avances (`lin = 0`).

## Ir a un punto (`go_to_point`)

Para un objetivo `(x, y)` en el frame del robot (por ejemplo `/aruco/pose_base` o `/objects/nearest_base`):

```python
lin, ang, arrived = go_to_point(x, y)   # gira hacia el punto y avanza cuando está alineado
```

Si el objetivo está en `map` u `odom`, primero pásalo a `base_link` con TF2 (`tf_buffer.transform(p, "base_link")`).

## PID

```python
pid = PID(kp=1.0, ki=0.1, kd=0.05, out_limit=0.5, i_limit=1.0)
u = pid.update(error, dt)        # dt en segundos, del reloj del nodo
```

| Término | Hace | Si es demasiado alto |
| --- | --- | --- |
| P | Reacciona al error actual | Oscila |
| I | Elimina el error que queda fijo (deriva) | Sobrepasa y oscila lento (windup) |
| D | Frena si el error cambia rápido | Amplifica el ruido de la medida |

**Ajuste rápido:** empieza solo con P. Súbela hasta que oscile y quédate con la mitad. Añade I pequeña solo si queda error fijo. En una prueba, un P bien saturado suele bastar.

## Máquina de estados

```
          detectado N frames           centrado (|ex| < tol)         área >= objetivo
SEARCH ─────────────────────▶ CENTER ─────────────────────▶ APPROACH ─────────────────▶ DONE
  ▲                              │                              │
  └────── perdido > timeout ─────┴──────────────────────────────┘
```

Implementada en `FollowerLogic.step(detection, t) -> (state, lin, ang)` de `control_utils.py` (el paso a `DONE` es con el 90 % del área objetivo). Claves:
- Cada estado tiene **condición de salida** y **timeout**. Nunca te quedes atascado.
- Perder el objetivo un instante no cambia de estado (dentro del timeout se queda quieto). Perderlo más tiempo vuelve a `SEARCH`.
- **Publica el estado** (`/follower/state`) y dibújalo en la imagen de debug. Es lo primero que mirarás.

Plantilla para escribirla a mano:

```python
if self.state == "SEARCH":
    cmd.angular.z = 0.3                          # girar despacio buscando
    if confirmed: self.state = "CENTER"
elif self.state == "CENTER":
    cmd.angular.z = -k * ex
    if abs(ex) < 0.07: self.state = "APPROACH"
elif self.state == "APPROACH":
    cmd.linear.x, cmd.angular.z = 0.15, -k * ex
    if distance < 0.35: self.state = "DONE"
if lost_for > 0.5: self.state = "SEARCH"         # de cualquier estado
```

## Filtrado temporal

| Técnica | Cuándo | Código |
| --- | --- | --- |
| Media exponencial | Posición ruidosa | `ExpFilter(alpha=0.3)`. Más alpha es más rápido y más ruidoso |
| Mediana de los últimos N | Valores atípicos sueltos | `np.median(buffer[-7:], axis=0)` |
| Histéresis | Decisiones on/off que parpadean | `Hysteresis(on=0.30, off=0.40)` |
| Confirmación N frames | Antes de actuar | `ConfirmCounter(4)` |
| Kalman velocidad constante | Objeto que se mueve, detecciones que se pierden | `KalmanCV2D()`: `predict(dt)` siempre, `update(z)` cuando hay detección |

Con Kalman, si un frame no trae detección, llama solo a `predict(dt)` y usa la predicción. Así el seguimiento aguanta oclusiones cortas.

## Tiempo en ROS

```python
now = self.get_clock().now()                         # rclpy.time.Time
t = now.nanoseconds * 1e-9                           # a segundos (float)
dt = (now - self.last).nanoseconds * 1e-9            # diferencia en segundos
stamp = now.to_msg()                                 # para header.stamp
age = (now - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9   # antigüedad de un mensaje
```

- Usa el reloj del nodo, no `time.time()`. Con simulación o rosbag (`use_sim_time:=true`) el tiempo viene de `/clock`.
- Para la cabecera de lo que publicas a partir de una imagen, copia el `stamp` de la imagen, no `now()`.
- Nada de `time.sleep()` ni `while True` dentro de un callback. Usa timers.
