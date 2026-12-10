[← Índice de proyectos](../README.md) · [← Anterior: 01 Piezas en una mesa](../01_piezas_en_mesa/) · [Siguiente: 03 Seguidor visual →](../03_seguidor_visual/)

# 02 · Docking a un marcador ArUco

> El robot busca la estación de carga (un marcador ArUco), se acerca y se para a 0,40 m delante, centrado y de frente. Aprendes PnP, cadenas de TF, filtrado de una pose y una máquina de estados que no se queda atascada.

![Vista cenital y vista de la cámara durante la aproximación](img/hero.png)

## El enunciado

> Un robot móvil con una cámara frontal tiene que atracar en su estación de carga. La estación lleva un marcador ArUco de 0,16 m (diccionario `DICT_4X4_50`, id 7) en una pared lejana. En la sala hay otros marcadores con otros ids que no son la estación.
>
> **Entradas:** `/camera/image_raw`, `/camera/camera_info` y TF (`odom -> base_link -> camera_link -> camera_optical_frame`).
>
> **Salidas:** `/cmd_vel`, el estado en `/docking/state` y una imagen de depuración en `/docking/debug_image`.
>
> **Criterio de éxito:** el robot empieza girado (sin ver la estación). Al terminar, `base_link` queda a 0,40 m del plano del marcador, sobre su normal y mirándolo de frente. Error menor de 2 cm y 2 grados. Si pierde el marcador vuelve a buscar. Si no recibe imágenes se para.

## Qué practica

- Detección ArUco y pose con PnP: [docs/03 ArUco](../../docs/03_vision.md#aruco-marcadores) y [Pose de un marcador](../../docs/03_vision.md#pose-de-un-marcador-pnp). Funciones `detect_aruco()` y `marker_pose()` de [`vision_utils.py`](../../snippets/vision_utils.py) (funcionan con OpenCV 4.5 y 4.7 o superior).
- TF2 y la imagen en el instante correcto: [docs/02 TF2](../../docs/02_ros2.md#tf2).
- Filtrado de una medida ruidosa: [docs/05 Filtrado temporal](../../docs/05_control.md#filtrado-temporal) y `ExpFilter` de [`algo_utils.py`](../../snippets/algo_utils.py).
- Ir a un punto y máquina de estados: [docs/05 Máquina de estados](../../docs/05_control.md#máquina-de-estados) y `go_to_point()`, `wrap_angle()`, `Watchdog` de [`control_utils.py`](../../snippets/control_utils.py).
- El simulador del repo: [`sim_core.py`](../../pipeline_ws/src/bootcamp_sim/bootcamp_sim/sim_core.py).

## Cómo pensarlo en los primeros 10 minutos

**Descompón en cuatro piezas que se prueban por separado:**

1. Percepción. Imagen a pose del marcador en el frame de la cámara (PnP).
2. Geometría. Esa pose pasada a `odom`, y de ahí el punto donde hay que parar.
3. Decisión. Una máquina de estados que dice qué hacer en cada momento.
4. Control. Velocidades para llegar al punto y para girar.

**Decisiones clave y por qué:**

- **Trabajar en `odom`, no en el frame de la cámara.** El marcador no se mueve en `odom`. En el frame de la cámara se mueve cada vez que el robot gira. Así el filtro promedia algo quieto y el robot puede seguir yendo al objetivo aunque deje de ver el marcador un rato.
- **No ir directo al marcador.** Si apuntas al marcador y paras a 0,40 m, llegas a 0,40 m del centro pero por el lado por el que venías. El objetivo correcto es un punto **sobre la normal** del marcador (el punto de *standoff*, "punto de espera" delante de la estación) y después girar para quedar de frente. Está explicado con figura más abajo.
- **Ignorar todo lo que no sea el id pedido** desde el principio, en la detección.

**Preguntas que harías al evaluador:** ¿qué id y qué tamaño tiene el marcador (lado del cuadrado negro)? ¿0,40 m medidos desde qué punto del robot? ¿Qué tolerancia es aceptable? ¿Qué hago si no lo encuentro, me paro o informo de un fallo?

**Lo primero que harías para tener algo funcionando:** el nodo que detecta y dibuja el marcador en la imagen de debug y publica su distancia. Luego la pose en `odom` (comprobada con `tf2_echo odom dock_marker`). La máquina de estados va al final.

## Arquitectura

```mermaid
flowchart LR
  sim["sim_world"] -- "/camera/image_raw (Image)" --> dock["docking"]
  sim -- "/camera/camera_info (CameraInfo)" --> dock
  sim -- "TF odom a base_link a camera_optical_frame" --> dock
  dock -- "/cmd_vel (Twist)" --> sim
  dock -- "/docking/state (String)" --> user["usuario o rqt"]
  dock -- "/docking/debug_image (Image)" --> user
  dock -- "/docking/goal (PoseStamped)" --> user
  dock -- "TF odom a dock_marker" --> user
```

| Topic | Tipo | Quién publica | Para qué |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | `sim_world` | Imagen de la cámara (QoS de sensores en el suscriptor) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `sim_world` | Matriz `K`, distorsión y frame de la cámara |
| `/cmd_vel` | `geometry_msgs/Twist` | `docking` | Velocidad del robot, cero si faltan imágenes o TF |
| `/docking/state` | `std_msgs/String` | `docking` | `SEARCH`, `APPROACH`, `ALIGN`, `DONE` o `FAILED` |
| `/docking/debug_image` | `sensor_msgs/Image` | `docking` | Marcadores, ejes del objetivo y estado dibujados, con el stamp de la imagen original |
| `/docking/goal` | `geometry_msgs/PoseStamped` | `docking` | Punto de standoff y orientación final en `odom` |
| TF `odom -> dock_marker` | `tf2_msgs/TFMessage` | `docking` | Pose filtrada del marcador, para RViz |

## La solución paso a paso

Toda la lógica está en [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p02_docking/bootcamp_p02_docking/logic.py), sin ROS. La usan el nodo, el script offline y los tests. El nodo solo mueve datos.

### 1. El mundo

![Mundo y poses iniciales](img/world_cases.png)

Mundo propio en [`worlds/docking.yaml`](../../pipeline_ws/src/projects/bootcamp_p02_docking/worlds/docking.yaml). La estación (id 7) está en la pared del fondo, a unos 4 m. Hay dos distractores: el id 3 en la misma pared y el id 11 en una pared lateral. Las seis poses iniciales A a F tienen la estación fuera de la imagen al empezar. En F el robot ve primero el id 3, que es justo el que hay que ignorar.

La cámara va a 0,30 m de altura con 0,05 rad de inclinación hacia abajo. Con un marcador de 0,16 m eso permite verlo entero tanto a 4,5 m como a 0,30 m (la distancia cámara a marcador al final). Antes de fijar estos números probé la detección a varias distancias: con 0,20 m y la cámara más inclinada el marcador se salía por arriba al final y dejaba de detectarse.

### 2. Detección, PnP y rechazo de ids

![Detección y rechazo de distractores](img/detection.png)

```python
def detect_markers(gray, K, dist, marker_size, dictionary=cv2.aruco.DICT_4X4_50):
    corners, ids = detect_aruco(gray, dictionary)        # OpenCV 4.5 y 4.7+
    ...
        ok, rvec, tvec = marker_pose(c, marker_size, K, dist)   # IPPE_SQUARE con reserva ITERATIVE

def select_target(dets, target_id, min_side_px):
    # el primero con el id correcto y tamaño suficiente es el objetivo, el resto se ignora
```

- `marker_pose()` devuelve la pose del marcador en el **frame óptico** (z hacia delante, x a la derecha, y hacia abajo). `tvec` es la posición de su centro y `rvec` su rotación (eje por ángulo).
- El eje z del marcador sale de su cara hacia quien lo mira. Esa es la **normal**, y es lo que define "delante del marcador".
- Se descartan marcadores de menos de 12 píxeles de lado. Con tan pocos píxeles la orientación no es fiable.

### 3. De la cámara a `odom`, la cadena de transformaciones

La pose del marcador en `odom` es un producto de matrices 4x4:

```
T_odom_marker = T_odom_base · T_base_link · T_link_optical · T_optical_marker
                (odometría)   (montaje)     (giro de ejes)    (PnP)
```

En ROS los tres primeros factores los da TF en una sola llamada. Offline se construyen a mano con la pose del robot y los datos de montaje de la cámara. Un test comprueba que la cadena a mano coincide con la del simulador.

```python
# ROS (docking.py): TF en el instante de la imagen, no el último
tf = self.tf_buffer.lookup_transform("odom", msg.header.frame_id, Time.from_msg(stamp))
T = T_from_quaternion((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
m = marker_in_odom(T, target.rvec, target.tvec)

# offline (solve_offline.py): la misma cadena a mano
T_odom_opt = T_from_pose2d(robot) @ T_base_optical(mount_x, mount_y, mount_z, pitch)
m = marker_in_odom(T_odom_opt, target.rvec, target.tvec)

def marker_in_odom(T_odom_opt, rvec, tvec):
    T = T_odom_opt @ T_optical_marker(rvec, tvec)
    n = T[:3, 2]                                   # normal del marcador en odom
    return MarkerObs(x=T[0, 3], y=T[1, 3], yaw=math.atan2(n[1], n[0]), tilt=abs(n[2]), ...)
```

**Por qué TF en el instante de la imagen.** Mientras busca, el robot gira a 0,4 rad/s. Si usas la TF más reciente en vez de la del momento en que se tomó la imagen, 50 ms de retraso son 1,1° de error, que a 4 m son 8 cm. El nodo guarda la detección y en el siguiente ciclo del timer pide la TF de ese stamp. Si todavía no ha llegado lo reintenta. Si tras 0,3 s no llega, la descarta.

### 4. Filtrado de la pose

![Error de la pose del marcador, cruda y filtrada](img/pose_filter.png)

```python
class MarkerFilter:
    def update(self, m):
        z = [m.x, m.y, cos(m.yaw), sin(m.yaw)]     # el ángulo se promedia como vector
        if distancia(z, estimación) > max(0.30, 0.15 * m.range_m):
            rechazar (y si se rechazan 5 seguidas, reiniciar: el marcador se ha movido de verdad)
        ExpFilter(alpha=0.3).update(z)
```

- **Media exponencial (EMA)**: `nuevo = 0,3 · medida + 0,7 · anterior`. Suaviza sin guardar historial.
- **El ángulo se promedia como (cos, sin)**. Promediar 179° y -179° como números da 0°, que es justo lo contrario. Como vector da 180°.
- **La puerta de rechazo crece con la distancia** porque el error de PnP también crece. En la figura se ve que a 4 m el error de posición ronda 15 a 25 cm (las esquinas se detectan en píxeles enteros y el marcador mide unos 19 píxeles) y el de orientación llega a 25°. Por debajo de 1 m bajan a menos de 1 cm y 1°. Por eso el objetivo se recalcula durante toda la aproximación, y la comprobación final se hace al final, de cerca y de frente.

### 5. El punto de standoff y la orientación final

```python
def standoff_goal(marker, standoff):
    return Pose2D(marker.x + standoff * cos(marker.yaw),
                  marker.y + standoff * sin(marker.yaw),
                  wrap_angle(marker.yaw + pi))         # mirar hacia el marcador
```

El punto está a 0,40 m sobre la normal. La orientación final es la contraria a la normal, así el robot mira hacia la cara del marcador.

### 6. Por qué no ir directo

![Ir directo contra ir al standoff y alinear](img/direct_vs_standoff.png)

Mismo arranque (caso D), mismas detecciones. A la izquierda el robot apunta al marcador y para cuando está a 0,40 m de su centro. Llega a 0,40 m, sí, pero 31,6 cm desplazado de la normal y girado 55°. Un conector de carga no encajaría. Además, visto tan de lado, el marcador ya ni se detecta en el último frame.

A la derecha el robot va al punto de standoff y luego gira en el sitio. Termina a 0,4 cm de la normal y a 1,0° de estar de frente.

La regla general es esta. **Cuando importa la orientación final, el objetivo es una pose (posición y ángulo), no un punto.** Con un robot diferencial se resuelve en dos tramos: ir al punto y girar. Con más precisión se usa un punto previo más lejos sobre la normal, para llegar ya alineado (ver variantes).

### 7. La máquina de estados

```
           confirmado 3 frames         en el punto (1 cm)       de frente (1°) + comprobación
  SEARCH ─────────────────────▶ APPROACH ─────────────────▶ ALIGN ──────────────────────────▶ DONE
  (girar)                       (go_to_point)                (girar)     │
    ▲  │ 40 s sin verlo               │                         │         └─ el objetivo se ha movido > 2 cm:
    │  ▼                              │                         │            vuelve a APPROACH (máx. 2 veces)
    │ FAILED                          │                         │
    └──── perdido o timeout ──────────┴─────────────────────────┘
```

```python
out = logic.step(t, robot_pose, measurement_or_None)   # -> StepOutput(state, v, w, goal, marker, info)
```

- **SEARCH**: gira a 0,4 rad/s hacia donde lo vio por última vez. Pasa a APPROACH con 3 medidas buenas en 0,6 s. La confirmación cuenta medidas en una ventana de tiempo y no ciclos seguidos. La cámara va a 15 Hz y el control a 20 Hz, así que un contador de ciclos seguidos se reiniciaba solo y nunca confirmaba (me pasó en la primera versión).
- **APPROACH**: `go_to_point()` hacia el standoff expresado en `base_link`. Gira primero si el objetivo está a más de 0,5 rad y avanza después. A menos de 15 cm el objetivo se congela, para no perseguir el ruido de la medida.
- **ALIGN**: gira con un P saturado hasta quedar a menos de 1°, espera 0,4 s quieto y hace una **comprobación final** con la mejor medida posible (cerca y de frente). Si el robot está a más de 2 cm del standoff recalculado, vuelve a APPROACH.
- **Perder el marcador**. No verlo no siempre es malo. Al ir al standoff desde un lado el marcador puede salir de la imagen a propósito. `expected_visible()` predice si debería verse (dentro del campo de visión, a distancia razonable y no demasiado de lado). Solo si debería verse y lleva 1,5 s sin aparecer se vuelve a SEARCH. Sin verlo 15 s, también (la odometría deriva).
- **Timeouts**: SEARCH 40 s (pasa a FAILED), APPROACH 60 s y ALIGN 15 s (vuelven a SEARCH).

### 8. Watchdog de `cmd_vel`

```python
fresh = robot is not None and not self.image_watchdog.expired(self.now_s())
cmd.linear.x, cmd.angular.z = gate_command(self.out.v, self.out.w, fresh)   # (0, 0) si no hay datos frescos
```

El timer de control publica a 20 Hz. Si no llegan imágenes en 0,5 s o falta la TF del robot, publica velocidad cero. Nunca repite la última orden a ciegas. El simulador además para el robot si deja de recibir `/cmd_vel` (doble seguridad, como en un robot real). Al cerrar, el nodo publica un `Twist` vacío.

## Resultados

![Animación del caso A](img/docking.gif)

Caso A, de principio a fin. Busca girando, ignora el id 3, se acerca, se alinea y para.

![Distancia y error angular contra el tiempo](img/timeseries.png)

Distancia al plano del marcador, desvío lateral y error angular contra la verdad del simulador, con el estado de fondo. El error angular está en escala symlog (lineal entre -2° y 2°) para que se vea a la vez el giro de 180° de la búsqueda y el error final de 1°.

![Trayectorias y pose final de los 7 casos](img/cases.png)

Salida real de `solve_offline.py` (errores medidos contra la pose real del marcador en el simulador):

| Caso | Inicio (x, y, yaw) | Estado final | Tiempo (s) | Distancia al plano (m) | Error distancia (cm) | Error lateral (cm) | Error angular (°) | Vueltas a SEARCH | Replans |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A | (0.5, 0.0, 180°) | DONE | 27.4 | 0.407 | +0.7 | -1.0 | -1.0 | 0 | 0 |
| B | (1.0, -1.8, -90°) | DONE | 26.1 | 0.402 | +0.2 | +0.3 | +0.7 | 0 | 0 |
| C | (1.5, 1.8, 20°) | DONE | 30.1 | 0.406 | +0.6 | -0.1 | -0.4 | 0 | 0 |
| D | (2.8, -1.8, -90°) | DONE | 22.6 | 0.398 | -0.2 | +0.4 | +1.0 | 0 | 0 |
| E | (0.0, 1.5, 135°) | DONE | 30.5 | 0.407 | +0.7 | -0.1 | -0.6 | 0 | 0 |
| F | (3.0, -1.6, 0°) | DONE | 17.7 | 0.399 | -0.1 | +0.4 | +0.9 | 0 | 0 |
| G (oclusión) | (0.5, 0.0, 180°) | DONE | 41.8 | 0.408 | +0.8 | -0.8 | -0.3 | 1 | 0 |
| D directo | (2.8, -1.8, -90°) | DONE | 15.5 | 0.221 | -17.9 | +31.6 | +55.1 | 0 | 0 |

En resumen, **7 de 7 casos atracados**. Error de posición medio 0,69 cm (máximo 1,22 cm). Error angular medio 0,70° (máximo 0,99°). La estrategia "ir directo" queda a 31,6 cm de la normal y 55° torcida.

El error que queda (alrededor de 1 cm y 1°) viene de las tolerancias elegidas (1 cm al llegar, 1° al alinear) y del error de PnP con esquinas en píxeles enteros. Para bajarlo harían falta tolerancias más finas, refinado subpíxel de esquinas o un marcador más grande.

**Oclusión (caso G).** Es el caso A, pero el marcador desaparece entre t = 9 y 15 s. El simulador no tiene oclusiones, así que el script quita el marcador del mundo en ese intervalo. A los 1,5 s de no verlo, cuando debería verse, el robot vuelve a SEARCH, gira, lo encuentra de nuevo y termina bien.

![Caso con oclusión](img/occlusion.png)

**Captura de la ejecución en ROS 2.** Arriba durante APPROACH, abajo en DONE (`/sim/top_view` y `/docking/debug_image` guardadas con un script rclpy).

![Captura real en ROS 2](img/ros_capture.png)

En esa ejecución (arranque del caso A, `ROS_DOMAIN_ID=28`) el log del nodo fue `SEARCH -> APPROACH` a los 7,6 s, `APPROACH -> ALIGN` a los 25,5 s, una vuelta a APPROACH a los 27,7 s porque la comprobación final vio el objetivo a 2,3 cm (más de los 2 cm de tolerancia), otra vez ALIGN a los 29,5 s y `ALIGN -> DONE` a los 32,8 s, con la comprobación final a 1,3 cm. Los tiempos y el número de vueltas a APPROACH cambian de una ejecución a otra, porque en ROS los relojes de la cámara y del control no van sincronizados y la carga de la máquina influye.

## Cómo ejecutarlo

Sin ROS (desde la raíz del repo):

```bash
export PYTHONNOUSERSITE=1                                   # usa el OpenCV 4.5 del sistema, como Humble
python3 projects/02_docking_aruco/solve_offline.py          # 7 casos + comparación, regenera img/ (aproximadamente 1 minuto)
python3 projects/02_docking_aruco/test_docking.py           # 14 tests
```

Con ROS 2 Humble:

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
cd pipeline_ws
colcon build --symlink-install --packages-up-to bootcamp_p02_docking   # el paquete y sus dependencias
source install/setup.bash
ros2 launch bootcamp_p02_docking docking.launch.py           # viewer:=true abre rqt_image_view
```

En otra terminal (desde `pipeline_ws`, con el `export` y los dos `source` de arriba):

```bash
ros2 topic echo /docking/state                              # SEARCH, APPROACH, ALIGN, DONE
ros2 run rqt_image_view rqt_image_view /docking/debug_image # también /sim/top_view
ros2 run tf2_ros tf2_echo odom dock_marker                  # pose filtrada del marcador (unos 4.6, 0.6)
ros2 service call /sim/reset std_srvs/srv/Trigger           # vuelve a la pose inicial
```

Deberías ver que el robot gira unos 7 s, pasa a APPROACH al ver el id 7 (el id 3 aparece en gris como "ignorado"), avanza hacia la pared, gira en el sitio en ALIGN y se queda en DONE con el marcador grande y centrado en la imagen. Tras un `/sim/reset` el nodo sigue en DONE. Para repetir, relanza el launch. El parámetro `target_id` cambia de estación, por ejemplo `ros2 launch bootcamp_p02_docking docking.launch.py target_id:=3`.

## Variantes que te pueden pedir

| Variante | Qué cambiarías |
| --- | --- |
| Llegar ya alineado, sin girar en el sitio al final | Añadir un estado PRE_DOCK: primero a un punto a 1,0 m sobre la normal, luego avanzar en línea recta por la normal hasta 0,40 m corrigiendo el desvío lateral con el ángulo. O un controlador de pose (ley polar de Astolfi con `rho`, `alpha`, `beta`). |
| Atracar marcha atrás (conector detrás) | `standoff_goal` con `yaw = marker.yaw` (de espaldas) y `go_to_point` con `v` negativa. Necesitas cámara trasera o confiar en la odometría el último tramo. |
| Varias estaciones, ir a la más cercana libre | `select_target` devuelve todas las de la lista de ids, una pose filtrada por id (diccionario de `MarkerFilter`) y se elige la de menor distancia al robot. |
| Medir los 0,40 m desde el frontal del robot y no desde `base_link` | Sumar la distancia de `base_link` al frontal al standoff, o mejor publicar un frame `dock_contact` en el URDF y calcular el objetivo para ese frame. |
| Usar Nav2 para llegar cerca y el docking solo al final | La pose del marcador en `map` va como goal de `NavigateToPose` al punto a 1 m. Cuando termina la acción, arranca este nodo en APPROACH. |
| Marcador más pequeño o más lejos | Subir la resolución, refinar esquinas (`cornerRefinementMethod = CORNER_REFINE_SUBPIX`), bajar `min_side_px` y aumentar `gate_rel`. Usar solo la posición de lejos y la orientación de cerca. |

## Errores típicos en este problema

| Síntoma | Causa | Solución |
| --- | --- | --- |
| El robot para a 0,40 m pero torcido y de lado | Objetivo = marcador, no un punto sobre su normal | `standoff_goal()` y estado ALIGN |
| La pose del marcador salta mientras el robot gira | TF tomada "ahora" en vez de en el stamp de la imagen | `lookup_transform(..., Time.from_msg(msg.header.stamp))` |
| Nunca sale de SEARCH aunque lo ve | Confirmación por ciclos seguidos con cámara más lenta que el control | Contar medidas buenas en una ventana de tiempo |
| La orientación del marcador baila 20° de lejos | Ambigüedad de PnP con pocos píxeles | Filtrar en `odom`, recalcular el objetivo al acercarse, comprobación final de cerca |
| El promedio del ángulo sale girado 180° | Media de ángulos como números cerca de ±180° | Promediar `(cos, sin)` y volver con `atan2` |
| Vuelve a SEARCH a mitad de la aproximación sin motivo | Trata "fuera del campo de visión" como "perdido" | `expected_visible()`: solo cuenta como perdido si debería verse |
| El robot sigue moviéndose si se cae la cámara | Se repite la última orden | Watchdog: velocidad cero si no hay imágenes en 0,5 s |
| Se va hacia el distractor | No se filtra por id | `select_target()` con `target_id` y descartar el resto |
| Detecta a lo lejos pero al final de cerca lo pierde | El marcador se sale de la imagen por arriba (cámara inclinada o marcador grande) | Probar la detección a la distancia final antes de elegir tamaño, altura e inclinación |

## Preguntas que te pueden hacer

1. **¿Por qué filtras la pose en `odom` y no en el frame de la cámara?** Porque en `odom` el marcador está quieto y la media tiene sentido. En la cámara se mueve con cada giro del robot y promediar mezclaría poses de instantes distintos.
2. **¿Por qué no basta con centrar el marcador en la imagen y avanzar (visual servoing)?** Centra el marcador, pero no controla desde qué lado llegas. Acabas a la distancia buena con un ángulo cualquiera respecto a la cara del marcador.
3. **¿Qué pasa si el marcador sale de la imagen durante la aproximación?** El objetivo ya está en `odom` y el robot sigue con la odometría. Solo vuelve a buscar si el marcador debería verse y no se ve durante 1,5 s, o si lleva 15 s sin verlo.
4. **¿Cómo pasas de `rvec` a la orientación del robot al final?** `Rodrigues` da la matriz de rotación. Su tercera columna es la normal del marcador. Llevada a `odom`, su ángulo en el plano es `yaw_marker`, y el robot debe quedar en `yaw_marker + pi`.
5. **¿Qué precisión tiene PnP con un marcador de 0,16 m?** Medido aquí, unos 15 a 25 cm y hasta 25° a 4 m, menos de 1 cm y 1° por debajo de 1 m. Por eso la decisión final se toma de cerca.
6. **¿Por qué hay una comprobación al final de ALIGN?** Porque es la mejor medida que tendrás (cerca y de frente). Si el objetivo se ha movido más de 2 cm, vuelve a APPROACH con un límite de 2 intentos para no quedar en bucle.
7. **¿Qué hace el watchdog y por qué en dos sitios?** El nodo publica cero si no tiene imágenes o TF frescas. El simulador (o el driver del robot) para si deja de recibir `cmd_vel`. Uno protege de una percepción caída y el otro de un nodo caído.
8. **¿Cómo pruebas esto sin el robot?** La lógica no depende de ROS. Hay tests unitarios con medidas perfectas y un bucle cerrado offline con el simulador, que mide el error contra la verdad.

## Archivos

| Archivo | Qué hace |
| --- | --- |
| [`solve_offline.py`](solve_offline.py) | Bucle cerrado sin ROS con el simulador: 7 casos, la comparación "ir directo", tabla de métricas y todas las figuras de `img/` |
| [`test_docking.py`](test_docking.py) | 14 tests: cadena de frames contra el simulador, PnP sobre imagen renderizada, rechazo de ids, filtro, geometría, watchdog y máquina de estados |
| [`img/`](img) | Figuras generadas por el script y la captura de ROS |
| [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p02_docking/bootcamp_p02_docking/logic.py) | Lógica pura: detección, cadena de transformaciones, filtro, standoff, errores, máquina de estados, imagen de debug |
| [`docking.py`](../../pipeline_ws/src/projects/bootcamp_p02_docking/bootcamp_p02_docking/docking.py) | Nodo ROS 2: suscripciones, TF, timer de control, watchdog, publicaciones |
| [`docking.launch.py`](../../pipeline_ws/src/projects/bootcamp_p02_docking/launch/docking.launch.py) | Arranca `sim_world` con el mundo de docking y el nodo `docking` |
| [`params.yaml`](../../pipeline_ws/src/projects/bootcamp_p02_docking/config/params.yaml) | Id objetivo, tamaño del marcador, standoff, límites de velocidad, timeout de imagen |
| [`docking.yaml`](../../pipeline_ws/src/projects/bootcamp_p02_docking/worlds/docking.yaml) | Mundo: pared con la estación (id 7), distractores id 3 e id 11, cámara y robot |
