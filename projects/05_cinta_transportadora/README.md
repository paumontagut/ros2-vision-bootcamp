[← Índice de proyectos](../README.md) · [← Anterior: 04 Punto de agarre RGB-D](../04_punto_de_agarre_rgbd/) · [Siguiente: 06 Paletizado →](../06_paletizado/)

# 05 · Cinta transportadora, seguir, contar y recoger al vuelo

> Una cámara cenital ve piezas de colores sobre una cinta. Les das un id estable, mides la velocidad de la cinta, cuentas cada pieza una sola vez y predices cuándo y dónde cruzará cada una la línea de recogida de un brazo que está fuera de la imagen. Aprendes tracking con predicción, regresión sobre muchos tracks y por qué el tiempo de una medida es el `stamp` de la imagen y no `now()`.

![vista de depuración con ids, tiempo que falta para la línea de recogida, conteo y velocidad](img/hero.png)

## El enunciado

> **Pick on the fly en una cinta.**
> Una cámara fija a 1,2 m mira hacia abajo a una cinta que avanza en +x. Sobre ella pasan piezas de cuatro colores, algunas muy juntas.
> Un brazo recoge en la línea x = 1,25 m, fuera del campo de visión.
>
> **Entradas:** `/camera/image_raw` (15 Hz), `/camera/camera_info`, TF `odom -> camera_optical_frame`.
>
> **Salidas:**
> - `/conveyor/tracks` con la posición en metros de cada pieza seguida.
> - `/conveyor/pick_events` con id, color, instante y posición `y` del cruce de la línea de recogida.
> - `/conveyor/counts` con el número de piezas por color que han pasado una línea de conteo.
> - `/conveyor/debug_image`.
>
> **Criterio de éxito:** ids estables aunque las piezas estén a 3 cm unas de otras, error del instante de cruce por debajo de 50 ms (a 0,15 m/s son 7,5 mm de cinta), conteo igual al real, sin dobles conteos.

## Qué practica

- Segmentar por color y sacar centroides: `color_mask`, `find_blobs` en [`vision_utils.py`](../../snippets/vision_utils.py). Teoría en [03 Segmentar por color](../../docs/03_vision.md#segmentar-por-color-hsv).
- Pasar de píxel a metros sobre un plano: `plane_homography`, `pixel_to_plane`. Teoría en [03 De píxel a mundo](../../docs/03_vision.md#de-píxel-a-mundo).
- Tracking simple: `CentroidTracker` en [`algo_utils.py`](../../snippets/algo_utils.py). Teoría en [04 Seguir objetos entre frames](../../docs/04_algoritmos.md#seguir-objetos-entre-frames-tracking).
- Asignación óptima (algoritmo húngaro): `optimal_assignment`. Teoría en [04 Asignar detecciones](../../docs/04_algoritmos.md#asignar-detecciones-n-objetos-a-n-destinos-o-robots).
- Kalman de velocidad constante: `KalmanCV2D` en [`control_utils.py`](../../snippets/control_utils.py). Teoría en [04 Tracking con predicción](../../docs/04_algoritmos.md#tracking-con-predicción) y [05 Filtrado temporal](../../docs/05_control.md#filtrado-temporal).
- Tiempo en ROS, `stamp` frente a `now()`: [05 Tiempo en ROS](../../docs/05_control.md#tiempo-en-ros).
- QoS de sensores para imágenes: [02 QoS](../../docs/02_ros2.md#qos).

Las funciones de `snippets/` se importan desde `bootcamp_pipeline` (`bootcamp_pipeline.vision`, `.algo`, `.control`), que es la copia instalada del mismo código. Así el nodo ROS las encuentra sin copiar nada.

## Cómo pensarlo en los primeros 10 minutos

1. **Descomponer.** Son cinco piezas encadenadas: detectar en metros, asociar entre frames (tracking), estimar la velocidad, contar y predecir. Cada una se prueba sola.
2. **Elegir el sistema de medida.** Todo en metros sobre la cinta, nunca en píxeles. La velocidad, la línea de recogida y el brazo hablan en metros.
3. **Fijar el reloj.** Cada medida lleva el tiempo de captura (el `stamp` de la imagen). Todas las predicciones se expresan en ese mismo reloj.
4. **Preguntas al evaluador.**
   - ¿La cinta va siempre a la misma velocidad o puede cambiar? (decide la ventana de la regresión)
   - ¿Dónde está el brazo y cuánto tarda en moverse? (decide cuándo hay que avisarle)
   - ¿Las piezas pueden tocarse? ¿Puede haber dos del mismo color juntas?
   - ¿Qué latencia y qué frecuencia tiene la cámara?
5. **Lo primero que funciona.** Detección más `CentroidTracker` más velocidad por diferencias. En 30 minutos tienes ids y una velocidad. Después cambias el tracker por Kalman más húngaro y la velocidad por la regresión, y mides la mejora.

## Arquitectura

```mermaid
flowchart LR
    SIM["sim_world (bootcamp_sim)"] -->|"/camera/image_raw (Image)"| TRK[conveyor_tracker]
    SIM -->|"/camera/camera_info (CameraInfo)"| TRK
    SIM -->|"TF odom -> camera_optical_frame"| TRK
    TRK -->|"/conveyor/tracks (PoseArray)"| OUT[brazo o RViz]
    TRK -->|"/conveyor/pick_events (String JSON)"| OUT
    TRK -->|"/conveyor/counts (String JSON)"| OUT
    TRK -->|"/conveyor/debug_image (Image)"| VIEW[rqt_image_view]
    SIM -->|"/sim/ground_truth (MarkerArray)"| REC[capture_ros.py]
    TRK -->|"/conveyor/pick_events"| REC
```

| Topic | Tipo | Quién publica | Contenido |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | `sim_world` | Imagen BGR a 15 Hz. Su `stamp` es el instante de captura |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `sim_world` | Intrínsecos `K`. Se leen una vez |
| `/conveyor/tracks` | `geometry_msgs/PoseArray` | `conveyor_tracker` | Posición en `odom` de cada track confirmado, con el `stamp` de la imagen |
| `/conveyor/pick_events` | `std_msgs/String` (JSON) | `conveyor_tracker` | `{id, color, t_cross, y_cross, t_decision, eta, speed}` una vez por pieza |
| `/conveyor/counts` | `std_msgs/String` (JSON) | `conveyor_tracker` | `{"red": n, ..., "total": n, "speed": m/s}` en cada frame |
| `/conveyor/debug_image` | `sensor_msgs/Image` | `conveyor_tracker` | Imagen con ids, líneas, ETA, conteo, velocidad y latencia |

`PoseArray` no lleva ids. Para RViz basta. Si otro nodo necesita el id de cada pose, lo correcto es un mensaje propio `TrackArray` (ver [Variantes](#variantes-que-te-pueden-pedir)). El evento de recogida, que es lo que consume el brazo, sí lleva el id.

## La solución paso a paso

Toda la lógica está en [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p05_conveyor/bootcamp_p05_conveyor/logic.py), sin ROS. La usan el nodo, el script offline y los tests.

### 1. Detectar en metros, sobre el plano correcto

**Qué hace.** Enmascara todo lo que no es cinta (ROI), segmenta cada color en HSV, separa las caras superiores y pasa cada centroide a metros con una homografía.

**Por qué así.**
- **ROI de la cinta.** Los bordes de la cinta son amarillos y salen como blobs amarillos. Fuera de la banda `belt_y` no se busca nada.
- **Plano de las caras superiores, no el suelo.** Lo que ves de una caja es su tapa, a 6 cm del suelo. Si proyectas ese píxel sobre z = 0, el punto sale desplazado hacia fuera del centro de la imagen (paralaje). Se proyecta sobre z = altura de la pieza.
- **Cara superior.** Vista desde arriba, una caja que no está en el centro de la imagen enseña también un lateral, más oscuro. El centroide del blob completo se va hacia el centro de la imagen. Peor aún, el lateral rellena el hueco entre dos piezas juntas del mismo color y las une en un solo blob. Quedarse con los píxeles más brillantes del blob resuelve las dos cosas.
- **Blobs que tocan el borde de la imagen, fuera.** Media pieza da un centroide falso.

```python
d_w = R_w_opt @ np.linalg.solve(K, [u, v, 1.0])      # rayo del píxel en el mundo
s = (z_plane - t_w_opt[2]) / d_w[2]                   # dónde corta el plano z = z_plane
point = t_w_opt + s * d_w
```

`PlaneProjector` hace esto con las 4 esquinas de la imagen y construye la homografía con `plane_homography`. Con una cámara real harías lo mismo con 4 marcas medidas sobre la cinta. La pose de la cámara sale de TF en el nodo y de `camera_pose_world` en el script offline.

```python
value = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)[..., 2]
thr = 0.88 * np.percentile(value[inside], 95)          # cerca del más brillante = tapa
top = inside & (value >= thr)                           # cada componente es una pieza
```

![ROI de la cinta, centroide del blob frente a centroide de la tapa, y error de cada opción](img/fig_01_deteccion.png)

Con el blob completo, las dos amarillas de la izquierda salen como una sola detección (la cruz magenta entre ambas). Con la tapa salen dos, en su sitio. En 60 frames del mundo denso el error medio baja de 1,46 cm a 0,05 cm. El simulador ilumina las tapas más que los laterales, como una luz cenital real. Si en tu caso no es así, usa profundidad o el borde de la caja más alejado del centro.

### 2. Ids estables, CentroidTracker frente a húngaro con Kalman

**El método simple.** `CentroidTracker` asocia cada track con la detección más cercana a **su última posición**. No sabe nada del tiempo.

**El problema.** Si el nodo pierde varios frames seguidos (CPU saturada, una red lenta), las piezas avanzan mucho entre dos imágenes. A 0,30 m/s y 333 ms sin imagen, una pieza avanza 10 cm. Si la de detrás está a 13 cm, la detección más cercana a la última posición del track es la pieza de detrás. El id salta de pieza.

**El método bueno.** Un `KalmanCV2D` por track (estado `[x, y, vx, vy]`). En cada frame:

1. `predict(dt)` de todos los tracks hasta el instante de la nueva imagen, con `dt` sacado de los `stamp`.
2. Matriz de coste = distancia entre posición **predicha** y detección. Coste enorme si el color no coincide.
3. `optimal_assignment` (húngaro) sobre esa matriz, que minimiza el coste total en vez de decidir track a track.
4. Gating. Las parejas a más de `max_dist` (5 cm) se rechazan.
5. Tracks sin detección siguen con la predicción hasta `max_missed` frames. Detecciones sin track crean un track nuevo **con la velocidad de la cinta ya estimada**, no con velocidad cero.

```python
pred = np.array([self.filters[i].predict(dt) for i in ids])
cost = np.linalg.norm(pred[:, None, :] - det[None, :, :], axis=2)
cost = np.where(same_color, cost, self.BIG)
pairs = [(r, c) for r, c in optimal_assignment(cost) if cost[r, c] <= self.max_dist]
```

![antes y después de perder 4 frames, el CentroidTracker cambia ids, Kalman más húngaro no](img/fig_02_cambio_de_id.png)

![trayectoria x(t) de cada id, con Kalman cada pieza tiene un solo id, con el CentroidTracker los ids se rompen en cada pérdida de frames](img/fig_03_trayectorias.png)

En el escenario `fast_drops` (0,30 m/s, 4 frames perdidos cada 2,5 s) el `CentroidTracker` cambia el id de una pieza 63 veces y Kalman más húngaro ninguna. En condiciones normales (`conveyor`, `dense`) los dos funcionan casi igual. La diferencia aparece cuando el movimiento entre frames se acerca a la mitad de la separación entre piezas.

### 3. Velocidad de la cinta con una regresión sobre todos los tracks

**Qué hace.** Ajusta por mínimos cuadrados `x = a_i + v * t`, con un desplazamiento `a_i` por track y **una sola** velocidad `v` común, sobre los últimos 3 s de medidas.

**Por qué así.** Todas las piezas van en la misma cinta. Usar todas a la vez da muchas más medidas que el Kalman de una sola pieza, y la velocidad sale casi sin ruido. Quitando la media de cada track el ajuste queda en una línea:

```python
dt = t - t.mean()          # por track
v = sum(dt @ (x - x.mean()) for cada track) / sum(dt @ dt for cada track)
```

La ventana de 3 s deja seguir cambios de velocidad. Se pide un mínimo de 20 medidas antes de dar un valor.

![error de la velocidad estimada en el tiempo, por escenario y variante](img/fig_04_velocidad.png)

### 4. Predecir el cruce y por qué importa la latencia

**Qué hace.** Para cada track con `x < pick_line_x`:

```python
t_cross = t_stamp + (pick_line_x - x) / v
y_cross = y + vy * (pick_line_x - x) / v
```

El evento se envía una vez por pieza, cuando cruza la línea de compromiso `commit_x = 0,55 m` (todavía dentro de la imagen, ya con muchas medidas). El brazo recibe el id, el color, la `y` donde estará y el instante `t_cross`.

**Por qué el `stamp` y no `now()`.** Cuando el callback se ejecuta, la imagen ya tiene unas decenas de milisegundos (transporte, cola, conversión). La posición `x` medida corresponde al instante de captura. Si pones `now()` como su tiempo, cada predicción sale tarde exactamente esa latencia. Además la latencia varía de un frame a otro, así que los tiempos de las medidas quedan desordenados y la velocidad estimada se vuelve ruidosa. Y si el tracker usa ese `dt` falso para predecir, empieza a confundir piezas.

**Cómo se compensa.**
- Todo el pipeline trabaja en el reloj de captura, `t = Time.from_msg(msg.header.stamp)`.
- `t_cross` se publica en ese mismo reloj. El brazo lo compara con su `now()` y sabe cuánto margen le queda.
- Lo que publicas lleva el `stamp` de la imagen, no `now()`.
- Si el brazo además tarda en moverse, hay que restar su tiempo de actuación de `t_cross` para saber cuándo arrancar. Eso lo decide el brazo, no la visión.

En el script offline cada frame lleva un tiempo de llegada simulado (captura + 40 ms + una parte aleatoria, media 81 ms) y se compara usar el `stamp` con usar ese tiempo de llegada como si fuera `now()`.

![error de cada evento de recogida, stamp frente a now(), y error de las predicciones de cada frame](img/fig_05_prediccion_cruce.png)

El error de la predicción crece con la distancia que falta. Un error relativo de velocidad `e` da un error de tiempo `e * distancia / v`. A 0,15 m/s y 0,7 m de distancia, un 1 % de error en la velocidad son 47 ms. Por eso la regresión sobre todos los tracks es mejor que la velocidad de un solo Kalman.

### 5. Contar sin dobles conteos

**Qué hace.** `LineCounter` cuenta cada **id** una sola vez. Un id se "arma" cuando se ve en `x < línea - h` y se cuenta cuando después se ve en `x > línea + h` (`h` = 2 cm de histéresis).

**Por qué así.**
- La posición tiembla unos milímetros alrededor de la línea. Sin histéresis ni memoria de ids, una pieza contaría varias veces.
- Una pieza que aparece ya pasada la línea (al arrancar) no se cuenta, porque nunca se armó.
- El conteo depende del tracker. Si el id salta de pieza, una pieza contada le pasa su id a otra que aún no ha llegado, y esa ya no se cuenta. Es lo que pasa con el `CentroidTracker` en `fast_drops`.

![conteo por color frente a la verdad del simulador](img/fig_06_conteo.png)

## Resultados

Medido con `solve_offline.py` (15 fps, ruido de píxel 3, latencia simulada de media 81 ms y p95 156 ms). La verdad viene del simulador. El pipeline tarda 7,4 ms por frame de media (p95 10,7 ms, varía un poco con la carga de la máquina).

**Detección** (mundo denso, 60 frames, 321 piezas visibles):

| Variante | Error medio | Error máximo | Detecciones |
| --- | --- | --- | --- |
| Blob completo, plano z = 0 | 1,46 cm | 4,66 cm | 319 |
| Blob completo, plano z = 6 cm | 1,28 cm | 6,24 cm | 319 |
| Tapa, plano z = 6 cm | **0,05 cm** | **0,09 cm** | 344 |

Con la tapa hay más detecciones que piezas "visibles" porque el recuento de visibles usa un margen de imagen más estrecho que el detector. Lo importante es que las dos piezas pegadas se separan y el error máximo baja a menos de 1 mm.

**Tracking, velocidad, recogida y conteo:**

| Escenario | Variante | Cambios de id | Error velocidad (medio / máx) | Eventos (únicos / duplicados / esperados) | Error t_cruce (media ± std, máx) | Conteo / real |
| --- | --- | --- | --- | --- | --- | --- |
| conveyor 0,10 m/s | Kalman, stamp | 0 | 0,01 % / 0,04 % | 8 / 0 / 8 | +2,7 ± 10,4 ms, 29,5 ms | 8 / 8 |
| conveyor 0,10 m/s | Kalman, now() | 0 | 0,61 % / 1,97 % | 8 / 0 / 8 | +69,4 ± 17,4 ms, 102,2 ms | 8 / 8 |
| conveyor 0,10 m/s | Centroid, stamp | 0 | 0,01 % / 0,04 % | 8 / 0 / 8 | +26,9 ± 76,7 ms, 229,9 ms | 8 / 8 |
| dense 0,15 m/s | Kalman, stamp | 0 | 0,01 % / 0,03 % | 24 / 0 / 24 | **+1,7 ± 3,3 ms, 12,6 ms** | **25 / 25** |
| dense 0,15 m/s | Kalman, now() | 0 | 0,60 % / 2,10 % | 24 / 0 / 24 | +76,7 ± 133,2 ms, 479,4 ms | 25 / 25 |
| dense 0,15 m/s | Centroid, stamp | 2 | 0,27 % / 3,21 % | 24 / 0 / 24 | +6,0 ± 22,8 ms, 115,2 ms | 25 / 25 |
| fast_drops 0,30 m/s | Kalman, stamp | **0** | 0,00 % / 0,02 % | 26 / 0 / 27 | **+0,5 ± 1,2 ms, 4,7 ms** | **31 / 31** |
| fast_drops 0,30 m/s | Kalman, now() | 6 | 0,52 % / 1,97 % | 26 / 1 / 27 | +97,0 ± 62,6 ms, 349,7 ms | 31 / 31 |
| fast_drops 0,30 m/s | Centroid, stamp | **63** | 15,0 % / 28,6 % | 21 / 4 / 27 | +574 ± 505 ms, 1711 ms | **22 / 31** |

Cómo leerlo:
- **`stamp` frente a `now()`.** Con el mismo tracker, usar `now()` retrasa todas las predicciones unos 70 a 100 ms (la latencia media) y las hace mucho más dispersas. En `fast_drops` además provoca 6 cambios de id, porque el `dt` falso hace que la predicción del Kalman caiga en el sitio equivocado.
- **Kalman frente a Centroid.** Con frames regulares los dos van parecidos. Al perder frames, el `CentroidTracker` rompe ids, mete medidas de piezas cambiadas en la regresión (velocidad un 15 % baja), duplica eventos de recogida y cuenta 22 piezas de 31.
- **Error de y en el cruce.** 0,03 cm de media con Kalman en los tres escenarios.
- **Eventos.** "Esperados" son los cruces reales de piezas que pasaron por la imagen. En `fast_drops` falta uno también con Kalman. Es una pieza que al arrancar ya estaba pasada la línea de compromiso y salió de la imagen antes de tener las 20 medidas que pide la regresión. Es un caso de arranque, no de régimen.

**Captura de la ejecución en ROS 2** (mundo denso, `ROS_DOMAIN_ID=28`, sin ruido de píxel). [`capture_ros.py`](capture_ros.py) escucha 45 s, guarda las imágenes y compara cada `/conveyor/pick_events` con el cruce real sacado de `/sim/ground_truth`. Los números cambian un poco en cada ejecución.

| Medida en ROS | Valor |
| --- | --- |
| Eventos de recogida recibidos / comprobados contra la verdad | 29 / 26 |
| Error del instante de cruce | media +7,8 ms, máximo 16,4 ms |
| Velocidad estimada | entre 0,1499 y 0,1501 m/s (real 0,15) |
| Latencia imagen a callback (`now() - stamp`) | unos 18 ms |

![captura de la ejecución en ROS 2, /conveyor/debug_image](img/ros_debug.png)

![captura de la ejecución en ROS 2, /sim/top_view recortada a la cinta](img/ros_top_view.png)

El error en ROS es mayor que offline porque el simulador pone el `stamp` al renderizar, pero mueve las piezas en otro timer a 50 Hz. Entre la posición real y el `stamp` hay hasta 20 ms de desfase, y eso se ve en el error. Con una cámara real pasa lo mismo si el `stamp` no es el de la exposición (por ejemplo si el driver pone el tiempo de llegada).

![animación del tracking en el mundo denso](img/cinta.gif)

## Cómo ejecutarlo

Sin ROS (desde la raíz del repo):

```bash
export PYTHONNOUSERSITE=1
python3 projects/05_cinta_transportadora/solve_offline.py      # unos 2 minutos, regenera img/
python3 projects/05_cinta_transportadora/test_conveyor.py      # 10 tests
```

Con ROS 2:

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
cd pipeline_ws
colcon build --symlink-install --packages-up-to bootcamp_p05_conveyor
source install/setup.bash
ros2 launch bootcamp_p05_conveyor conveyor.launch.py
```

- `PYTHONNOUSERSITE=1` hace que Python ignore los paquetes de `~/.local` (un NumPy 2 ahí rompe `cv_bridge`).
- `--symlink-install` enlaza los `.py` y los `.yaml` en vez de copiarlos, así un cambio no necesita recompilar.
- `--packages-up-to` compila este paquete y los que necesita (`bootcamp_interfaces`, `bootcamp_pipeline` y `bootcamp_sim`), en el orden correcto. Con un workspace ya compilado entero puedes usar `--packages-select` para compilar solo este.
- El launch arranca `sim_world` con `worlds/conveyor_dense.yaml` y el nodo `conveyor_tracker` con `config/params.yaml`.

Argumentos del launch:

```bash
ros2 launch bootcamp_p05_conveyor conveyor.launch.py tracker:=centroid                     # el método simple
ros2 launch bootcamp_p05_conveyor conveyor.launch.py world:=conveyor pick_line_x:=0.95    # el mundo original
```

En otra terminal (mismo `ROS_DOMAIN_ID`):

```bash
ros2 topic echo /conveyor/pick_events          # un JSON por pieza, unos 4,6 s antes de que llegue al brazo
ros2 topic echo /conveyor/counts               # conteo por color y velocidad
ros2 topic hz /conveyor/tracks                 # unos 15 Hz, uno por imagen
ros2 run rqt_image_view rqt_image_view /conveyor/debug_image
python3 projects/05_cinta_transportadora/capture_ros.py --seconds 40   # guarda capturas y mide el error
```

Qué deberías ver. En la imagen de depuración, cada pieza con `#id` y los segundos que le faltan para la línea de recogida, `ok` cuando ya se ha contado, el conteo arriba a la izquierda (por ejemplo `conteo: Ro 3 Ve 1 Az 1 Am 2  total 7`, con Ro rojo, Ve verde, Az azul y Am amarillo) y `v cinta = 15.0 cm/s`. En los eventos, `speed` cerca de 0,15 y `eta` cerca de 4,6 s.

## Variantes que te pueden pedir

| Variante | Qué cambiarías |
| --- | --- |
| La cinta cambia de velocidad | Ventana más corta en `speed_window` (1 a 2 s) o un Kalman 1D sobre la velocidad. Republicar el evento si `t_cross` cambia más que una tolerancia |
| Ids en el topic de tracks | Paquete de interfaces propio con `Track.msg` (`id`, `color`, `x`, `y`, `vx`, `vy`) y `TrackArray.msg` con `header`. Cambiar el publisher |
| Dos brazos en serie | Una `pick_line_x` por brazo. Asignar piezas a brazos con `optimal_assignment` según tiempo libre de cada uno, o el primero coge las rojas y el segundo el resto |
| Cinta en diagonal o curva | Estimar la dirección con `(vx, vy)` de la regresión y proyectar sobre ella. En curva, parametrizar por longitud de arco del camino |
| Piezas sin color (todas grises) | Detección por diferencia con el fondo de la cinta vacía o por profundidad. El color deja de servir de puerta en el coste, el Kalman importa aún más |
| El brazo tarda 0,8 s en llegar | Publicar el evento antes: exigir `eta > tiempo_brazo + margen` y mover `commit_x` hacia atrás. Restar el tiempo del brazo de `t_cross` para la orden de arranque |

## Errores típicos en este problema

| Síntoma | Causa | Solución |
| --- | --- | --- |
| Aparece un blob amarillo largo y fino | Los bordes de la cinta son amarillos | ROI de la banda de la cinta antes de segmentar |
| Dos piezas iguales juntas salen como una | El lateral oscuro rellena el hueco | Separar por la tapa (píxeles más brillantes) o por profundidad |
| La posición tiene un sesgo hacia el centro de la imagen | Proyectar sobre z = 0 y centroide de blob completo | Proyectar sobre el plano de las tapas y usar la tapa |
| Los ids saltan de una pieza a la de detrás | Asociar con la última posición cuando se pierden frames | Asociar con la posición predicha (Kalman) y `dt` desde los `stamp` |
| El cruce predicho llega siempre tarde unas decenas de ms | Usar `now()` como tiempo de la medida | Usar `msg.header.stamp` en todo el pipeline |
| Una pieza se cuenta dos veces | Contar por cruce de posición sin recordar el id, o sin histéresis | Contar por id una sola vez, con armado previo y histéresis |
| Una pieza nueva tarda en alinearse con el track | Kalman nuevo con velocidad cero | Inicializar la velocidad con la de la cinta |
| Centroide malo al entrar o salir de la imagen | Pieza cortada por el borde | Descartar blobs que tocan el borde |

## Preguntas que te pueden hacer

1. **¿Por qué no usar solo `CentroidTracker`?** Funciona mientras el movimiento entre frames es menor que la mitad de la separación entre piezas. Si se pierden frames o la cinta acelera, cambia ids. Con predicción el umbral pasa a ser el error de la predicción, que es de milímetros.
2. **¿Qué aporta el húngaro frente a asignar track a track?** Minimiza el coste total. Con la versión voraz, el primer track que elige puede quitarle la detección correcta a otro.
3. **¿Por qué una regresión común y no la velocidad de cada Kalman?** Todas las piezas van en la misma cinta. Con todas las medidas a la vez, el ruido baja mucho y el error en tiempo es `error_relativo * distancia / v`.
4. **¿Qué pasa si usas `now()` en vez del `stamp`?** Las predicciones salen tarde la latencia media (unos 80 ms aquí) y su variación mete ruido en la velocidad. A 0,3 m/s, 80 ms son 2,4 cm de error en el punto de agarre.
5. **¿Cómo compensas la latencia del brazo?** El evento lleva `t_cross` en el reloj común. El brazo arranca en `t_cross - tiempo_de_movimiento` y la visión debe decidir con más antelación que ese tiempo.
6. **¿Por qué proyectas sobre z = 6 cm y no sobre el suelo?** Lo que ves es la tapa. Proyectarla sobre el suelo la desplaza hacia fuera, más cuanto más lejos del centro de la imagen.
7. **¿Cómo evitas contar dos veces?** Contando ids, no cruces, con un conjunto de ids ya contados y una histéresis de 2 cm. Una pieza sin armar (vista ya pasada la línea) no se cuenta.
8. **¿Qué pasa si una pieza se tapa un momento?** El track sigue con la predicción del Kalman hasta `max_missed` frames y vuelve a asociarse al reaparecer.

## Archivos

| Archivo | Qué hace |
| --- | --- |
| [`solve_offline.py`](solve_offline.py) | Ejecuta los tres escenarios sin ROS, compara con la verdad del simulador y genera todas las figuras de `img/` |
| [`test_conveyor.py`](test_conveyor.py) | 10 tests: geometría, detección, cambio de id con y sin predicción, regresión, conteo, predicción, pipeline completo |
| [`capture_ros.py`](capture_ros.py) | Con el launch en marcha, guarda las capturas de ROS y mide el error de los eventos contra `/sim/ground_truth` |
| [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p05_conveyor/bootcamp_p05_conveyor/logic.py) | Toda la lógica sin ROS: proyección, detección, trackers, regresión, contador, predicción, dibujo |
| [`conveyor_tracker.py`](../../pipeline_ws/src/projects/bootcamp_p05_conveyor/bootcamp_p05_conveyor/conveyor_tracker.py) | Nodo ROS 2: imagen, `CameraInfo` y TF entran, tracks, eventos, conteo e imagen de depuración salen |
| [`conveyor.launch.py`](../../pipeline_ws/src/projects/bootcamp_p05_conveyor/launch/conveyor.launch.py) | Simulador con el mundo denso más el nodo |
| [`params.yaml`](../../pipeline_ws/src/projects/bootcamp_p05_conveyor/config/params.yaml) | Parámetros del nodo (líneas, tracker, gating, ventana) |
| [`conveyor_dense.yaml`](../../pipeline_ws/src/projects/bootcamp_p05_conveyor/worlds/conveyor_dense.yaml) | Mundo propio: 12 piezas a 0,15 m/s, algunas a 13 cm, dos en paralelo, bucle más largo que la vista |
