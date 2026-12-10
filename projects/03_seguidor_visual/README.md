[← Índice de proyectos](../README.md) · [← Anterior: 02 Docking con ArUco](../02_docking_aruco/) · [Siguiente: 04 Punto de agarre RGB-D →](../04_punto_de_agarre_rgbd/)

# 03 · Seguidor visual a distancia fija

> Un robot sigue a un objetivo de color que camina (una caja roja, como una persona con chaleco rojo) y se mantiene a 1,0 m de él. Aprendes a estimar distancia con una cámara, a elegir controlador y a no perder el objetivo cuando algo se cruza.

![El seguidor en marcha: imagen de debug y vista cenital](img/seguidor_portada.png)

## El enunciado

> Un robot diferencial con una cámara RGB-D frontal debe seguir a una persona que lleva un chaleco rojo y mantenerse a **1,0 m** de ella.
>
> **Entradas:** `/camera/image_raw` (bgr8), `/camera/depth/image_raw` (16UC1 en mm, alineada con el color), `/camera/camera_info`, `/odom`.
>
> **Salidas:** `/cmd_vel` (`geometry_msgs/Twist`), `/follower/state` (estado de la máquina de estados), `/follower/debug_image` (imagen con la caja, el error y el estado dibujados).
>
> **Criterio de éxito:** el error medio de distancia está por debajo de 10 cm durante una vuelta completa con curvas, el robot no se va detrás de otro objeto de color parecido y, si pierde el objetivo, se para y lo busca. Las ganancias y el modo de distancia (por tamaño aparente o por profundidad) se cambian por parámetro.

En el simulador la persona es una caja roja de 0,35 x 0,50 m (ancho x alto) que recorre un circuito cerrado a 0,3 m/s, con una recta, dos curvas a la izquierda, otra recta larga y un giro en U de vuelta al inicio. Hay un **armario naranja** grande detrás de la primera curva (distractor de color parecido) y una **caja azul** que cruza entre el robot y el objetivo hacia t = 23 s (oclusión corta).

## Qué practica

- Segmentar por color en HSV y por qué el rojo necesita dos rangos: [docs/03_vision.md](../../docs/03_vision.md#segmentar-por-color-hsv), `color_mask()` y `find_blobs()` de [vision_utils.py](../../snippets/vision_utils.py).
- Distancia con el modelo pinhole (tamaño aparente) y con la cámara de profundidad (`median_depth()`, `pixel_to_3d()` del mismo archivo).
- Frames de cámara y signo del giro: [docs/03_vision.md](../../docs/03_vision.md) y la tabla de `cmd_vel` en [docs/05_control.md](../../docs/05_control.md).
- Control P, PI, zona muerta y saturación: `PID`, `deadzone()`, `clamp()` de [control_utils.py](../../snippets/control_utils.py). `servo_command()` es la misma idea con área en vez de metros.
- Robustez: `ConfirmCounter`, `Watchdog` y `KalmanCV2D` del mismo archivo, explicados en [docs/05_control.md](../../docs/05_control.md#filtrado-temporal).
- Nodo ROS 2 con imagen y profundidad sincronizadas (`message_filters`), timer de control separado de la percepción, imagen de debug: [docs/02_ros2.md](../../docs/02_ros2.md).

## Cómo pensarlo en los primeros 10 minutos

1. **Descompón.** Son tres problemas encadenados. Percepción: dónde está el objetivo en la imagen y a qué distancia. Control: qué `v` y `w` mando para llevar los dos errores a cero. Robustez: qué hago cuando la percepción falla.
2. **Define los dos errores.** Error lateral `u - cx` en píxeles (lo que hay que girar) y error de distancia `d - 1,0` en metros (lo que hay que avanzar). Cada uno manda en un actuador: `w` corrige el lateral, `v` corrige la distancia. Así el controlador son dos lazos simples.
3. **Preguntas al evaluador.** ¿Hay cámara de profundidad o solo RGB? ¿Conozco el tamaño real del objetivo? ¿Puede haber otros objetos del mismo color? ¿Qué debe hacer el robot si lo pierde: pararse, buscar o volver? ¿Cuál es la velocidad máxima segura?
4. **Primero algo que funcione.** Detección por color y un P en los dos ejes, publicando `/cmd_vel` y la imagen de debug. Con eso ya sigue. Después mides (error contra la verdad) y mejoras lo que más falla: aquí el P se queda atrás, así que el siguiente paso es el PI. Luego la oclusión y el distractor.
5. **Comprueba el signo antes que nada.** Un objetivo a la derecha de la imagen debe hacer girar a la derecha (`angular.z` negativo). Si te equivocas, el robot se aleja del objetivo y parece que "no funciona nada".

## Arquitectura

```mermaid
flowchart LR
    sim["sim_world"] -- "/camera/image_raw (Image)" --> fol["follower"]
    sim -- "/camera/depth/image_raw (Image 16UC1)" --> fol
    sim -- "/camera/camera_info (CameraInfo)" --> fol
    sim -- "/odom (Odometry)" --> fol
    fol -- "/cmd_vel (Twist)" --> sim
    fol -- "/follower/state (String)" --> user["rqt / ros2 topic echo"]
    fol -- "/follower/debug_image (Image)" --> user
    fol -- "/follower/target (PointStamped)" --> user
    sim -- "/sim/top_view (Image)" --> user
```

| Topic | Tipo | Quién publica | Para qué |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` (bgr8) | `sim_world` | Detección por color |
| `/camera/depth/image_raw` | `sensor_msgs/Image` (16UC1, mm) | `sim_world` | Distancia en modo `depth` (sincronizada con el color) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `sim_world` | `fx`, `fy`, `cx`, `cy` |
| `/odom` | `nav_msgs/Odometry` | `sim_world` | Pose del robot para el Kalman en `odom` |
| `/cmd_vel` | `geometry_msgs/Twist` | `follower` | `linear.x` y `angular.z` |
| `/follower/state` | `std_msgs/String` | `follower` | `SEARCH`, `TRACK`, `PREDICT`, `HOLD`, `STOP` |
| `/follower/target` | `geometry_msgs/PointStamped` | `follower` | Estimación del Kalman del objetivo en `odom` |
| `/follower/debug_image` | `sensor_msgs/Image` | `follower` | Caja, error lateral, distancia, estado y comando |

La lógica vive en [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p03_follower/bootcamp_p03_follower/logic.py), sin nada de ROS. La importan el nodo, el script offline y los tests. Las funciones genéricas (PID, Kalman, máscaras de color) vienen de `bootcamp_pipeline.control` y `bootcamp_pipeline.vision`, que son la copia instalada de los snippets.

## La solución paso a paso

### 1. Detectar el objetivo y elegir el blob correcto

Máscara HSV del rojo con `color_mask(bgr, "red")` (dos rangos de H, porque el rojo está en los dos extremos), contornos con `find_blobs()` y después **elegir** cuál es el objetivo. Un blob es una mancha conexa de píxeles de la máscara.

```python
det = choose_blob(find_blobs(mask, min_area), predicted_u, gate_px=150, policy="nearest")
if det is None or is_partial(det.bbox, cam.width):
    return None
```

- `policy="nearest"` se queda con el blob más cercano (en la imagen) a donde el filtro de Kalman dice que debería estar el objetivo, y solo si está a menos de `gate_px`. A esa ventana se le llama **puerta** (gating). Sin predicción usa el más grande.
- `is_partial()` descarta un blob demasiado estrecho para su altura o pegado al borde izquierdo o derecho. Pasa cuando algo tapa medio objetivo. Ese blob tiene el centro desplazado y, si lo metes en el filtro, ensucia la velocidad estimada. Antes de añadir este filtro, la predicción durante la oclusión se desviaba más de 30 cm y el robot perdía el objetivo.

¿Por qué importa todo esto? Con un rango HSV ancho (rojo más naranja) y "el blob más grande", el armario naranja se une al objetivo en una sola mancha y acaba ganando por tamaño:

![Máscara ancha frente a máscara del rojo con puerta](img/distractor_mascara.png)

En lazo cerrado esa variante siguió al armario durante 3,2 s, perdió el objetivo una vez y su error lateral medio fue de 67,7 px (frente a 8,5 px). Dos defensas independientes la evitan: un rango HSV ajustado y la puerta alrededor de la predicción.

### 2. Estimar la distancia: tamaño aparente frente a profundidad

**Por tamaño aparente (pinhole).** Una cámara pinhole proyecta un objeto de altura real `H` a distancia `Z` con una altura en píxeles `h = fy * H / Z`. Despejando, `Z = fy * H / h`. Se usa la altura y no el ancho porque la altura de una persona no cambia cuando se gira, el ancho sí. Con el área sale `Z = sqrt(fx * fy * W * H / area)`, que sí depende de cómo esté girado.

**Por profundidad.** Mediana de la imagen de profundidad en la mitad central de la caja (`median_depth()`). La mediana ignora los píxeles de fondo que se cuelan por los bordes.

```python
z_h = distance_from_height(h, spec.height, cam.fy)          # pinhole con la altura
z_d = median_depth(depth_mm, det.bbox) / 1000.0              # mm -> m
p = cam.pixel_to_level(det.cx, det.cy, z)                    # punto 3D en un frame horizontal
```

Las dos dan la profundidad de la **cara visible**. `pixel_to_level()` la pasa a 3D en un frame con origen en la cámara, x hacia delante, y a la izquierda y z arriba (corrige el pequeño cabeceo de la cámara) y luego se suma media longitud del objetivo a lo largo del rayo para llegar a su centro. La distancia que se controla es la horizontal de la cámara al centro del objetivo.

![Error de cada estimador contra la verdad](img/distancia_estimacion.png)

A la izquierda, un barrido estático (objetivo solo, de 0,6 a 4 m, de espaldas y girado 60°). A la derecha, las tres estimaciones durante la vuelta en lazo cerrado. Lo que se aprende:

- **Profundidad**: error 0 de espaldas y 2,6 cm de media con el objetivo girado 60° (ahí la cara visible ya no está a media longitud del centro). Es la más fiable si tienes la cámara. En un sensor real tendrías además ruido que crece con `Z²` (en el simulador la profundidad es perfecta).
- **Altura**: 1,7 cm de media de espaldas, 6,1 cm girado (la arista más cercana se ve más alta). Funciona sin cámara de profundidad, pero **depende de conocer el tamaño real**. Si supones una altura un 10% distinta, el error sube a 22,5 cm de media y crece con la distancia (línea gris). Ese sesgo no se ve en la imagen, solo midiendo.
- **Área**: muy buena de espaldas (0,9 cm) y la peor girada a 4 m (14,3 cm), porque el área visible cambia con la orientación. Además se dispara con oclusiones parciales (el pico de la derecha en t = 22,5 s).

En la vuelta en lazo cerrado el error medio fue de 2,9 cm con altura, 0,9 cm con área y 2,0 cm con profundidad (percentil 95 de 5,2, 1,7 y 4,3 cm). Aquí el robot casi siempre ve al objetivo de espaldas, que es el caso fácil para el tamaño.

### 3. El signo del giro

![Signo del giro: imagen frente a base_link](img/signo_giro.png)

En la imagen `u` crece hacia la derecha. En `base_link` (REP 103) `y` crece hacia la izquierda y `angular.z` positivo es girar a la izquierda. Un objetivo a la derecha tiene error `u - cx` positivo, está en `y < 0` y hay que girar a la derecha, o sea `angular.z < 0`. Por eso el código hace `w = -pid_ang.update(ex)`.

### 4. Tres controladores

Los dos errores se controlan por separado. El lateral se normaliza a [-1, 1] dividiendo por media anchura de la imagen.

```python
ex = u_err / (cam.width / 2)
if controller == "p_dz_sat":
    ex, d_err = deadzone(ex, dead_ang), deadzone(d_err, dead_lin)
w = -self.pid_ang.update(ex, dt)        # objetivo a la derecha -> girar a la derecha
v = self.pid_lin.update(d_err, dt)      # más lejos de 1 m -> avanzar
```

- **P**: `PID(kp)` sin límites (el robot simulado satura en 0,5 m/s y 1,5 rad/s).
- **PI**: `PID(kp, ki, out_limit, i_limit)`. El integrador acumula el error y aporta la velocidad que el P solo daría con error. La saturación y el límite del integrador evitan el windup (que el integrador crezca sin control cuando la salida ya está al máximo). Durante la predicción del Kalman el integrador se congela para no integrar errores que no se han medido.
- **P con zona muerta y saturación**: no corrige errores pequeños (5 cm, 16 px), limita las velocidades y, si el objetivo está muy descentrado, primero gira sin avanzar. Es lo que hace `servo_command()`.

![Errores lateral y de distancia de cada controlador](img/controladores_errores.png)

![Trayectoria del robot y del objetivo con cada controlador](img/controladores_trayectoria.png)

La conclusión es de libro y aquí se ve medida. **Un P sigue a un objetivo que se mueve con un error constante**. En régimen el robot debe ir a 0,3 m/s y un P solo da esa velocidad si el error es `0,3 / kp = 0,375 m`. La gráfica muestra el P entre 20 y 37 cm por detrás todo el recorrido. El PI elimina ese retraso (error medio 6 cm frente a 26 cm) y también el error lateral en las curvas (8,5 px frente a 25 px). La zona muerta no cambia el error porque aquí el objetivo nunca se para, pero reduce las correcciones de giro (2 cambios de signo de `w` frente a 6). Sería la mejor opción con un objetivo que se detiene y mediciones ruidosas, donde un P o un PI tiemblan alrededor del punto de equilibrio.

### 5. Robustez: confirmación, watchdog, búsqueda y Kalman

Máquina de estados de `FollowerCore`:

| Estado | Qué hace | Sale cuando |
| --- | --- | --- |
| `SEARCH` | Gira a 0,5 rad/s hacia el lado donde vio el objetivo por última vez | N = 3 detecciones seguidas (`ConfirmCounter`) → `TRACK` |
| `TRACK` | Controla con la medida de este frame | Un frame sin detección → `PREDICT` (con Kalman) o `HOLD` (sin él) |
| `PREDICT` | Controla con la posición que predice el Kalman | Vuelve a verlo → `TRACK`. Más de 1,5 s sin verlo → `STOP` |
| `HOLD` | Repite el último comando | Vuelve a verlo → `TRACK`. Más de 0,5 s (`Watchdog`) → `STOP` |
| `STOP` | Parado 1 s (nunca sigue a ciegas) | Pasado ese tiempo → `SEARCH`. Si lo confirma antes → `TRACK` |

El filtro de Kalman (`KalmanCV2D`, modelo de velocidad constante) se aplica en el frame `odom`, no en píxeles. Cada medida (distancia y dirección) se pasa a `odom` con la pose del robot. Si filtraras en la imagen, el propio giro del robot movería el objetivo en la imagen y el filtro creería que el objetivo cambia de velocidad. En `odom` la persona anda en línea recta aunque el robot gire.

```python
self.kf.predict(t - self.kf_t)                                  # siempre
if obs is not None:
    self.kf.update(level_to_odom(obs.p_level, pose, self.cam))  # solo con medida
```

![Oclusión con y sin Kalman](img/robustez_oclusion.png)

La caja azul tapa al objetivo 1,2 s. **Con Kalman** el robot pasa a `PREDICT`, sigue moviéndose hacia la posición predicha (error medio de la predicción 11,8 cm, máximo 17,9 cm) y lo recupera sin pararse. **Sin Kalman** el watchdog salta a los 0,5 s, el robot se para y al volver a verlo está 33 cm más lejos de lo que debería. Esa es la pérdida que aparece en la tabla. La predicción no es perfecta: el filtro arrastra algo de velocidad lateral de la curva anterior y por eso, durante la oclusión, el error lateral real del PI llega a 95 px (pico gris de la figura de controladores). Al volver a verlo se corrige en menos de un segundo.

## Resultados

![GIF del seguidor durante la oclusión](img/seguidor.gif)

Una vuelta de 42 s en el simulador, cámara a 15 Hz, ruido de píxel 3. Errores medidos contra la verdad del simulador (salida de `solve_offline.py`):

| Variante | Error medio de distancia (m) | Error lateral medio (px) | Pérdidas | Tiempo sin objetivo (s) | Tiempo siguiendo al distractor (s) | Cambios de signo de w |
| --- | --- | --- | --- | --- | --- | --- |
| P | 0.261 | 24.7 | 0 | 0.0 | 0.1 | 6 |
| PI | 0.060 | 8.5 | 0 | 0.0 | 0.0 | 6 |
| P + zona muerta + sat | 0.261 | 25.0 | 0 | 0.0 | 0.0 | 2 |
| PI, distancia por altura | 0.052 | 8.2 | 0 | 0.0 | 0.1 | 6 |
| PI sin Kalman (watchdog) | 0.080 | 9.3 | 1 | 0.9 | 0.0 | 5 |
| PI, HSV ancho + mayor blob | 0.088 | 67.7 | 1 | 2.7 | 3.2 | 7 |

- Todas usan confirmación de 3 frames, puerta, filtro de blobs parciales y distancia por profundidad salvo que se diga otra cosa.
- "Pérdidas" cuenta las veces que el watchdog llevó a `STOP`. "Tiempo siguiendo al distractor" cuenta los frames en que el blob elegido estaba más cerca (en la imagen) del armario que del objetivo. Los 0,1 s de algunas filas son frames en que el objetivo pasa justo delante del armario.
- Con distancia por altura el error es incluso algo menor que con profundidad en esta vuelta. Es porque el tamaño real es exactamente el que le damos y el objetivo se ve casi siempre de espaldas. El barrido del paso 2 muestra cuándo deja de ser así.
- La variante final (la del launch) es **PI con distancia por profundidad y Kalman**.

**Captura de la ejecución en ROS 2** (`/follower/debug_image` y `/sim/top_view` guardadas con [`capture_ros.py`](capture_ros.py) a los 26 s, justo después de la oclusión). Los estados publicados en `/follower/state` fueron `TRACK -> PREDICT -> TRACK`, igual que offline:

![Captura de la ejecución en ROS 2](img/ros_captura.png)

## Cómo ejecutarlo

Sin ROS (desde la raíz del repo, tarda unos 3 minutos porque simula 6 vueltas completas):

```bash
export PYTHONNOUSERSITE=1
python3 projects/03_seguidor_visual/solve_offline.py      # figuras en img/ y tabla de métricas
python3 projects/03_seguidor_visual/test_seguidor.py      # 12 tests
```

Con ROS 2 Humble:

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
cd pipeline_ws
colcon build --symlink-install --packages-up-to bootcamp_p03_follower   # el paquete y sus dependencias
source install/setup.bash
ros2 launch bootcamp_p03_follower follower.launch.py
```

En otra terminal (desde `pipeline_ws`, con el `export` y los mismos `source`):

```bash
ros2 topic echo /follower/state                              # TRACK casi siempre, PREDICT hacia t = 23 s
ros2 run rqt_image_view rqt_image_view /follower/debug_image # caja verde, flecha del error, estado y comando
ros2 run rqt_image_view rqt_image_view /sim/top_view         # el robot detrás de la caja roja
ros2 topic echo /cmd_vel                                     # v cerca de 0,3 m/s en las rectas
```

Variantes por argumento de launch o por parámetro:

```bash
ros2 launch bootcamp_p03_follower follower.launch.py controller:=p             # verás que se queda atrás
ros2 launch bootcamp_p03_follower follower.launch.py distance_mode:=size       # sin cámara de profundidad
ros2 launch bootcamp_p03_follower follower.launch.py viewer:=true              # abre la imagen de debug
```

Las ganancias están en [`config/params.yaml`](../../pipeline_ws/src/projects/bootcamp_p03_follower/config/params.yaml). El nodo las lee al arrancar, así que tras cambiarlas hay que relanzar.

## Variantes que te pueden pedir

| Variante | Qué cambiarías |
| --- | --- |
| Seguir a una persona real en vez de un color | Cambia `perceive()` por un detector de personas (red neuronal) y usa la altura de la caja del detector. El resto (distancia, Kalman, control) no cambia |
| Mantener además un ángulo (ir al lado, no detrás) | El objetivo deja de ser "centrado a 1 m" y pasa a ser un punto desplazado en el frame del objetivo. Usa la posición del Kalman en `odom` y `go_to_point()` hacia ese punto |
| Solo cámara RGB, sin profundidad | `distance_mode: size`. Calibra la altura real con una medida a distancia conocida y considera el sesgo del barrido |
| Que no se pierda tras una oclusión larga | Sube `predict_horizon` y la puerta con el tiempo sin medida (la incertidumbre crece). Usa la búsqueda hacia la última dirección conocida |
| Objetivo que acelera o se para | Añade feedforward con la velocidad del Kalman (`v = v_objetivo + kp * error`) en vez de depender del integrador, y usa `p_dz_sat` para que no tiemble parado |
| Varios objetivos del mismo color | Un tracker por identidad (`CentroidTracker` o asignación húngara con Kalman por objetivo) y un servicio para elegir cuál seguir, como `SetTarget` en `bootcamp_pipeline` |

## Errores típicos en este problema

| Síntoma | Causa | Solución |
| --- | --- | --- |
| El robot gira hacia el lado contrario y pierde el objetivo | Signo del giro al revés | `angular.z = -k * error_x`. Pruébalo 2 s con el objetivo a un lado |
| Sigue al objetivo pero siempre 30 cm por detrás | Controlador P con objetivo en movimiento | Añade integral (PI) o feedforward de la velocidad del objetivo |
| Se va hacia un objeto naranja o marrón | Rango HSV demasiado ancho y "el blob más grande" | Ajusta el rango con `tools/hsv_tuner.py` y elige el blob más cercano a la predicción |
| Tras una oclusión el robot gira hacia donde no es | Medidas parciales (blob cortado) metidas en el Kalman | Descarta blobs estrechos o pegados al borde antes de actualizar el filtro |
| Distancia por tamaño sesgada siempre igual | Tamaño real mal supuesto o cabeceo de cámara ignorado | Calibra con una medida a distancia conocida. Usa la altura, no el ancho |
| Distancia por profundidad que salta a valores lejanos | Mediana de una caja que incluye fondo, o profundidad desincronizada del color | Mediana del centro de la caja y `ApproximateTimeSynchronizer` con el color |
| El robot sigue moviéndose al perder el objetivo | Sin watchdog, el último comando se repite | `Watchdog` en el timer de control y `Twist()` a cero al cerrar el nodo |
| El integrador hace que se pase de largo al recuperar | Windup durante la pérdida | Satura el integrador, congélalo al predecir y resetéalo en `STOP` y `SEARCH` |

## Preguntas que te pueden hacer

1. **¿Por qué el P no llega a 1,0 m si el objetivo se mueve?** Porque necesita un error para producir velocidad. A 0,3 m/s y `kp = 0,8` el error de equilibrio es 0,375 m. El PI o un feedforward lo quitan.
2. **¿Tamaño aparente o profundidad?** Profundidad si hay sensor, porque no depende del tamaño real ni de la orientación. Tamaño si solo hay RGB, sabiendo que un 10% de error en el tamaño supuesto es un 10% de error en la distancia.
3. **¿Por qué la altura y no el área?** La altura de una persona no cambia al girarse. El área cambia con la orientación y con cualquier oclusión parcial.
4. **¿Por qué el Kalman en `odom` y no en píxeles?** Porque en `odom` el objetivo se mueve de forma sencilla (velocidad casi constante). En la imagen su movimiento mezcla el suyo con el del robot, sobre todo al girar.
5. **¿Qué pasa si se pierde el objetivo?** Con Kalman predice hasta 1,5 s. Si no vuelve, el watchdog lo para 1 s y luego gira hacia el lado donde lo vio por última vez hasta confirmarlo 3 frames seguidos.
6. **¿Para qué sirve la confirmación de N frames?** Para no arrancar ni cambiar de objetivo por una detección suelta (un reflejo, ruido). Cuesta N frames de retraso, 0,2 s a 15 Hz con N = 3.
7. **¿Por qué el control va en un timer y no en el callback de imagen?** Para que el watchdog funcione aunque dejen de llegar imágenes. Si el control estuviera en el callback, sin imágenes no habría nadie que parase el robot.
8. **¿Cómo comprobarías que funciona en el robot real?** Primero el signo del giro con el robot en el sitio. Luego velocidades bajas, la imagen de debug abierta y `ros2 topic echo /follower/state`. Mido la distancia real con una cinta y la comparo con la estimada.

## Archivos

| Archivo | Qué hace |
| --- | --- |
| [`solve_offline.py`](solve_offline.py) | Ejecuta las 6 variantes en lazo cerrado con `sim_core`, el barrido de distancia, todas las figuras, el GIF y la tabla |
| [`test_seguidor.py`](test_seguidor.py) | 12 tests: geometría, signo, percepción en el mundo real del proyecto, puerta, watchdog, Kalman, retraso del P frente al PI |
| [`capture_ros.py`](capture_ros.py) | Guarda la imagen de debug y la vista cenital de una ejecución en ROS 2 |
| [`img/`](img) | Figuras y GIF |
| [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p03_follower/bootcamp_p03_follower/logic.py) | Lógica sin ROS: cámara, `perceive()`, `FollowerCore`, `draw_debug()` |
| [`follower_node.py`](../../pipeline_ws/src/projects/bootcamp_p03_follower/bootcamp_p03_follower/follower_node.py) | Nodo `follower`: suscripciones, sincronización color y profundidad, timer de control, publicaciones |
| [`follower.launch.py`](../../pipeline_ws/src/projects/bootcamp_p03_follower/launch/follower.launch.py) | Arranca `sim_world` con el mundo del proyecto y el nodo |
| [`params.yaml`](../../pipeline_ws/src/projects/bootcamp_p03_follower/config/params.yaml) | Ganancias, modo de distancia, tiempos, tamaño del objetivo |
| [`follow.yaml`](../../pipeline_ws/src/projects/bootcamp_p03_follower/worlds/follow.yaml) | Mundo: caja roja con trayectoria, armario naranja, caja azul que cruza |
