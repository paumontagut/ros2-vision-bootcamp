[← Índice de proyectos](../README.md) · [← Anterior: 05 Cinta transportadora](../05_cinta_transportadora/) · [Siguiente: 07 Navegación en rejilla →](../07_navegacion_rejilla/)

# 06 · Medir cajas con visión y planificar el palé

> Una cámara cenital con profundidad mide cada caja al milímetro y un planificador decide dónde va cada una en un palé de 1,20 x 0,80 m sin solapes, sin salirse y en un orden que el brazo pueda ejecutar. Aprendes a corregir el paralaje y a defender una heurística frente a un problema NP-difícil.

![Medición y plan del palé](img/principal.png)

## El enunciado

> En una celda de paletizado llegan cajas de tamaños distintos a una zona de entrada. Encima hay una cámara RGBD fija a 2,0 m mirando hacia abajo.
>
> **Entradas**: `/camera/image_raw` (bgr8), `/camera/depth/image_raw` (16UC1 en mm, alineada con el color), `/camera/camera_info`.
>
> **Salidas**:
> 1. El largo, ancho y alto de cada caja en metros, publicados en ROS 2.
> 2. Un servicio que devuelva dónde colocar cada caja en un palé EUR de 1,20 x 0,80 m, con un margen mínimo entre cajas, y en qué orden debe ponerlas el brazo.
> 3. Marcadores para RViz y una imagen del plan.
>
> **Criterio de éxito**: error de medida por debajo de 5 mm por lado, ningún solape ni caja fuera del palé (comprobado con las medidas reales), ocupación lo más alta posible y planificación en menos de un segundo.

## Qué practica

- Segmentar con la imagen de profundidad y medir con `cv2.minAreaRect` en metros ([03 Contornos, centroides y cajas](../../docs/03_vision.md#contornos-centroides-y-cajas)).
- Modelo pinhole y paso de píxel a metros a una profundidad conocida ([03 De píxel a mundo](../../docs/03_vision.md#de-píxel-a-mundo)), con `pixel_to_3d` de [`vision_utils.py`](../../snippets/vision_utils.py).
- Colocación de rectángulos ([04 Empaquetar o colocar](../../docs/04_algoritmos.md#empaquetar-o-colocar-estilo-paletizado)) con `place_rectangles` y `rects_overlap` de [`algo_utils.py`](../../snippets/algo_utils.py).
- Complejidad de algoritmos ([04 Complejidad](../../docs/04_algoritmos.md#complejidad-por-si-preguntan)).
- Sincronizar color, profundidad y `CameraInfo` ([02 RGBD](../../docs/02_ros2.md#sincronizar-imagen-profundidad-y-camerainfo-rgbd)).
- Servicio propio en un paquete de interfaces ([02 Servicio](../../docs/02_ros2.md#servicio-cliente-y-servidor), [06 Estructura de paquetes](../../docs/06_estructura_paquetes.md)).
- Marcadores de RViz y TF estática ([02 TF2](../../docs/02_ros2.md#tf2)).

## Cómo pensarlo en los primeros 10 minutos

1. **Separar dos problemas**. Medir (visión) y colocar (algoritmo) solo se tocan en una lista de tamaños. Si la medida falla, el plan falla. Por eso primero hago que la medida sea buena y luego me olvido de la cámara.
2. **Qué mido exactamente**. Desde arriba veo la cara superior de cada caja y, si no está justo debajo de la cámara, también un lateral. La cara superior está a `H - h` de la cámara, no a `H`. Si escalo los píxeles como si estuviera en el suelo, la caja sale más grande (paralaje). Con profundidad lo arreglo gratis: cojo solo la cara superior y escalo con su profundidad.
3. **Preguntas al evaluador**. ¿Hay cámara de profundidad o solo color? ¿Se puede girar una caja 90°? ¿Qué margen entre cajas? ¿Puede sobresalir del palé? ¿Una capa o varias? ¿Dónde está el brazo? ¿Importa más meter más cajas o más área?
4. **Primero algo que funcione**. La heurística voraz de `place_rectangles` ya da un plan válido en una línea. Con eso cierro el pipeline de punta a punta (medir, planificar, publicar) y después mejoro el algoritmo.
5. **Definir la métrica antes de comparar**. Ocupación = área colocada / área del palé. También cuento cuántas cajas no caben. No son lo mismo, porque meter muchas pequeñas sube la cuenta y baja la ocupación.

## Arquitectura

```mermaid
flowchart LR
    sim["sim_world (bootcamp_sim)"] -- "/camera/image_raw (Image)" --> meas[box_measurer]
    sim -- "/camera/depth/image_raw (Image 16UC1)" --> meas
    sim -- "/camera/camera_info (CameraInfo)" --> meas
    meas -- "/boxes/measured (BoxMeasurementArray)" --> plan[pallet_planner]
    meas -- "/box_measurer/debug_image (Image)" --> view[rqt_image_view]
    meas -- "/boxes/markers (MarkerArray)" --> rviz[RViz]
    plan -- "/pallet/plan (PoseArray)" --> arm["brazo (fuera del proyecto)"]
    plan -- "/pallet/markers (MarkerArray)" --> rviz
    plan -- "/pallet/plan_image (Image)" --> view
    client["ros2 service call"] -- "/plan_pallet (PlanPallet)" --> plan
```

| Topic o servicio | Tipo | Quién | Qué lleva |
| --- | --- | --- | --- |
| `/boxes/measured` | `bootcamp_p06_interfaces/BoxMeasurementArray` | `box_measurer` | id, pose del centro de la cara superior (frame óptico), largo, ancho, alto en m. Stamp de la imagen |
| `/boxes/markers` | `visualization_msgs/MarkerArray` | `box_measurer` | un cubo verde translúcido por caja medida |
| `/box_measurer/debug_image` | `sensor_msgs/Image` | `box_measurer` | rectángulos medidos y tamaños en mm |
| `/pallet/plan` | `geometry_msgs/PoseArray` | `pallet_planner` | centros en el frame `pallet`, en el orden del brazo. z = alto de la caja, giro de 90° si va rotada |
| `/pallet/markers` | `visualization_msgs/MarkerArray` | `pallet_planner` | palé, cajas con su color, número de paso y base del brazo |
| `/pallet/plan_image` | `sensor_msgs/Image` | `pallet_planner` | vista cenital del plan |
| TF `odom -> pallet` | estática | `pallet_planner` | dónde está el palé (parámetro `pallet_pose`) |
| `/plan_pallet` | `bootcamp_p06_interfaces/srv/PlanPallet` | `pallet_planner` | pide un plan con otra estrategia, otro margen o tamaños a mano |

El servicio está definido así (campos vacíos o negativos usan los parámetros del nodo):

```
float64[] lengths            # empty: use the last measurement
float64[] widths
string strategy ""           # fifo, greedy, bottom_left, random_search
bool allow_rotation true
float64 margin -1.0
---
bool success
string message
geometry_msgs/PoseArray placements   # arm order
int32[] box_ids
float64[] placed_lengths
float64[] placed_widths
int32[] unplaced_ids
float64 occupancy
```

## La solución paso a paso

### 1. El mundo

[`worlds/palletizing.yaml`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/worlds/palletizing.yaml): 12 cajas de 20 x 15 cm a 45 x 30 cm y de 10 a 35 cm de alto, giradas y sin tocarse. Cámara de 960 x 720 con `fx = 600` a 2,0 m. Un píxel en el suelo mide `2,0 / 600 = 3,3 mm`. Ese número es el límite natural de la precisión.

### 2. Segmentar con profundidad, no con color

Todo lo que esté al menos 3 cm por encima del suelo es objeto. Así da igual el color de la caja (hay una negra y una blanca) o la iluminación. Cada componente conexa es una caja.

Dentro de cada caja, la **cara superior** son los píxeles cuya profundidad está a menos de 8 mm de la parte más cercana. Con la cámara mirando recto hacia abajo, toda la cara superior tiene la misma profundidad `Z = H - h`. Los laterales están más lejos y quedan fuera.

```python
comp = labels[y0:y1, x0:x1] == k                       # work in the bounding box only
dz = depth_mm[y0:y1, x0:x1].astype(np.float64) / 1000.0
top = float(np.percentile(dz[comp], 5))                 # nearest part of the object = top face
top_sel = comp & (np.abs(dz - top) <= top_tolerance)
```

### 3. `minAreaRect` en metros

Paso cada punto del contorno a metros en el plano de la cara superior (pinhole con `Z` conocida) y llamo a `minAreaRect` sobre esos puntos. Hacerlo en metros y no en píxeles mantiene la medida bien aunque `fx` y `fy` sean distintos. La altura sale gratis: `h = H - Z`.

```python
xy = np.column_stack([(pts[:, 0] - cx) / fx * depth, (pts[:, 1] - cy) / fy * depth])
(mx, my), (a, b), _ = cv2.minAreaRect(xy.astype(np.float32))
```

![Medición anotada](img/medicion_anotada.png)

### 4. Paralaje y cómo corregirlo

Comparo tres formas de medir la misma escena:

| Método | Qué hace | Error medio | Error máximo |
| --- | --- | --- | --- |
| Silueta completa, escala del suelo | lo que da una máscara de color: cara superior más lateral, `Z = H` | 90,6 mm | 227,8 mm |
| Cara superior, escala del suelo | solo la cara superior, pero `Z = H` | 41,7 mm | 88,7 mm |
| Cara superior, `Z` medida | cara superior escalada con su propia profundidad | 2,9 mm | 4,9 mm |
| Igual, con sesgo calibrado | resta 0,69 px de sesgo fijo | **1,3 mm** | **2,9 mm** |

El error de "escala del suelo" es exactamente el factor `H / (H - h)`. Una caja de 300 mm y 30 cm de alto vista desde 2 m sale `300 · 2 / 1,7 = 353 mm`. La curva medida sigue a la teoría:

![Paralaje](img/paralaje.png)

Formas de corregirlo:

- **Con profundidad** (lo que hace el nodo): escalar con la `Z` de la cara superior.
- **Sin profundidad, con el alto conocido**: `L_real = L_medido · (H - h) / H`.
- **Sin profundidad ni alto**: medir el alto aparte (sensor láser, cortina de luz) o poner la cámara más alta y con más zoom. El error relativo es `h / (H - h)`, así que una cámara más alta lo reduce.
- **Nunca** usar la silueta de color entera para medir, porque incluye los laterales, que se ven más cuanto más lejos del centro óptico está la caja.

### 5. Calibrar el sesgo de un píxel

Aun bien hecho queda un sesgo positivo de unos 3 mm (casi un píxel). Viene de cómo cae el borde real sobre la rejilla de píxeles. Es sistemático, así que se calibra. Mido una caja conocida de 25 x 20 cm en 5 posiciones y giros, y promedio. Una sola posición no basta, porque en las 5 poses salió `-0,09`, `0,54`, `0,91`, `1,40` y `0,71` px. La media es 0,69 px y va al parámetro `bias_px`.

![Error por caja](img/error_medida.png)

### 6. Margen y seguridad

Antes de planificar sumo 3 mm a cada lado medido (`size_safety`), que es el error máximo observado. El margen entre cajas (`margin`, 10 mm) se implementa inflando cada caja y el palé en la misma cantidad. Así las cajas pueden tocar el borde del palé pero nunca entre ellas, y se reutiliza `place_rectangles` sin tocarla:

```python
inflated = [(a + margin, b + margin) for a, b in sizes]
W, H = pallet[0] + margin, pallet[1] + margin
```

### 7. Cuatro estrategias de colocación

Todas colocan las cajas una a una en el punto libre más bajo y luego más a la izquierda. Cambian el orden y los candidatos.

| Estrategia | Orden | Candidatos | Complejidad |
| --- | --- | --- | --- |
| `fifo` | de llegada | `(0, 0)` y las esquinas derecha y superior de cada caja puesta | O(n³): n cajas · 2n candidatos · n comprobaciones de solape |
| `greedy` (`place_rectangles`) | mayor área primero | igual | O(n log n + n³) |
| `bottom_left` | mayor área primero | todas las combinaciones de bordes `x` y bordes `y` de las cajas puestas, así encuentra huecos | O(n⁴): n² candidatos · n comprobaciones, por caja |
| `random_search` | K órdenes aleatorios más el de mayor área, con `bottom_left`, se queda el mejor | igual | O(K · n⁴) |

`random_search` busca en el espacio de órdenes y no en el de posiciones. El orden es lo que más cambia el resultado y probar K órdenes es trivial de paralelizar y de cortar por tiempo.

![Estrategias](img/estrategias.png)

### 8. Por qué una heurística

Colocar rectángulos en un rectángulo maximizando el área es NP-difícil. Contiene como caso particular la suma de subconjuntos. Si todas las cajas miden lo mismo que el palé en `y`, decidir si alguna combinación llena el palé exactamente es elegir números que sumen 1,20. No se conoce ningún algoritmo exacto que no crezca de forma exponencial con n. Un solver exacto (programación entera, ramificación y poda) puede tardar minutos con 20 cajas y no sabes cuánto. En una prueba de un día, y en una celda que tiene que decidir en menos de un segundo, lo correcto es una heurística rápida, comprobada con un verificador (`check_plan`) y medida contra una cota superior (`min(1, área de las cajas / área del palé)`).

### 9. Orden para el brazo

El orden en que el algoritmo **calcula** el plan no es el orden en que el brazo debe **ejecutarlo**. El planificador empieza por la fila más baja, que es la más cercana al brazo. Si el brazo la pone primero, luego tiene que pasar por encima de ella para llegar al fondo. `arm_sequence` ordena por distancia a la base del brazo, de mayor a menor. Para medirlo, `approach_conflicts` cuenta cuántas veces la línea recta del brazo al centro de la caja cruza una caja ya colocada (aproximación en 2D de "el brazo o la caja que lleva pasan por encima de otra").

![Secuencia del brazo](img/secuencia_brazo.png)

![Colocación en orden](img/colocacion.gif)

## Resultados

Todo sale de `python3 projects/06_paletizado/solve_offline.py` (tiempos en este portátil, varían entre ejecuciones).

**Medición** (12 cajas, sesgo calibrado):

| Métrica | Valor |
| --- | --- |
| Error medio de largo y ancho | 1,3 mm |
| Error máximo | 2,9 mm |
| Error del alto | ≤ 1 mm |
| Error de posición del centro | media 0,8 mm, máximo 1,6 mm |
| Tiempo de medida | unos 9 a 13 ms para las 12 cajas (960 x 720) |

**Plan de las 12 cajas medidas** (área total 120 % del palé, margen 10 mm):

| Estrategia | Rotación | Ocupación | Colocadas | No caben | Tiempo |
| --- | --- | --- | --- | --- | --- |
| fifo | sí | 74,4 % | 8 | 4 | 1,7 ms |
| greedy | sí | 78,2 % | 6 | 6 | 0,2 ms |
| bottom_left | sí | 78,2 % | 6 | 6 | 1,7 ms |
| random_search (200) | sí | **86,3 %** | **9** | **3** | 317 ms |
| fifo | no | 68,0 % | 7 | 5 | 1,2 ms |
| greedy | no | 80,1 % | 7 | 5 | 0,1 ms |
| bottom_left | no | 83,3 % | 7 | 5 | 1,1 ms |
| random_search (200) | no | 86,7 % | 9 | 3 | 242 ms |

Dos lecturas útiles. Primera, `fifo` mete más cajas que `greedy` pero ocupa menos, porque mete las pequeñas. Segunda, permitir la rotación no siempre mejora una heurística voraz: le da más opciones en cada paso pero elige mirando solo el paso actual.

El plan elegido (`random_search`) se calculó con las medidas y luego se comprobó colocando las cajas con su **tamaño real** en los mismos centros. Resultado, 0 solapes, 0 cajas fuera, hueco mínimo 13,5 mm (planificado 10 mm).

**60 envíos aleatorios** de 12 a 24 cajas (`random_search` con 100 órdenes):

| Estrategia | Ocupación media | Mínima | No caben (media) | Tiempo medio | Mejor o empatada |
| --- | --- | --- | --- | --- | --- |
| fifo | 73,6 % | 61,0 % | 6,0 | 2,5 ms | 0 / 60 |
| greedy | 82,9 % | 73,8 % | 8,9 | 0,4 ms | 8 / 60 |
| bottom_left | 84,1 % | 73,8 % | 8,8 | 2,3 ms | 23 / 60 |
| random_search | **86,6 %** | 73,8 % | 6,8 | 236 ms | **58 / 60** |

La cota superior media es 97,6 %. Ninguna llega, porque la cota no tiene en cuenta la forma de las cajas ni los márgenes.

![Benchmark](img/benchmark.png)

En el gráfico de tiempos, `greedy` es el más rápido con pocas cajas pero crece más deprisa (bucles en Python puro). `bottom_left` comprueba todos los candidatos a la vez con NumPy, así que su coste por candidato es mucho menor y crece más lento de lo que dice su O(n⁴) hasta n = 80.

**Margen entre cajas**: de 0 a 10 mm apenas cambia nada en este caso. Con 50 mm `random_search` baja de 89,9 % a 74,1 % y `fifo` se hunde al 51,0 %.

![Margen](img/margen.png)

**Orden del brazo** (plan de `random_search`):

| Secuencia | Aproximaciones que cruzan una caja ya puesta |
| --- | --- |
| orden del planificador | 6 de 9 |
| la más cercana primero | 6 de 9 |
| la más lejana primero | **0 de 9** |

**Captura de la ejecución en ROS 2**. A la izquierda `/box_measurer/debug_image`, a la derecha `/pallet/plan_image`. El nodo dio el mismo plan que el script offline (`random_search: 9 placed, 3 do not fit, occupancy 86.3 %, 305 ms`).

![Captura en ROS 2](img/ros_captura.png)

## Cómo ejecutarlo

Sin ROS (desde cualquier carpeta):

```bash
export PYTHONNOUSERSITE=1
python3 projects/06_paletizado/solve_offline.py        # unos 20 s, regenera img/
python3 projects/06_paletizado/test_paletizado.py      # 14 tests
```

Con ROS 2 Humble:

```bash
cd pipeline_ws
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --symlink-install --packages-up-to bootcamp_p06_palletizing
source install/setup.bash
ros2 launch bootcamp_p06_palletizing palletizing.launch.py
```

`--packages-up-to` compila este paquete y todo lo que necesita (las interfaces del proyecto, `bootcamp_pipeline` y `bootcamp_sim`). `--symlink-install` enlaza los `.py` en vez de copiarlos, así un cambio en el código no obliga a recompilar. El launch acepta `strategy:=greedy` (u otra) y `noise:=8.0` (ruido en la imagen de color).

En otra terminal (con el mismo `source`):

```bash
ros2 topic echo /boxes/measured --once                  # 12 cajas, largo/ancho/alto en m
ros2 topic echo /pallet/plan --once                     # centros en el frame pallet, orden del brazo
ros2 run rqt_image_view rqt_image_view /box_measurer/debug_image
ros2 service call /plan_pallet bootcamp_p06_interfaces/srv/PlanPallet "{strategy: bottom_left}"
ros2 service call /plan_pallet bootcamp_p06_interfaces/srv/PlanPallet "{lengths: [0.6, 0.6, 0.6, 0.6], widths: [0.4, 0.4, 0.4, 0.4], margin: 0.0}"
```

La primera llamada replanifica las cajas medidas y responde `bottom_left: 6 placed, 6 do not fit, occupancy 78.2 %`, igual que el script offline. La segunda planifica 4 cajas a mano y responde `4 placed, 0 do not fit, occupancy 100.0 %`. En RViz pon Fixed Frame `odom` y añade `/pallet/markers`, `/boxes/markers` y `/sim/ground_truth`: los cubos verdes medidos coinciden con los del simulador.

## Variantes que te pueden pedir

| Variante | Qué cambiarías |
| --- | --- |
| Solo cámara de color, sin profundidad | Segmentar por diferencia con el fondo (`color_mask` o resta de una imagen vacía). Para el tamaño, pedir el alto o medirlo con otro sensor y aplicar `L · (H - h) / H`. Sin alto, el error crece con `h / (H - h)` |
| Varias capas | Planificar capa a capa con la misma rejilla 2D. Las pesadas en la primera capa (ordenar por peso antes que por área). Cada capa nueva solo puede apoyarse sobre zonas con soporte debajo (por ejemplo, al menos el 80 % de su base). El `z` de cada caja es la suma de alturas de la capa |
| No se permite girar las cajas | `allow_rotation: false` en el parámetro o en el servicio. En la tabla de resultados está el efecto |
| Las cajas llegan una a una por una cinta (en línea) | No hay orden que elegir: `fifo` con candidatos `bottom_left`, o una zona de espera de k cajas donde eliges cuál colocar (búsqueda en esas k) |
| Cajas giradas en el palé con ángulos arbitrarios | No compensa. Se alinean siempre con el palé. Lo que cambia es que el brazo debe girar la caja: `yaw_opt` medido menos el giro del plan |
| Optimizar estabilidad en vez de área | Cambiar la puntuación de `random_search`: penalizar huecos internos o premiar que el centro de masas quede en el centro del palé |

## Errores típicos en este problema

| Síntoma | Causa | Solución |
| --- | --- | --- |
| Las cajas altas salen 10 a 15 % más grandes | Se escala con la altura de la cámara al suelo (paralaje) | Escalar con la profundidad de la cara superior |
| Las cajas lejos del centro salen aún más grandes | La máscara incluye el lateral visible | Quedarse solo con los píxeles de la cara superior por profundidad |
| Dos cajas cercanas se miden como una | Sus siluetas (con laterales) se tocan en la imagen | Separarlas en la zona de entrada, o segmentar por la cara superior y separar por profundidad |
| El plan dice que caben pero en la realidad chocan | El tamaño medido es menor que el real | Sumar el error máximo de medida (`size_safety`) y comprobar con `check_plan` |
| Una caja de 1,2 m exactos no cabe | Comparación de flotantes `x + w > W` | Tolerancia `EPS = 1e-9` en las comparaciones |
| El brazo choca con cajas ya puestas | Se ejecuta en el orden en que se calculó el plan | Reordenar con `arm_sequence` (la más lejana primero) |
| El medidor no publica nada | El sincronizador no junta imagen, profundidad y `CameraInfo` | Comprobar que los tres llegan con `ros2 topic hz` y subir `slop` |

## Preguntas que te pueden hacer

1. **¿Por qué mides la cara superior y no la silueta?** Porque la silueta incluye los laterales visibles, que dependen de dónde está la caja en la imagen. La cara superior es un rectángulo a una profundidad única y conocida.
2. **¿Cuánto error mete el paralaje?** Un factor `H / (H - h)`. Con la cámara a 2 m y una caja de 30 cm, un 17,6 %. Medido aquí: 41,7 mm de media sin corregir, 2,9 mm corrigiendo.
3. **¿De dónde sale el límite de precisión?** Del tamaño del píxel en la cara superior, `Z / fx`, unos 3 mm. Con esto el error es de 1 a 3 mm tras calibrar el sesgo.
4. **¿Por qué no un algoritmo óptimo?** El empaquetado 2D es NP-difícil. Una heurística con verificador y cota superior da un plan válido en milisegundos y sabes cuánto te podrías estar dejando.
5. **¿Por qué `random_search` mejora tanto?** Porque el orden decide casi todo en una heurística voraz. Probar 200 órdenes cuesta 0,3 s y sube la ocupación del 78 % al 86 % en este caso.
6. **¿Cómo implementas el margen sin reescribir el algoritmo?** Inflando cada caja y el palé en el mismo margen. Las cajas infladas no se solapan, así que las reales quedan separadas al menos ese margen.
7. **¿En qué orden coloca el brazo?** La más lejana primero. Así nunca pasa por encima de una caja ya colocada. Con el orden del planificador, 6 de 9 aproximaciones cruzaban una caja.
8. **¿Qué harías para varias capas?** Misma rejilla 2D por capa, pesadas abajo, comprobar soporte de cada caja sobre la capa inferior y sumar alturas para el `z`.

## Archivos

| Archivo | Qué hace |
| --- | --- |
| [`solve_offline.py`](solve_offline.py) | Ejecuta todo sin ROS y genera las figuras de `img/` |
| [`test_paletizado.py`](test_paletizado.py) | 14 tests de medida, estrategias, márgenes y secuencia |
| [`img/`](img) | Figuras y la captura de ROS 2 |
| [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/bootcamp_p06_palletizing/logic.py) | Lógica sin ROS: `measure_boxes`, `plan_pallet`, `arm_sequence`, `check_plan`, dibujo |
| [`box_measurer.py`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/bootcamp_p06_palletizing/box_measurer.py) | Nodo: imagen, profundidad y `CameraInfo` a medidas |
| [`pallet_planner.py`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/bootcamp_p06_palletizing/pallet_planner.py) | Nodo: servicio `/plan_pallet`, plan, marcadores, imagen y TF del palé |
| [`palletizing.launch.py`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/launch/palletizing.launch.py) | Simulador con el mundo propio más los dos nodos |
| [`params.yaml`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/config/params.yaml) | Altura de cámara, sesgo calibrado, palé, brazo, estrategia, margen |
| [`palletizing.yaml`](../../pipeline_ws/src/projects/bootcamp_p06_palletizing/worlds/palletizing.yaml) | Mundo: cámara cenital a 2 m y 12 cajas |
| [`bootcamp_p06_interfaces/`](../../pipeline_ws/src/projects/bootcamp_p06_interfaces) | `BoxMeasurement.msg`, `BoxMeasurementArray.msg`, `PlanPallet.srv` |
