[← Índice de proyectos](../README.md) · [← Anterior: 03 Seguidor visual](../03_seguidor_visual/) · [Siguiente: 05 Cinta transportadora →](../05_cinta_transportadora/)

# 04 · Punto de agarre de cajas con una cámara RGB-D inclinada

> Con color y profundidad de una cámara que mira en diagonal a una mesa, encontrar cada caja y dar a un brazo el centro de su cara superior, el yaw de agarre y la apertura de pinza, todo en `base_link`. Aprendes a sincronizar RGB-D, a pasar de píxeles a metros sin que la perspectiva te engañe y a que el ruido de profundidad no te mueva el agarre.

![Agarres estimados sobre la imagen](img/05_agarres.png)

## El enunciado

> Un brazo tiene una cámara RGB-D fija que mira hacia la mesa de trabajo con una inclinación de unos 45°. Sobre la mesa hay cajas de varios tamaños, colores y orientaciones. Algunas están pegadas entre sí.
>
> **Entradas:** `/camera/image_raw` (bgr8), `/camera/depth/image_raw` (16UC1 en mm, alineada con el color), `/camera/camera_info` y el árbol TF (`base_link → camera_link → camera_optical_frame`).
>
> **Salidas:** un `geometry_msgs/PoseArray` en `base_link` con una pose por caja que se pueda coger (posición = centro de la cara superior, orientación = yaw de agarre), marcadores para RViz y una imagen de depuración.
>
> **Criterio de éxito:** error de posición por debajo de 5 mm, de yaw por debajo de 2° y de ancho por debajo de 5 mm, también con ruido realista de profundidad. Las cajas que no caben en la pinza (10 cm de apertura máxima) no se publican.

## Qué practica

- Sincronizar color, profundidad y `CameraInfo` con `message_filters` ([02 Sincronizar RGBD](../../docs/02_ros2.md#sincronizar-imagen-profundidad-y-camerainfo-rgbd)).
- Unidades de profundidad (16UC1 en mm, 0 = sin dato) y retroproyección con K ([03 De píxel a mundo](../../docs/03_vision.md#de-píxel-a-mundo), [03 Nubes de puntos](../../docs/03_vision.md#estéreo-y-nubes-de-puntos)).
- Frames óptico y `base_link`, TF2 ([03 Frames de cámara](../../docs/03_vision.md#frames-de-cámara-rep-103-la-causa-de-las-poses-giradas-90), [02 TF2](../../docs/02_ros2.md#tf2)).
- Segmentación por color en HSV ([03 Segmentar por color](../../docs/03_vision.md#segmentar-por-color-hsv)) con `color_mask()` de [`vision_utils.py`](../../snippets/vision_utils.py), transformada de distancia y watershed.
- `minAreaRect` y PCA para orientación, mediana frente a media, erosión de máscaras.
- `yaw_to_quaternion()` y `wrap_angle()` de [`control_utils.py`](../../snippets/control_utils.py), `optimal_assignment()` de [`algo_utils.py`](../../snippets/algo_utils.py) para emparejar estimaciones con la verdad.

## Cómo pensarlo en los primeros 10 minutos

**Descomponer.** Son cuatro problemas encadenados:

1. Recibir tres topics del mismo instante (sincronización).
2. Saber qué píxeles son la cara de arriba de cada caja (segmentación).
3. Pasar esos píxeles a puntos 3D en `base_link` (geometría).
4. Resumir los puntos en una pose de agarre: centro, altura, yaw y ancho (estimación robusta).

**Decisiones que tomaría pronto.**

- El agarre es desde arriba con una pinza paralela. Basta el yaw (giro alrededor de z), no una orientación 3D completa. Los dedos cierran sobre el lado corto, así que el yaw publicado es la dirección del lado largo.
- La orientación se mide **en metros sobre el plano de la mesa**, nunca en la imagen. Con la cámara inclinada un rectángulo se ve como un trapecio y los ángulos de la imagen no son los del mundo.
- La cara superior es horizontal. Esto es un dato muy valioso, porque basta estimar **un número** con la profundidad (la altura) y el resto sale de los rayos de los píxeles, que no tienen ruido.

**Preguntas al evaluador.**

- ¿La profundidad está alineada al color? ¿En qué unidades llega?
- ¿Las cajas pueden estar apiladas o solo apoyadas en la mesa?
- ¿Qué pinza hay (apertura máxima) y qué convención de yaw espera el planificador del brazo?
- ¿Hay cajas del mismo color pegadas? (cambia mucho la segmentación)

**Lo primero que funciona.** Máscara de color, mediana de la profundidad en el centro del blob, `pixel_to_3d` y TF a `base_link`. Eso ya da una posición. Después se añaden cara superior, separación de cajas pegadas, yaw y apertura.

## Arquitectura

```mermaid
flowchart LR
    sim["sim_world"] -->|"/camera/image_raw (Image)"| det["grasp_detector"]
    sim -->|"/camera/depth/image_raw (Image 16UC1)"| det
    sim -->|"/camera/camera_info (CameraInfo)"| det
    sim -->|"/tf_static (TFMessage)"| det
    det -->|"/grasp/poses (PoseArray)"| arm["planificador del brazo"]
    det -->|"/grasp/markers (MarkerArray)"| rviz["RViz"]
    det -->|"/grasp/debug_image (Image)"| view["rqt_image_view"]
```

| Topic | Tipo | Quién | Qué lleva |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` bgr8 | sim → detector | imagen color |
| `/camera/depth/image_raw` | `sensor_msgs/Image` 16UC1 | sim → detector | profundidad en mm alineada al color, 0 = sin dato |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | sim → detector | K (fx, fy, cx, cy) |
| `/tf_static` | `tf2_msgs/TFMessage` | sim → detector | `base_link → camera_link → camera_optical_frame` |
| `/grasp/poses` | `geometry_msgs/PoseArray` | detector → brazo | una pose por caja que cabe en la pinza, en `base_link`, stamp de la imagen |
| `/grasp/markers` | `visualization_msgs/MarkerArray` | detector → RViz | flecha de yaw, barra de apertura (verde cabe, roja no) y texto |
| `/grasp/debug_image` | `sensor_msgs/Image` bgr8 | detector → visor | imagen con máscaras, ejes y dedos dibujados |

Toda la lógica está en [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/bootcamp_p04_grasp/logic.py), sin ROS. El nodo solo convierte mensajes, pide la TF y publica. El script offline y los tests importan el mismo módulo.

## La solución paso a paso

### 1. Escena y sincronización

![Escena](img/01_escena.png)

La cámara está a 0,65 m de altura con un pitch de 0,80 rad (46° hacia abajo). Hay 7 cajas. Las dos verdes se tocan y tienen la misma altura. Las dos azules se tocan y tienen alturas distintas. La azul grande mide 10 cm de ancho y no cabe en la pinza.

Los tres topics llegan por separado. `ApproximateTimeSynchronizer` los empareja por stamp y llama a un solo callback con los tres:

```python
subs = [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos),
        Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos),
        Subscriber(self, CameraInfo, "/camera/camera_info", qos_profile=qos)]
self.sync = ApproximateTimeSynchronizer(subs, queue_size=10, slop=0.05)
self.sync.registerCallback(self.on_rgbd)
```

`slop` es la diferencia máxima de tiempo (en segundos) para considerar que tres mensajes son del mismo instante. La profundidad tiene que estar **alineada** al color (en una RealSense, el topic `aligned_depth_to_color`). Si no lo está, el píxel (u, v) de color y el de profundidad no son el mismo punto.

Las unidades se resuelven en un solo sitio:

```python
def depth_to_meters(depth):
    if depth.dtype == np.uint16:          # 16UC1: milímetros, 0 = sin dato
        out = depth.astype(np.float32) * 0.001
        out[depth == 0] = np.nan          # un 0 no es "a 0 m", es "no sé"
        return out
    ...                                    # 32FC1: metros, NaN o 0 = sin dato
```

Convertir los ceros a NaN evita el error clásico de promediar ceros y obtener una caja a media distancia.

### 2. Segmentación: una máscara de cara superior por caja

![Segmentación](img/02_segmentacion.png)

1. **Color.** `color_mask()` de los snippets para cada color (HSV con apertura y cierre).
2. **Cara superior.** Todas las caras de una caja tienen el mismo tono (H). Solo cambia el brillo (V). Con luz cenital la cara de arriba es la más clara, así que en cada blob se queda con los píxeles de V cercano al máximo (`V >= 0.88 * percentil 98`).
3. **Saltos de profundidad.** Donde la profundidad cambia más de 15 mm entre vecinos hay un borde físico. Antes se aplica una mediana 5x5 para que el ruido no parezca borde. Quitar esos píxeles separa las dos azules (distinta altura).
4. **Núcleos.** Cara superior menos bordes, con una apertura 3x3 que borra líneas de un píxel.
5. **Transformada de distancia.** Cada píxel vale su distancia al borde más cercano. Una caja tiene un único núcleo central. Dos cajas unidas por un contacto estrecho tienen dos picos.
6. **Watershed.** Las semillas (`dist >= 0.6 * max`) crecen sobre la imagen color y se paran en los cambios de color, por ejemplo la junta oscura entre las dos verdes.

```python
dist = cv2.distanceTransform(comp, cv2.DIST_L2, 5)
k, cores = cv2.connectedComponents((dist >= ratio * dist.max()).astype(np.uint8))
# ... una etiqueta por núcleo en markers ...
cv2.watershed(bgr, markers)
part = largest_component((markers == j) & (region > 0))
```

Un detalle que costó un rato. `cv2.watershed` inunda en orden FIFO. Si pones una semilla de "fondo" pegada a la región, se come las zonas de color uniforme antes de que lleguen las semillas de las cajas. Por eso no hay semilla de fondo. Las semillas inundan toda la imagen y el resultado se recorta con la máscara de la cara superior.

### 3. Nube de puntos en `base_link`

Cada píxel con profundidad válida se retroproyecta con el modelo pinhole y se lleva a `base_link` con la matriz T (de la TF en el nodo, o de la cadena de montaje en offline):

```python
p_opt = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], axis=-1)   # frame óptico
cloud = p_opt @ T[:3, :3].T + T[:3, 3]                                 # base_link
```

En el nodo, T sale de `lookup_transform("base_link", "camera_optical_frame", Time())`. `Time()` pide la última disponible, que vale porque la cámara está fija en el robot. Si la cámara estuviera en un brazo en movimiento habría que pedir la TF del stamp de la imagen.

![Nube en base_link](img/03_nube_base_link.png)

A la izquierda se ve la altura de los puntos de cada cara superior, con ruido. Los puntos no forman una línea horizontal sino una banda inclinada. Hay dos causas. El ruido real, y una limitación del simulador: pinta cada cara con una profundidad constante (la de su centro), así que la cara superior le sale como un plano perpendicular al eje óptico. Las dos cosas se resuelven igual, con estadística robusta para la altura y con el plano para la forma.

### 4. Altura, centro, yaw y apertura

```python
pts = cloud[eroded_mask & valid]
height = np.median(pts[:, 2])                         # un solo número robusto
xy = rays_to_plane(us, vs, K, T, height)[:, :2]       # cada píxel de la máscara cortado con z = height
center, length, width, yaw, corners = rect_long_axis(xy)  # minAreaRect en metros
opening = width + clearance                           # 1 cm de holgura por dedo
graspable = opening <= gripper_max
```

- **Altura.** Mediana de z sobre la máscara **erosionada**. Los píxeles del borde mezclan caja y fondo (ver el apartado de ruido).
- **Huella.** En lugar de usar el (x, y) de cada punto 3D, que hereda el ruido de profundidad, se corta el rayo de cada píxel con el plano horizontal `z = altura`. El rayo depende solo de K y de T, no tiene ruido. Es usar lo que sabes del problema (la cara es horizontal) para no depender de una medida ruidosa.
- **Centro.** El centro del rectángulo mínimo, no la media de los puntos. Los píxeles cercanos a la cámara cubren menos superficie, así que la media de puntos por píxel tira hacia la cámara.
- **Yaw.** Dirección del lado largo del `minAreaRect`, plegada a (-90°, 90°] porque un eje no tiene sentido (0° y 180° son el mismo agarre). Se compara con PCA (eje de mayor varianza de los puntos).
- **Apertura.** Lado corto más 2 cm. Si supera 10 cm la caja se marca "NO CABE" y no se publica en `/grasp/poses`.

**Por qué en metros y no en píxeles.** La cámara inclinada comprime las distancias hacia el fondo de la imagen. Un rectángulo en la mesa se ve como un trapecio, y su lado "largo" en la imagen puede ser el corto en la realidad.

![Píxeles vs metros](img/04_pixeles_vs_metros.png)

La caja `green_a` mide 110x70 mm, con el lado largo hacia delante. En la imagen ocupa 56x49 px y el lado más largo es el horizontal, así que `minAreaRect` en píxeles da el yaw girado 90°. La misma máscara llevada al plano de la mesa da 108x72 mm con el eje correcto. A la derecha, el error de yaw de los tres métodos por caja (escala logarítmica).

### 5. Resultado sobre la imagen y en planta

En la imagen de arriba la flecha roja es el yaw de agarre (lado largo) y las barras verdes son los dedos a la apertura necesaria. El contorno verde significa que se puede coger y el rojo que no cabe.

![Vista cenital](img/06_cenital.png)

## Resultados

Todo medido con `solve_offline.py` contra la verdad del archivo del mundo. Las estimaciones se emparejan con las cajas reales con el algoritmo húngaro (distancia en x, y).

**Sin ruido, método final (rayos + plano, mediana, erosión 2 px).** 7 de 7 cajas encontradas, unos 115 ms por fotograma en Python (medido en un portátil, varía con la carga).

| caja | x, y, z (m) | err xy (mm) | err z (mm) | yaw (°) | err yaw (°) | err yaw en píxeles (°) | ancho mm (err) | apertura (mm) | cabe |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| orange | 0.422, -0.021, 0.039 | 1.7 | -1.0 | -14.5 | 0.2 | 0.3 | 61 (+1.3) | 81 | sí |
| red | 0.402, 0.170, 0.058 | 1.7 | -1.6 | +20.2 | 0.1 | 4.5 | 72 (+1.7) | 92 | sí |
| blue_big | 0.563, -0.201, 0.067 | 3.6 | -2.9 | -28.5 | 0.2 | 4.8 | 102 (+2.2) | 122 | no |
| green_a | 0.662, 0.150, 0.080 | 2.2 | -0.3 | +0.0 | 0.0 | 90.0 | 72 (+1.9) | 92 | sí |
| green_b | 0.681, 0.074, 0.080 | 1.4 | -0.2 | +16.8 | 0.4 | 2.5 | 62 (+2.0) | 82 | sí |
| blue_small | 0.667, -0.258, 0.099 | 0.6 | -0.7 | -29.0 | 0.3 | 80.8 | 51 (+1.5) | 71 | sí |
| yellow | 0.840, -0.019, 0.050 | 1.3 | +0.4 | +56.8 | 0.5 | 12.1 | 53 (+2.9) | 73 | sí |

- El error de posición es de 0,6 a 3,6 mm y el de yaw no pasa de 0,5°.
- El yaw calculado en píxeles llega a 90° de error (`green_a`) y 81° (`blue_small`).
- El ancho sale siempre de 1 a 3 mm de más. Los píxeles del contorno cubren media caja y medio fondo, y se cuentan enteros. Para la pinza es un sesgo seguro (abre un poco más).
- `blue_big` tiene el peor error de altura (-2,9 mm). Es la cara más grande y la más afectada por la profundidad constante por cara del simulador.

**Con y sin ruido, por caja** (mismo método, media de |error| en 20 repeticiones con semillas fijas). El ruido simulado es gaussiano con σ = 10 mm a 1 m (crece con z²), más píxeles mezclados en los bordes y un 3 % de huecos.

| caja | limpia xy (mm) | limpia z (mm) | limpia yaw (°) | limpia ancho (mm) | ruido xy (mm) | ruido z (mm) | ruido yaw (°) | ruido ancho (mm) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| red | 1.7 | 1.6 | 0.15 | 1.7 | 1.3 | 1.1 | 0.15 | 1.7 |
| orange | 1.7 | 1.0 | 0.16 | 1.3 | 1.4 | 0.5 | 0.16 | 1.2 |
| green_a | 2.2 | 0.3 | 0.00 | 1.9 | 2.0 | 0.3 | 0.00 | 1.8 |
| green_b | 1.4 | 0.2 | 0.42 | 2.0 | 1.3 | 0.2 | 0.38 | 2.6 |
| blue_big | 3.6 | 2.9 | 0.16 | 2.2 | 3.2 | 2.5 | 0.16 | 2.1 |
| blue_small | 0.6 | 0.7 | 0.30 | 1.5 | 0.5 | 0.2 | 0.30 | 1.4 |
| yellow | 1.3 | 0.4 | 0.49 | 2.9 | 1.4 | 0.5 | 0.49 | 2.9 |

Con ruido el resultado casi no cambia, e incluso mejora un poco la altura, porque el ruido rompe el sesgo de la profundidad constante por cara y la mediana lo promedia. Las 7 cajas se detectan en las 20 repeticiones.

### Ruido: media frente a mediana y erosión

![Ruido de profundidad](img/07_ruido_profundidad.png)

A la derecha, las alturas de la cara superior de `red` sin erosionar. Con ruido aparece una cola hacia abajo, que son los píxeles del borde que mezclan la caja con la mesa del fondo ("flying pixels"). La media se va hacia esa cola. La mediana casi no se mueve.

![Media vs mediana](img/08_media_vs_mediana.png)

Media de |error| sobre las 7 cajas y 20 repeticiones, método rayos + plano:

| profundidad | estadístico | erosión | xy (mm) | z (mm) | yaw (°) | ancho (mm) |
| --- | --- | --- | --- | --- | --- | --- |
| gauss | media | 0 px | 1.5 | 0.7 | 0.23 | 2.0 |
| gauss | mediana | 0 px | 1.6 | 0.8 | 0.23 | 2.0 |
| gauss + bordes + huecos | media | 0 px | 3.2 | 2.2 | 0.23 | 2.2 |
| gauss + bordes + huecos | mediana | 0 px | 2.7 | 1.8 | 0.23 | 2.1 |
| gauss + bordes + huecos | media | 2 px | 1.5 | 0.7 | 0.23 | 2.0 |
| gauss + bordes + huecos | mediana | 2 px | 1.6 | 0.7 | 0.23 | 2.0 |

Lo que enseña la tabla:

- Con ruido gaussiano puro la media es igual o algo mejor que la mediana. Es lo esperado, porque la media es el estimador óptimo para ruido gaussiano.
- Con píxeles mezclados (outliers) la mediana gana: 1,8 mm frente a 2,2 mm de altura sin erosionar.
- **Erosionar 2 px gana a las dos.** Quita los píxeles mezclados antes de calcular nada, y entonces media y mediana dan lo mismo. La mediana sigue siendo un seguro barato por si la erosión no basta.
- Un error de altura se convierte en error de posición. Si la altura está mal, el rayo corta el plano en otro sitio. Por eso xy empeora de 1,6 a 3,2 mm cuando la altura empeora.
- La erosión solo se usa para la **estadística de profundidad**. La forma (yaw y ancho) usa la máscara entera. Si se erosionara también la forma, el ancho saldría 2 px más corto por cada lado.

**El método "crudo"** (minAreaRect sobre el x, y de los puntos 3D, sin el plano) da 72° de error medio de yaw sin ruido y 15° con ruido y erosión 2. Con este simulador falla porque la cara superior le llega como un plano inclinado, y la huella proyectada en la mesa queda aplastada en la dirección x. Con una cámara real no fallaría tanto, pero heredaría todo el ruido de profundidad en la forma. El plano evita las dos cosas.

![Vista cenital con ruido](img/09_cenital_con_ruido.png)

### Captura de la ejecución en ROS 2

Imagen `/grasp/debug_image` guardada con un script rclpy y `cv_bridge` mientras corría `ros2 launch bootcamp_p04_grasp grasp.launch.py`:

![Captura de la ejecución en ROS 2](img/10_captura_ros2_debug.png)

Lo que publicó `/grasp/poses` en esa ejecución (`frame_id: base_link`, 6 poses porque `blue_big` no cabe). Son los mismos números que el script offline, porque el nodo usa la misma lógica:

```
0.422 -0.021 0.039 yaw -14.5
0.402  0.170 0.058 yaw +20.2
0.662  0.150 0.080 yaw  +0.0
0.681  0.074 0.080 yaw +16.8
0.667 -0.258 0.099 yaw -29.0
0.840 -0.019 0.050 yaw +56.8
```

`/grasp/poses` salía a 8,8 Hz (la cámara simulada publica a 15 Hz, el detector en Python es el cuello de botella). `/grasp/markers` llevaba 22 marcadores: un DELETEALL y flecha, barra y texto por cada una de las 7 cajas.

## Cómo ejecutarlo

**Sin ROS** (desde la raíz del repo):

```bash
export PYTHONNOUSERSITE=1
python3 projects/04_punto_de_agarre_rgbd/solve_offline.py      # tablas por pantalla y figuras en img/ (1 min)
python3 projects/04_punto_de_agarre_rgbd/test_grasp.py         # 13 tests
```

**Con ROS 2:**

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
cd pipeline_ws
colcon build --symlink-install --packages-up-to bootcamp_p04_grasp
source install/setup.bash
ros2 launch bootcamp_p04_grasp grasp.launch.py
```

En otra terminal (con el mismo `source`):

```bash
ros2 run rqt_image_view rqt_image_view /grasp/debug_image   # la imagen de arriba
ros2 topic echo /grasp/poses --once                         # 6 poses en base_link
ros2 topic hz /grasp/poses                                  # unos 9 Hz
ros2 param set /grasp_detector erode_px 0                   # cambiar parámetros en vivo
rviz2                                                       # Fixed Frame base_link, añadir PoseArray /grasp/poses y MarkerArray /grasp/markers
```

Qué deberías ver. En el log `7 boxes, 6 graspable` cada 5 s. En la imagen, 7 cajas con su número, flecha roja y dedos verdes, y la azul grande con contorno rojo y "NO CABE" en la leyenda.

## Variantes que te pueden pedir

| Variante | Qué cambiarías |
| --- | --- |
| La cámara va en la muñeca del brazo y se mueve | Pedir la TF en el stamp de la imagen (`lookup_transform(target, frame, Time.from_msg(stamp), timeout)`) en lugar de la última. Si la TF llega tarde, usar `tf2_ros.MessageFilter`. |
| Cajas de cualquier color, o cartón marrón | Quitar la máscara de color. Restar el plano de la mesa (RANSAC sobre la nube) y agrupar los puntos que quedan por encima (componentes conexas en la imagen de altura o DBSCAN). La cara superior pasa a ser "puntos con normal vertical". |
| Cajas apiladas | La altura deja de ser la de una caja. Segmentar por niveles de altura (histograma de z) y coger primero la de arriba. La apertura sale del lado corto de la caja de arriba. |
| Publicar también el ancho para el planificador | Un mensaje propio (`GraspArray` con pose, apertura y etiqueta) en un paquete de interfaces, o `vision_msgs/Detection3DArray` que ya trae tamaño. |
| Orden de recogida | Ordenar por distancia a la base (ya sale así), o por altura (primero las altas para no chocar), o usar `greedy_route()` de los snippets. |
| Cámara mirando en vertical (mesa vista desde arriba) | Todo sigue valiendo. En ese caso el yaw en píxeles coincidiría con el real salvo un signo, pero el método en metros no necesita cambiar. |

## Errores típicos en este problema

| Síntoma | Causa | Solución |
| --- | --- | --- |
| Las cajas salen a 1000 veces la distancia, o a 1 mm | 16UC1 está en mm y 32FC1 en m | Convertir siempre en un sitio (`depth_to_meters`) mirando `dtype` |
| La altura sale más baja de lo real | Se promedian ceros (sin dato) o píxeles del borde mezclados con la mesa | Ceros a NaN, erosionar la máscara, mediana |
| El yaw sale girado 90° en algunas cajas | `minAreaRect` en píxeles con cámara inclinada | Llevar la máscara a metros en el plano de la mesa y medir allí |
| El yaw salta entre +89° y -89° de un frame a otro | Un eje no tiene sentido, 90° y -90° son el mismo agarre | Plegar a (-90°, 90°] y comparar errores módulo 180° |
| Dos cajas pegadas del mismo color salen como una muy grande | Solo hay máscara de color | Saltos de profundidad y transformada de distancia + watershed |
| Watershed deja trozos de la caja sin asignar | Semilla de fondo pegada a la región, que inunda primero las zonas planas | Sin semilla de fondo y recortar el resultado con la máscara |
| Las poses salen bien en el frame óptico pero mal en `base_link` | Cambio de ejes óptico/`camera_link` hecho a mano o al revés | Usar la TF publicada (`camera_link → camera_optical_frame`) |
| El callback no se llama nunca | Stamps muy distintos o QoS incompatible | Subir `slop`, `ros2 topic hz` de los tres, QoS de sensores |
| El centro sale desplazado hacia la cámara | Media de puntos por píxel: lo cercano tiene más píxeles por cm² | Centro geométrico del rectángulo en metros |

## Preguntas que te pueden hacer

1. **¿Por qué la mediana y no la media?** La mediana ignora hasta casi la mitad de valores extremos. En profundidad hay outliers seguros (bordes mezclados, reflejos, huecos). Con ruido gaussiano puro la media es algo mejor, por eso aquí se combina con erosión.
2. **¿Por qué erosionar la máscara?** En el borde cada píxel del sensor ve parte de caja y parte de fondo, y su profundidad es una mezcla que no pertenece a ninguno. Erosionar 2 px los quita antes de calcular la altura.
3. **¿Por qué no medir el yaw en la imagen?** Por la perspectiva. Con la cámara inclinada las longitudes se comprimen según la distancia y los ángulos cambian. Aquí el yaw en píxeles llega a 90° de error y en metros no pasa de 0,5°.
4. **¿Para qué sirve el plano z = altura?** La cara superior es horizontal. Con un solo número robusto (la altura) y los rayos de los píxeles, que no tienen ruido, se reconstruye la huella exacta. La profundidad ruidosa solo interviene en ese número.
5. **¿Cómo sincronizas color y profundidad?** `message_filters.ApproximateTimeSynchronizer` con los tres topics y un `slop` de 50 ms. Exact solo sirve si los tres salen con el mismo stamp exacto.
6. **¿Cómo separas dos cajas pegadas?** Si tienen distinta altura, por el salto de profundidad. Si son iguales, la transformada de distancia da un núcleo por caja y watershed reparte los píxeles a partir de esos núcleos.
7. **¿Qué orientación publicas y por qué?** Solo yaw, como cuaternión `(0, 0, sin(yaw/2), cos(yaw/2))`. El agarre es vertical, así que roll y pitch los fija el brazo. El yaw es el del lado largo para que los dedos cierren sobre el corto.
8. **¿Cómo sabes que funciona?** Contra la verdad del simulador, con el error medio por caja en mm y grados, con y sin ruido, con 20 semillas fijas. Y con tests que fallan si cualquier caja se sale de 5 mm, 5 mm, 2° y 5 mm.

## Archivos

| Archivo | Qué hace |
| --- | --- |
| [`solve_offline.py`](solve_offline.py) | Todo el proyecto sin ROS: render, detección, evaluación con y sin ruido, tablas y figuras |
| [`test_grasp.py`](test_grasp.py) | 13 tests: geometría (TF y matriz, retroproyección, rayos), ángulos, watershed y pipeline completo con y sin ruido |
| [`img/`](img) | Figuras generadas y captura de ROS 2 |
| [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/bootcamp_p04_grasp/logic.py) | Lógica pura: unidades, nube en `base_link`, segmentación, watershed, agarre, dibujo |
| [`grasp_detector.py`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/bootcamp_p04_grasp/grasp_detector.py) | Nodo ROS 2: sincroniza RGB-D, pide la TF, publica poses, marcadores e imagen |
| [`grasp.launch.py`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/launch/grasp.launch.py) | Simulador con el mundo de cajas y el detector |
| [`params.yaml`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/config/params.yaml) | Parámetros del detector (pinza, erosión, estadístico, umbrales) |
| [`grasp_boxes.yaml`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/worlds/grasp_boxes.yaml) | Mundo: cámara inclinada y 7 cajas, dos parejas pegadas |
| [`package.xml`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/package.xml), [`setup.py`](../../pipeline_ws/src/projects/bootcamp_p04_grasp/setup.py) | Paquete ament_python `bootcamp_p04_grasp` (depende de `bootcamp_pipeline` para reutilizar `vision.py`, `control.py` y `algo.py`) |
