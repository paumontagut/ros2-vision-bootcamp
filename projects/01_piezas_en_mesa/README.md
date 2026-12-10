[← Índice de proyectos](../README.md) · [Siguiente: 02 Docking con ArUco →](../02_docking_aruco/)

# 01 · Piezas de colores sobre una mesa con cámara cenital

> Localizar piezas de colores en una mesa vista desde arriba, dar su posición en metros respecto al robot y decidir en qué orden recogerlas. Aprendes las dos formas de pasar de píxel a metros (homografía y pinhole), a medir su error de verdad y a corregir el paralaje por la altura de la pieza.

![Imagen de debug con el orden de recogida y la ruta en la vista cenital](img/00_resultado.png)

## El enunciado

> Una cámara fija a 1 m de altura mira la mesa de trabajo desde arriba. Sobre la mesa hay piezas de colores (rojo, verde, azul, amarillo, naranja) de 4 cm de alto, algunas juntas y alguna cortada por el borde de la imagen. En las esquinas de la mesa hay 4 marcas negras con posición conocida.
>
> **Entradas**: `/camera/image_raw`, `/camera/camera_info` y el árbol TF del robot.
>
> **Salidas**: `geometry_msgs/PoseArray` en `base_link` con las piezas en orden de recogida, un `MarkerArray` para RViz y una imagen de debug.
>
> **Criterio de éxito**: error de posición menor de 5 mm por pieza, ninguna pieza inventada ni duplicada, piezas cortadas por el borde descartadas, orden de recogida configurable.

## Qué practica

- Segmentación por color en HSV, contornos y momentos, ver [03 Segmentar por color](../../docs/03_vision.md#segmentar-por-color-hsv) y `color_mask()` de [`vision_utils.py`](../../snippets/vision_utils.py).
- De píxel a mundo con homografía y con el modelo pinhole, ver [03 De píxel a mundo](../../docs/03_vision.md#de-píxel-a-mundo) y `plane_homography()`.
- Frames de cámara y TF2 (`base_link` y `camera_optical_frame`), ver [02 TF2](../../docs/02_ros2.md#tf2).
- Orden de recogida con `nearest_first()` y `greedy_route()` de [`algo_utils.py`](../../snippets/algo_utils.py), ver [04 Elegir qué objeto coger primero](../../docs/04_algoritmos.md#elegir-qué-objeto-coger-primero).
- QoS de sensores, imagen de debug y `MarkerArray`, ver [02 QoS](../../docs/02_ros2.md#qos).

El paquete no copia esas funciones. Las importa de `bootcamp_pipeline.vision` y `bootcamp_pipeline.algo`, que son copias idénticas de `snippets/` comprobadas por un test.

## Cómo pensarlo en los primeros 10 minutos

1. **Separa el problema en tres piezas independientes.** Detectar (píxeles), convertir a metros (geometría) y ordenar (algoritmo). Cada una se prueba por separado y con una imagen guardada, sin ROS.
2. **Decide qué punto de la pieza vas a medir.** Desde arriba se ve la cara superior, que está a 4 cm del suelo, y también un trozo de los lados. Si mides el centro del blob y lo proyectas al suelo, te equivocas. Esto es lo que más error mete, más que el método.
3. **Elige el método de píxel a metros según lo que te den.** ¿Hay marcas en la mesa? Homografía. ¿Hay `CameraInfo` y TF fiables? Pinhole. Si tienes las dos cosas, haz las dos y compáralas, que es lo que hace este proyecto.
4. **Preguntas para el evaluador.** ¿Qué altura tienen las piezas? ¿La cámara se puede mover (en un brazo) o está fija? ¿Hay marcas o un ArUco en la mesa? ¿Qué es "orden de recogida", una ruta de la pinza o una ida y vuelta a una caja cada vez? ¿Qué hago con una pieza cortada por el borde?
5. **Lo primero que funciona.** Máscara de un color, centroide, homografía con las 4 marcas, publicar un `PoseArray`. Eso son 20 líneas. Luego añades la corrección de altura, las piezas juntas, el orden y la imagen de debug.

## Arquitectura

```mermaid
flowchart LR
  sim["sim_world"] -->|"/camera/image_raw (Image)"| loc["pieces_locator"]
  sim -->|"/camera/camera_info (CameraInfo)"| loc
  sim -->|"TF base_link a camera_optical_frame"| loc
  loc -->|"/pieces/poses (PoseArray)"| robot["planificador o brazo"]
  loc -->|"/pieces/markers (MarkerArray)"| rviz["RViz"]
  loc -->|"/pieces/debug_image (Image)"| rqt["rqt_image_view"]
```

| Topic | Tipo | Quién publica | Contenido |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` (bgr8) | `sim_world` | Imagen cenital 640x480 |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | `sim_world` | `K` con fx = fy = 550 |
| `/tf_static` | `tf2_msgs/TFMessage` | `sim_world` | `base_link` a `camera_link` a `camera_optical_frame` |
| `/pieces/poses` | `geometry_msgs/PoseArray` | `pieces_locator` | Piezas en `base_link`, ya ordenadas, z = mitad de la pieza, yaw del lado largo |
| `/pieces/markers` | `visualization_msgs/MarkerArray` | `pieces_locator` | Esfera del color de la pieza y número de orden encima |
| `/pieces/debug_image` | `sensor_msgs/Image` | `pieces_locator` | Contornos, número de orden, (x, y) en cm, piezas parciales en gris |

Toda la lógica está en [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p01_piezas/bootcamp_p01_piezas/logic.py), sin ROS. El nodo solo convierte mensajes y llama a `run_pipeline()`. El script offline y los tests usan exactamente las mismas funciones.

## La solución paso a paso

### 1. Detectar las piezas

Para cada color se hace una máscara HSV (`color_mask`, que ya limpia con apertura y cierre). Después, para cada blob, tres cosas que un detector de ejemplo no hace.

**Recortar.** Todas las operaciones se hacen en un recorte alrededor del blob. Con la imagen entera el pipeline tardaba 98 ms por frame. Con recortes tarda unos 10 a 18 ms (según la carga de la máquina).

**Separar piezas juntas.** Dos piezas azules que se tocan dan un solo blob. La transformada de distancia (`cv2.distanceTransform`) da a cada píxel su distancia al fondo. El centro de cada pieza es un "pico". Si por encima del 70 % del máximo hay dos zonas separadas, hay dos piezas, y cada píxel del blob se asigna al pico más cercano.

```python
dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
peaks = (dist >= peak_ratio * dist.max()).astype(np.uint8)
n, labels = cv2.connectedComponents(peaks)
if n <= 2:                     # background + one peak: nothing to split
    return [mask]
d_to_peak = np.stack([cv2.distanceTransform((labels != k).astype(np.uint8), cv2.DIST_L2, 5)
                      for k in range(1, n)])
owner = np.argmin(d_to_peak, axis=0)
```

El clásico es `cv2.watershed`, pero la versión de OpenCV inunda según diferencias de color de la imagen y con dos piezas del mismo color dejaba casi todo el blob en una sola. La partición por cercanía al pico da el mismo resultado que un watershed sobre la distancia cuando las piezas son convexas.

**Quedarse con la cara superior.** Desde arriba, una pieza que no está justo debajo de la cámara enseña también uno o dos lados. Los lados reciben menos luz. `top_face_mask` se queda con los píxeles con brillo (V de HSV) por encima del 85 % del percentil 95 del blob. Si eso deja menos del 30 % del blob (pieza justo bajo la cámara o luz plana), usa el blob entero.

**Marcar las parciales.** Si el blob toca el borde de la imagen, su centroide está mal. Se marca como parcial (lista `result.partial`), se dibuja en gris y nunca entra en la lista de recogida.

![Máscaras, piezas juntas y cara superior](img/01_deteccion.png)

![Las dos piezas azules separadas](img/02_separar_juntas.png)

### 2. Método A, homografía con 4 marcas

Una homografía es una matriz 3x3 que lleva puntos de un plano a otro plano. Con 4 pares (píxel, metros) de puntos del plano de la mesa queda determinada. Las marcas son cuadrados negros planos en las esquinas de la mesa, en posiciones conocidas de `base_link` (parámetro `marks_world`, en el orden TL, TR, BR, BL de la imagen).

```python
marks = detect_marks(bgr)                                   # 4 dark squares, sorted TL TR BR BL
H = plane_homography(marks, marks_world)                    # cv2.findHomography
xy = cv2.perspectiveTransform(np.array([[[u, v]]]), H)[0, 0]
```

`detect_marks` devuelve `None` si no encuentra exactamente 4 cuadrados. Nunca adivina. Como tarda 0,2 ms, el nodo recalcula la homografía en cada frame (parámetro `recalibrate`), así que si alguien golpea la cámara se recalibra sola.

![Las 4 marcas y la imagen rectificada](img/03_homografia.png)

### 3. Método B, pinhole + CameraInfo + TF

El modelo pinhole dice que el píxel (u, v) es un rayo que sale del centro óptico en la dirección `K⁻¹ [u, v, 1]` (en el frame óptico). Con TF lo pasamos a `base_link` y lo cortamos con el plano horizontal z = h.

```python
ray = R @ (K_inv @ np.array([u, v, 1.0]))     # R, t: camera_optical_frame in base_link (TF)
s = (h - t[2]) / ray[2]                        # how far along the ray we hit z = h
xy = (t + s * ray)[:2]
```

`R` y `t` salen de `lookup_transform("base_link", "camera_optical_frame", Time())` y `quat_to_matrix`. No hay ningún cambio de ejes a mano. Lo hace TF.

### 4. El paralaje y cómo corregirlo

El centroide de la cara superior está a h = 4 cm del suelo. Si proyectas ese píxel al plano z = 0, el rayo sigue bajando y corta el suelo más lejos del eje de la cámara de lo que está la pieza. Por triángulos semejantes el error es

```
error = d · h / (H − h)        d = distancia horizontal de la pieza al nadir de la cámara
                               H = altura de la cámara (1 m),  h = altura del punto medido (4 cm)
```

El nadir es el punto de la mesa justo debajo de la cámara. A 0,45 m del nadir el error es de casi 2 cm, demasiado para una pinza.

La corrección depende del método.

- **Pinhole**: intersecta con z = h en vez de z = 0. Es cambiar un número.
- **Homografía**: la homografía solo vale para el plano de las marcas. El punto real está en el segmento entre el centro de la cámara C y el punto que da la homografía, a la fracción (C_z − h) / C_z. C se calcula con `solvePnP` usando las mismas 4 marcas y `K` (`camera_center_from_marks`). Sale `(0.400, 0.000, 1.000)` m, que es exactamente la verdad.

```python
p = cv2.perspectiveTransform(np.array([[[u, v]]]), H)[0, 0]   # hit on the table plane
s = (C[2] - h) / (C[2] - plane_z)
xy = C[:2] + (p - C[:2]) * s
```

En la figura, las flechas van de la posición real a la estimada sin corregir (multiplicadas por 5). Todas apuntan hacia fuera desde el nadir y crecen con la distancia, como dice la fórmula. Los puntos medidos caen sobre la recta teórica.

![Paralaje medido y teórico](img/04_paralaje.png)

Ojo con un detalle. `solvePnP` con `SOLVEPNP_IPPE` en OpenCV 4.5.4 devolvía una pose falsa en esta configuración (cámara perpendicular y 4 marcas en rectángulo simétrico). `SOLVEPNP_ITERATIVE` da la correcta. Por eso un test comprueba el centro de cámara.

### 5. Orden de recogida

Con las posiciones en metros, el orden es un problema aparte.

- `nearest`: ordena por distancia al origen. Tiene sentido si la pinza vuelve a casa después de cada pieza.
- `greedy`: desde la última pieza recogida, la más cercana que quede (vecino más cercano). Rápido y razonable.
- `color`: por prioridad de color y, dentro de cada color, ruta voraz.
- `greedy_2opt`: la voraz mejorada con 2-opt, que invierte tramos de la ruta mientras se acorte.

La métrica es la longitud del camino abierto desde `start` (el origen de `base_link`) pasando por todas las piezas.

![Rutas de los cuatro criterios](img/07_orden_recogida.png)

## Resultados

Todos los números salen de `solve_offline.py` (10 piezas válidas, 1 parcial descartada, imagen sin ruido salvo donde se indica).

**Error de posición contra la verdad del simulador** (distancia xy en mm).

| Método | Punto medido | Corrección de altura | Error medio (mm) | Error máximo (mm) |
| --- | --- | --- | --- | --- |
| Homografía | cara superior | no | 12,03 | 19,43 |
| Homografía | cara superior | sí | **0,36** | **0,84** |
| Homografía | blob entero | no | 6,76 | 10,14 |
| Homografía | blob entero | sí | 5,33 | 9,41 |
| Pinhole | cara superior | no | 12,03 | 19,43 |
| Pinhole | cara superior | sí | **0,36** | **0,84** |
| Pinhole | blob entero | no | 6,76 | 10,13 |
| Pinhole | blob entero | sí | 5,33 | 9,41 |

![Error por configuración](img/05_errores.png)

Cómo leer la tabla.

- Con una calibración perfecta los dos métodos dan lo mismo. Es lógico, describen la misma geometría.
- Lo que manda es **qué punto mides y a qué altura lo pones**. Cara superior + corrección baja el error de 12 mm a 0,4 mm.
- El blob entero mezcla la cara superior (a 4 cm) con los lados (de 0 a 4 cm). Su centroide está "a media altura", así que ni z = 0 ni z = 4 cm lo corrigen bien. Por eso se refina la cara superior.

**Robustez, o cuándo falla cada método.**

| Situación | Método | Error medio (mm) | Error máximo (mm) |
| --- | --- | --- | --- |
| TF con la altura de cámara mal (+1 cm) | pinhole | 2,84 | 4,53 |
| TF con la altura de cámara mal (+1 cm) | homografía | 0,36 | 0,84 |
| Cámara golpeada 0,5° después de calibrar | pinhole (TF antiguo) | 8,81 | 9,51 |
| Cámara golpeada 0,5° después de calibrar | homografía guardada | 8,81 | 9,52 |
| Cámara golpeada 0,5° después de calibrar | homografía recalculada en cada frame | 0,81 | 1,38 |
| Ruido de imagen σ = 8 | pinhole | 0,36 | 0,84 |
| Ruido de imagen σ = 8 | homografía recalculada | 0,37 | 0,84 |

**Separación de las marcas** (ruido de 0,5 px en las 4 marcas, 400 repeticiones).

| Lado del cuadrado de referencia | Error medio (mm) | Percentil 95 (mm) |
| --- | --- | --- |
| 0,05 m | 98,85 | 248,04 |
| 0,10 m (las esquinas de un ArUco de 10 cm) | 14,56 | 44,90 |
| 0,20 m | 4,18 | 12,74 |
| 0,40 m | 1,33 | 3,09 |
| 0,70 m (marcas en las esquinas de la mesa) | 0,90 | 1,80 |

![Robustez de los dos métodos](img/06_robustez.png)

**Cuándo usar cada uno.**

- **Homografía** si la cámara está fija sobre un plano y puedes poner marcas. No necesita `K` ni TF para z = 0. Si las marcas se ven siempre, se recalibra sola en cada frame. Falla si las marcas están juntas (extrapola), si la cámara se mueve y no las ve, o si las piezas están a otra altura y no conoces el centro de la cámara.
- **Pinhole** si la cámara se mueve (en un brazo, en un robot) o si hay piezas a varias alturas, porque solo cambias h. Necesita `K` bien calibrada y una TF exacta. Un centímetro mal en la URDF son 3 a 5 mm de error en la mesa, y medio grado de inclinación son casi 9 mm.

**Orden de recogida** (mismas 10 piezas, salida desde el origen de `base_link`).

| Criterio | Distancia total (m) |
| --- | --- |
| `nearest` (más cercana primero) | 4,176 |
| `greedy` (ruta voraz) | 3,061 |
| `color` (rojo, verde, azul, amarillo, naranja) | 3,736 |
| `greedy_2opt` | 2,945 |
| Ida y vuelta al origen tras cada pieza (cualquier orden) | 9,996 |

La última fila es la pregunta trampa. Si la pinza deja cada pieza en una caja fija, la distancia total es la suma de idas y vueltas y **no depende del orden**. El orden solo importa si se recogen varias piezas seguidas (ventosa múltiple, bandeja, robot móvil).

**Tiempo.** `run_pipeline` tarda entre 10 y 18 ms por frame según la carga de la máquina (5 colores, 640x480). `detect_marks` tarda 0,2 a 0,4 ms. En ROS el nodo publica a unos 10 Hz, limitado por el render del simulador.

**Captura de la ejecución en ROS 2** (`/pieces/debug_image` del nodo y `/sim/top_view`). Las posiciones publicadas en `/pieces/poses` coinciden con las de la versión offline.

![Captura de la ejecución en ROS 2](img/08_captura_ros.png)

## Cómo calibrar la homografía en la vida real

1. **Pon las marcas lo más separadas posible**, en las esquinas de la zona de trabajo. La tabla de arriba lo demuestra, con 0,5 px de ruido un cuadrado de 10 cm da 45 mm de error (p95) y uno de 70 cm da 1,8 mm.
2. **Usa marcas que se detecten sin ambigüedad.** Cuadrados negros mate sobre fondo claro, o 4 ArUco pequeños (uno por esquina) que además dan su id, así el orden TL, TR, BR, BL no depende de la geometría. Un único ArUco grande en el centro es cómodo pero extrapola mal hacia los bordes.
3. **Mide las posiciones en el frame del robot**, no en el de la mesa. Lleva la punta de la pinza a cada marca y lee la posición con TF, o mide con cinta desde una referencia de `base_link`. Un error de 2 mm en una marca es un error en todas las piezas.
4. **Pon las marcas a la altura del plano que te interesa** o, si no, corrige la altura como en este proyecto. Unas marcas pegadas a la mesa valen para z = 0.
5. **Quita la distorsión antes** (`cv2.undistortPoints` con `CameraInfo.d`) si la lente tiene distorsión. La homografía es lineal y no la absorbe.
6. **Comprueba con una pieza conocida.** Ponla en dos o tres sitios medidos y mira el error. Si crece hacia los bordes, revisa la separación de las marcas o la distorsión.
7. **Recalcula en cada frame si las marcas se ven siempre.** Cuesta menos de 1 ms y te protege de golpes a la cámara.

## Cómo ejecutarlo

Sin ROS (genera todas las figuras de `img/` y escribe las tablas en la terminal).

```bash
export PYTHONNOUSERSITE=1                       # ignora el NumPy 2 de ~/.local
python3 projects/01_piezas_en_mesa/solve_offline.py
python3 projects/01_piezas_en_mesa/test_piezas.py     # 14 tests
```

Con ROS 2 Humble.

```bash
export PYTHONNOUSERSITE=1                       # antes del source, en cada terminal
cd pipeline_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to bootcamp_p01_piezas
source install/setup.bash

ros2 launch bootcamp_p01_piezas pieces.launch.py                                  # homografía y ruta voraz (por defecto)
ros2 launch bootcamp_p01_piezas pieces.launch.py method:=pinhole order:=color
ros2 launch bootcamp_p01_piezas pieces.launch.py height_correction:=false noise:=8.0
```

En otra terminal (desde `pipeline_ws`, con el `export` y los dos `source` de arriba).

```bash
ros2 topic echo /pieces/poses --once            # 10 poses en base_link, la primera hacia (0.25, 0.15)
ros2 topic hz /pieces/poses                     # unos 10 Hz
ros2 run rqt_image_view rqt_image_view /pieces/debug_image
rviz2                                           # Fixed Frame base_link, Add > By topic > /pieces/markers y /pieces/poses
```

Deberías ver 10 piezas numeradas del 1 al 10 con su posición en cm, la verde del borde izquierdo en gris con la etiqueta `parcial`, y en RViz una esfera por pieza con su número encima. Con `height_correction:=false` los números de la imagen de debug se van hasta 2 cm hacia fuera.

## Variantes que te pueden pedir

| Variante | Qué cambias |
| --- | --- |
| Piezas de alturas distintas | Pasa la altura por color (un dict) y llama a `to_base(u, v, h)` con la de cada pieza. Con pinhole es directo. Con homografía necesitas `camera_center` |
| Cámara en el brazo (eye in hand) | Usa `method:=pinhole`. La TF cambia cada frame, el nodo ya la busca en cada imagen. Pide la TF con el stamp de la imagen en vez de `Time()` |
| Cámara con profundidad | Sustituye la altura conocida por la mediana de profundidad de la cara superior (`median_depth`) y `pixel_to_3d`. Sirve si las piezas están apiladas |
| Recoger también la orientación | Ya se publica el yaw del lado largo con `minAreaRect`. Para piezas cuadradas hay ambigüedad de 90°, elige el yaw más cercano a la pinza actual |
| Piezas que entran por una cinta | Añade un tracker (`CentroidTracker`) y ordena por el tiempo que les queda para salir del campo de visión |
| Formas además de colores | Clasifica cada blob con `shape_name()` y añade la forma a la prioridad del orden |

## Errores típicos en este problema

| Síntoma | Causa | Solución |
| --- | --- | --- |
| Error que crece hacia los bordes de la imagen y apunta hacia fuera | Paralaje, mides la cara superior y proyectas al suelo | Proyecta a z = altura de la pieza y mide la cara superior, no el blob |
| Error que crece hacia los bordes con las marcas bien | Marcas demasiado juntas o lente con distorsión | Separa las marcas, `undistortPoints` antes de la homografía |
| Las coordenadas salen con x e y cambiadas o con signo raro | El orden de `marks_world` no coincide con el orden de las marcas detectadas | Ordena las marcas (TL, TR, BR, BL) y escribe `marks_world` en ese mismo orden |
| Dos piezas juntas salen como una en medio de las dos | Un solo blob | `split_touching` con la transformada de distancia, o avisa si el área es el doble de lo esperado |
| Una pieza en el borde sale desplazada | Centroide de una pieza cortada | Descarta los blobs que tocan el borde (`partial`) |
| Pinhole con error constante de varios mm | `K` o TF mal (altura o inclinación de la cámara en la URDF) | Verifica con un punto conocido, o usa la homografía con marcas |
| Pose girada 90° o cámara "mirando hacia arriba" | Cambio de ejes de óptico a robot hecho a mano | Usa la TF a `camera_optical_frame`, nunca a `camera_link`, para el rayo |
| El rojo desaparece a ratos | El rojo está en los dos extremos del tono H | Dos rangos HSV, como en `HSV_RANGES` |

## Preguntas que te pueden hacer

**¿Por qué con una homografía basta con 4 puntos?** Tiene 8 grados de libertad (9 números menos la escala). Cada par de puntos da 2 ecuaciones. Con más puntos se resuelve por mínimos cuadrados o con RANSAC y es más robusta.

**¿Qué pasa si la pieza tiene altura?** La homografía y el pinhole a z = 0 sitúan la cara superior más lejos del nadir de lo que está. El error es d · h / (H − h). Aquí son hasta 19 mm. Se corrige proyectando al plano z = h.

**¿Homografía o pinhole?** Con cámara fija y marcas, homografía, porque no depende de la calibración extrínseca y se puede recalibrar en cada frame. Con cámara móvil o alturas variables, pinhole con TF. Si tienes las dos, una comprueba a la otra.

**¿Cómo sabes que tu error es de 0,4 mm?** Porque lo mido contra la verdad del simulador con 10 piezas, no lo supongo. En la realidad haría lo mismo con piezas puestas en posiciones medidas.

**¿Por qué no recoges la pieza cortada por el borde?** Su centroide es el de la parte visible, no el de la pieza. Mejor descartarla y volver a mirar después de mover algo que mandar la pinza a un sitio falso.

**¿Por qué el vecino más cercano y no el óptimo?** Con n piezas hay n! órdenes. Con 10 ya son 3,6 millones. El voraz es O(n²) y aquí queda a un 4 % del resultado con 2-opt (3,061 m frente a 2,945 m).

**¿El orden ahorra algo si dejas cada pieza en una caja?** No. Con un punto de entrega fijo la distancia total es la suma de idas y vueltas y es igual para cualquier orden (9,996 m aquí). Entonces ordenas por otros motivos, como prioridad, riesgo de choque o qué pieza tapa a otra.

**¿Cómo separas dos piezas del mismo color que se tocan?** Transformada de distancia, un pico por pieza, y cada píxel al pico más cercano. Si están alineadas lado con lado y no hay cuello, se puede usar el área esperada de una pieza para saber cuántas hay y repartir con k-means.

## Archivos

| Archivo | Qué hace |
| --- | --- |
| [`solve_offline.py`](solve_offline.py) | Ejecuta todo sin ROS, mide errores contra la verdad del simulador y genera las figuras de `img/` |
| [`test_piezas.py`](test_piezas.py) | 14 tests (escena completa, geometría, separación de piezas, orden) |
| [`img/`](img) | Figuras del README y captura de la ejecución en ROS 2 |
| [`logic.py`](../../pipeline_ws/src/projects/bootcamp_p01_piezas/bootcamp_p01_piezas/logic.py) | Lógica pura (detección, `HomographyLocator`, `PinholeLocator`, orden e imagen de debug) |
| [`pieces_locator.py`](../../pipeline_ws/src/projects/bootcamp_p01_piezas/bootcamp_p01_piezas/pieces_locator.py) | Nodo ROS 2 que convierte imagen + CameraInfo + TF en PoseArray, MarkerArray e imagen de debug |
| [`pieces.launch.py`](../../pipeline_ws/src/projects/bootcamp_p01_piezas/launch/pieces.launch.py) | Arranca el simulador con el mundo del proyecto y el nodo, con argumentos `method`, `order`, `height_correction`, `noise` |
| [`params.yaml`](../../pipeline_ws/src/projects/bootcamp_p01_piezas/config/params.yaml) | Parámetros del nodo (colores, área mínima, método, orden, marcas), también los lee el script offline |
| [`table_pieces.yaml`](../../pipeline_ws/src/projects/bootcamp_p01_piezas/worlds/table_pieces.yaml) | Mundo propio: 4 marcas, 11 piezas, dos azules juntas y una verde medio fuera de la imagen |
