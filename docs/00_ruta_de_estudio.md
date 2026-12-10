# Ruta de estudio · por dónde empezar

Este repo es grande a propósito. No hace falta leerlo entero. Sigue una de estas rutas según el tiempo que tengas, y usa el resto como consulta.

## Si tienes 90 minutos (la mañana de la prueba)

| Min | Qué | Dónde | Objetivo |
| --- | --- | --- | --- |
| 0 a 10 | El plan del día | [01_dia_de_la_prueba.md](01_dia_de_la_prueba.md) | Saber qué preguntar al llegar y cómo repartir el tiempo |
| 10 a 30 | Frames, transformaciones y cámara | [10_fundamentos.md](10_fundamentos.md), secciones 1, 2, 5 y 6 | Que "píxel → metros" y "pasar a base_link" no te asusten |
| 30 a 50 | El esqueleto de ROS 2 | [02_ros2.md](02_ros2.md): plantilla de nodo, QoS, cv_bridge, launch, TF2 | Poder escribir un nodo de memoria |
| 50 a 65 | Un proyecto completo | El [índice de proyectos](../projects/README.md), y de ahí el que más se parezca a lo que esperas | Ver el razonamiento de principio a fin |
| 65 a 80 | Errores típicos | [08_problemas_frecuentes.md](08_problemas_frecuentes.md) | Reconocerlos en segundos si te pasan |
| 80 a 90 | Autoevaluación | [abajo](#autoevaluación) | Detectar qué tienes flojo |

## Si tienes 30 minutos

1. [01_dia_de_la_prueba.md](01_dia_de_la_prueba.md), entero.
2. En [02_ros2.md](02_ros2.md): la plantilla de nodo, la QoS y la tabla de trampas de rclpy.
3. En [10_fundamentos.md](10_fundamentos.md): la sección 6 (los cuatro métodos de píxel a metros).
4. La tabla "Si te piden X, mira Y" del [README](../README.md).

## Si te bloqueas durante la prueba

1. Mira la tabla "Si te piden X, mira Y" del [README](../README.md) y abre el proyecto o el archivo que toque.
2. Si es un error, busca el mensaje exacto en [08_problemas_frecuentes.md](08_problemas_frecuentes.md).
3. Si necesitas una estructura (paquete, launch, servicio, acción), cópiala de [templates/](../templates/) o de [06_estructura_paquetes.md](06_estructura_paquetes.md).
4. Si necesitas una función (detectar color, PnP, homografía, A*, PID), está en [snippets/](../snippets/) con tests.

## Mapa del repo

```
docs/          guías: qué es cada cosa y por qué (empieza por aquí)
projects/      problemas resueltos de principio a fin, con resultados medidos e imágenes
snippets/      funciones sin ROS para copiar (visión, algoritmos, control), con tests
templates/     un archivo por patrón de ROS 2 (nodo, servicio, acción, TF, launch...), ejecutables
tools/         utilidades (ajustar HSV, guardar imágenes, sacar imágenes de un bag, comprobar enlaces)
pipeline_ws/   workspace de ROS 2: simulador, nodos de ejemplo, C++, interfaces y un paquete por proyecto
```

## Autoevaluación

Intenta responder antes de abrir la respuesta. Si fallas una, sigue el enlace.

### ROS 2

<details><summary>1. Te suscribes a la cámara, no da ningún error, pero el callback nunca se ejecuta. ¿Qué miras primero?</summary>

La QoS. La cámara publica best effort y tu suscriptor es reliable (el valor por defecto con `10`). Suscríbete con `qos_profile_sensor_data`. Lo compruebas con `ros2 topic info /camera/image_raw -v`. Ver [02_ros2.md, QoS](02_ros2.md#qos).
</details>

<details><summary>2. ¿Cuándo usas un topic, un servicio o una acción?</summary>

Topic para datos continuos sin respuesta (sensores, comandos de velocidad). Servicio para una petición corta con respuesta (resetear, capturar). Acción para una tarea larga con progreso y que se puede cancelar (navegar, mover un brazo).
</details>

<details><summary>3. Has añadido un nodo nuevo y `ros2 run` dice "No executable found". ¿Por qué?</summary>

Falta en `entry_points` de `setup.py` (Python) o falta `install(TARGETS ...)` en `CMakeLists.txt` (C++), o no has recompilado y hecho `source install/setup.bash`. Ver [06_estructura_paquetes.md](06_estructura_paquetes.md).
</details>

<details><summary>4. Llamas a un servicio dentro de un callback y esperas el resultado. El nodo se queda colgado. ¿Por qué y cómo se arregla?</summary>

Con el executor de un solo hilo, el único hilo está esperando, así que nadie procesa la respuesta. Usa `call_async` + `add_done_callback`, o un `MultiThreadedExecutor` con el cliente en otro callback group. Ver [templates/executors_example.py](../templates/executors_example.py).
</details>

<details><summary>5. ¿Qué significa `lookup_transform("base_link", "camera_optical_frame", Time())`?</summary>

La transformación que lleva puntos expresados en `camera_optical_frame` a `base_link` (target primero, source después), la última disponible (`Time()` = cero = la más reciente). Ver [10_fundamentos.md, TF2](10_fundamentos.md#4-tf2-el-árbol-de-frames).
</details>

<details><summary>6. ¿Qué stamp pones en la pose que publicas a partir de una imagen?</summary>

El de la imagen (`msg.header.stamp`), no `now()`. Así TF2 transforma con la pose del robot en el instante en que se tomó la foto, y los consumidores pueden medir la latencia.
</details>

<details><summary>7. Cambias un número en `params.yaml` y no pasa nada. Tres causas posibles.</summary>

La clave del yaml no coincide con el nombre del **nodo**. O el nodo solo lee el parámetro en `__init__` y no lo has relanzado. O compilaste sin `--symlink-install` y no has recompilado. Ver [06_estructura_paquetes.md, El yaml de parámetros](06_estructura_paquetes.md#el-yaml-de-parámetros).
</details>

### Geometría y cámara

<details><summary>8. Con fx = 600, cx = 320, un objeto está en u = 380 a Z = 1,5 m. ¿A qué distancia lateral está del eje óptico?</summary>

X = (u - cx) · Z / fx = 60 · 1,5 / 600 = 0,15 m a la derecha (en el frame óptico, x positiva es a la derecha). Ver [10_fundamentos.md, sección 5](10_fundamentos.md#5-la-cámara-pinhole).
</details>

<details><summary>9. Tienes una sola cámara RGB (sin profundidad) mirando una mesa. ¿Cómo sacas la posición en metros de una pieza?</summary>

Homografía con 4 puntos conocidos de la mesa, o rayo contra el plano de la mesa usando K y la pose de la cámara (TF). Si la pieza tiene altura, usa la altura de su cara superior para no tener error de paralaje. Ver el [proyecto 01](../projects/01_piezas_en_mesa/) y [10_fundamentos.md, sección 6](10_fundamentos.md#6-de-un-píxel-a-metros-los-cuatro-métodos).
</details>

<details><summary>10. La pose de tu marcador sale "girada 90 grados" en RViz. ¿Qué pasa?</summary>

Mezclas el frame óptico (z hacia delante) con un frame de robot (x hacia delante). PnP da la pose en el frame óptico, así que publícala con `frame_id = camera_optical_frame` y deja que TF2 la pase a `base_link`. Ver [10_fundamentos.md, sección 1](10_fundamentos.md#1-sistemas-de-referencia-frames).
</details>

<details><summary>11. ¿Qué cuaternión es un giro de 90 grados en yaw? ¿Y qué tiene de malo (0, 0, 0, 0)?</summary>

(0, 0, 0.707, 0.707). (0, 0, 0, 0) no es una rotación válida. La identidad es (0, 0, 0, 1). Un `Pose()` nuevo trae todo a cero, así que hay que poner `w = 1.0`.
</details>

<details><summary>12. ¿Por qué con PnP de un ArUco hay que dar las esquinas 3D en un orden concreto?</summary>

Porque cada esquina 3D se empareja con la esquina 2D de la misma posición, y ArUco las da en orden TL, TR, BR, BL. Con otro orden, la rotación sale girada 180° o la distancia sale mal (con `IPPE_SQUARE`). Ver [03_vision.md, Pose de un marcador](03_vision.md#pose-de-un-marcador-pnp).
</details>

### Visión

<details><summary>13. ¿Por qué el rojo necesita dos rangos en HSV?</summary>

Porque el tono es circular y el rojo está a los dos lados del 0 (H de 0 a 10 y de 170 a 179 en OpenCV). Se hacen dos `inRange` y se unen con `|`.
</details>

<details><summary>14. Tu máscara tiene puntos sueltos fuera del objeto y agujeros dentro. ¿Qué operaciones aplicas y en qué orden?</summary>

Apertura (OPEN) para quitar los puntos sueltos y después cierre (CLOSE) para rellenar los agujeros. Luego, área mínima en los contornos. Ver [10_fundamentos.md, sección 7](10_fundamentos.md#7-color-máscaras-y-morfología).
</details>

<details><summary>15. Lees la profundidad en el centro de un objeto y a veces sale 0. ¿Qué haces?</summary>

Mediana de la zona central de la caja ignorando los ceros (`median_depth`). El 0 significa "sin dato", no "a 0 metros". Y comprueba las unidades (16UC1 viene en mm y 32FC1 en m).
</details>

<details><summary>16. Tu código de ArUco falla con "has no attribute ArucoDetector". ¿Por qué?</summary>

OpenCV es anterior a 4.7 (Humble trae 4.5.4). Usa `cv2.aruco.detectMarkers(gray, dictionary, parameters=cv2.aruco.DetectorParameters_create())`, o `detect_aruco()` de [vision_utils.py](../snippets/vision_utils.py), que funciona con las dos versiones.
</details>

### Algoritmos y control

<details><summary>17. Tu robot oscila alrededor del objetivo sin pararse nunca. ¿Qué tocas?</summary>

Baja la ganancia proporcional, satura la salida y añade una zona muerta (errores pequeños, cero comando). Si la medida es ruidosa, fíltrala. Ver [05_control.md](05_control.md).
</details>

<details><summary>18. ¿Para qué sirve un watchdog en un nodo de control?</summary>

Para parar el robot si deja de llegar la detección (o el comando) durante un tiempo, por ejemplo 0,5 s. Sin él, el robot sigue con el último comando aunque haya perdido el objetivo.
</details>

<details><summary>19. Tienes 5 objetos y 5 destinos y quieres minimizar la distancia total. ¿Qué algoritmo usas y qué coste tiene?</summary>

Asignación húngara (`scipy.optimize.linear_sum_assignment`, `optimal_assignment` en [algo_utils.py](../snippets/algo_utils.py)), O(n³). La voraz es más simple pero no óptima.
</details>

<details><summary>20. ¿Por qué hay que inflar los obstáculos antes de planificar con A* en una rejilla?</summary>

Porque A* trata al robot como un punto. Inflando los obstáculos con el radio del robot, cualquier camino libre en la rejilla inflada es un camino por el que el robot cabe de verdad. Ver el [proyecto 07](../projects/07_navegacion_rejilla/).
</details>
