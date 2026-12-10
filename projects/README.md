[← Volver al README principal](../README.md) · [Ruta de estudio](../docs/00_ruta_de_estudio.md)

# Proyectos resueltos

Siete problemas típicos de una prueba técnica de robótica, resueltos de principio a fin. Cada uno tiene el enunciado tal como te lo darían, cómo pensarlo en los primeros 10 minutos, la arquitectura de nodos, la solución paso a paso, resultados medidos contra la verdad del simulador, cómo ejecutarlo con y sin ROS, variantes, errores típicos y preguntas de entrevista.

Todos usan el [simulador del repo](../docs/11_simulador.md) y tienen un paquete de ROS 2 en [`pipeline_ws/src/projects/`](../pipeline_ws/src/projects). La lógica de cada uno está en un `logic.py` sin ROS, así que puedes probarla con el `solve_offline.py` y los tests del proyecto sin lanzar nada.

**Cómo elegir.** Si tienes poco tiempo, abre el que más se parezca a lo que esperas en la prueba. Si no sabes por dónde empezar, el 01 es el más completo para visión y geometría, y el 07 para algoritmos y control. La dificultad (★ a ★★★) indica cuántas piezas nuevas junta cada proyecto, no lo difícil que es leerlo.

| | Proyecto | Qué resuelve | Qué practicas | Nivel |
| --- | --- | --- | --- | --- |
| <a href="01_piezas_en_mesa/"><img src="01_piezas_en_mesa/img/00_resultado.png" width="320" alt="Piezas en una mesa"></a> | [**01 · Piezas en una mesa**](01_piezas_en_mesa/) | Localizar piezas de colores vistas desde arriba, dar su posición en metros respecto al robot y decidir en qué orden recogerlas | HSV y contornos, píxel a metros con homografía y con pinhole, paralaje, TF2, orden de recogida | ★ |
| <a href="02_docking_aruco/"><img src="02_docking_aruco/img/hero.png" width="320" alt="Docking con ArUco"></a> | [**02 · Docking con ArUco**](02_docking_aruco/) | Llevar el robot hasta su estación de carga, marcada con un ArUco, y pararlo a 0,40 m delante, centrado y de frente, ignorando otros marcadores | PnP, cadena de TF, filtrar una pose en `odom`, punto de standoff, máquina de estados, watchdog | ★★ |
| <a href="03_seguidor_visual/"><img src="03_seguidor_visual/img/seguidor_portada.png" width="320" alt="Seguidor visual"></a> | [**03 · Seguidor visual**](03_seguidor_visual/) | Seguir a una persona (una caja roja que camina) a 1,0 m sin irse detrás de un objeto de color parecido y sin perderla cuando algo se cruza | Distancia por tamaño y por profundidad, signo del giro, control P y PI, zona muerta, Kalman en oclusiones | ★★ |
| <a href="04_punto_de_agarre_rgbd/"><img src="04_punto_de_agarre_rgbd/img/05_agarres.png" width="320" alt="Punto de agarre RGB-D"></a> | [**04 · Punto de agarre RGB-D**](04_punto_de_agarre_rgbd/) | Con una cámara de color y profundidad inclinada, dar a un brazo el centro, el yaw y la apertura de pinza de cada caja | Sincronizar color y profundidad, nube de puntos en `base_link`, watershed, mediana frente a media | ★★★ |
| <a href="05_cinta_transportadora/"><img src="05_cinta_transportadora/img/hero.png" width="320" alt="Cinta transportadora"></a> | [**05 · Cinta transportadora**](05_cinta_transportadora/) | Seguir piezas sobre una cinta con un id estable, contarlas una vez y predecir cuándo llegan a un brazo | Tracking con Kalman y asignación húngara, regresión de velocidad, `stamp` frente a `now()` | ★★★ |
| <a href="06_paletizado/"><img src="06_paletizado/img/principal.png" width="320" alt="Paletizado"></a> | [**06 · Paletizado**](06_paletizado/) | Medir cajas con una cámara cenital con profundidad y planificar dónde va cada una en un palé | Medir con `minAreaRect` en metros, paralaje, colocación de rectángulos, servicio propio | ★★ |
| <a href="07_navegacion_rejilla/"><img src="07_navegacion_rejilla/img/07_trayectoria.png" width="320" alt="Navegación en rejilla"></a> | [**07 · Navegación en rejilla**](07_navegacion_rejilla/) | Convertir una imagen cenital en un mapa, planificar un camino sin choques y seguirlo replanificando si se bloquea | Mapa de ocupación, inflado, A* de 4 y 8 vecinos, pure pursuit, replanificación | ★★ |

## Qué proyecto mirar según lo que te pidan

| Te piden | Proyecto |
| --- | --- |
| Detectar objetos por color y decir dónde están en metros | [01](01_piezas_en_mesa/) |
| Pose 3D de un marcador y acercarse a él | [02](02_docking_aruco/) |
| Seguir algo con el robot | [03](03_seguidor_visual/) |
| Posición 3D con cámara de profundidad, agarrar | [04](04_punto_de_agarre_rgbd/) |
| Contar objetos o seguirlos entre imágenes | [05](05_cinta_transportadora/) |
| Medir objetos o colocarlos en un área | [06](06_paletizado/) |
| Planificar un camino y seguirlo | [07](07_navegacion_rejilla/) |

La tabla completa, con el archivo de código y la guía de teoría de cada caso, está en el [README principal](../README.md#si-te-piden-x-mira-y).
