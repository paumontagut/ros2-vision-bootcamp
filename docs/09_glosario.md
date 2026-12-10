# Glosario

Para hablar con propiedad al explicar lo que haces.

| Término | En una línea |
| --- | --- |
| Nodo | Proceso con un nombre que publica, se suscribe, ofrece servicios o acciones |
| Topic | Canal con nombre y tipo por el que fluyen mensajes, sin respuesta |
| Servicio | Petición y respuesta cortas (cliente y servidor) |
| Acción | Tarea larga con objetivo, feedback, resultado y cancelación |
| Parámetro | Valor de configuración de un nodo, cambiable en vivo con `ros2 param set` |
| QoS | Contrato de entrega de un topic: fiabilidad, historial (profundidad) y durabilidad |
| Best effort / Reliable | Sin reintentos (sensores) / con reintentos (comandos, estado) |
| Transient local | El publicador guarda el último mensaje para los que se conectan tarde ("latched") |
| Executor | Lo que reparte los callbacks entre hilos (`SingleThreaded`, `MultiThreaded`) |
| Callback group | Qué callbacks pueden ejecutarse a la vez (`MutuallyExclusive`, `Reentrant`) |
| Remapping | Renombrar un topic al lanzar, sin tocar el código (`-r viejo:=nuevo`) |
| Namespace | Prefijo para todos los nombres relativos de un nodo (`/robot1/...`) |
| Launch file | Script que arranca varios nodos con sus parámetros y remappings |
| `colcon` | La herramienta que compila el workspace |
| `ament_python` / `ament_cmake` | Tipo de build de un paquete Python o C++ |
| `rosidl` | El generador de código para `.msg`, `.srv` y `.action` |
| Rosbag | Grabación de topics para reproducir un escenario sin robot |
| `use_sim_time` | Los nodos usan el reloj de `/clock` (simulador o bag) en vez del real |
| Frame / TF | Sistema de coordenadas / transformación entre dos sistemas |
| REP 103 | Convención de ejes: x delante, y izquierda, z arriba. En frames ópticos: z delante, x derecha, y abajo |
| Odometría | Estimación de la pose del robot integrando sus ruedas o IMU. Continua pero acumula error (deriva) |
| Stamp | Instante de captura que lleva el `header` de un mensaje. Para una imagen, el de la foto, no el de llegada |
| `map`, `odom`, `base_link` | Mundo fijo (sin deriva, con saltos) / odometría (continua, con deriva) / el robot |
| `ROS_DOMAIN_ID` | Número (0 a 101) que separa grupos de nodos en la misma red. Solo se ven los que comparten el mismo |
| `message_filters` / `slop` | Paquete para sincronizar varios topics por su stamp / margen de tiempo (en segundos) que se acepta entre ellos |
| AMCL / SLAM | Localizarse en un mapa ya hecho / construir el mapa a la vez que te localizas. Los dos publican `map → odom` |
| Nav2 / MoveIt | Pila de navegación de ROS 2 (acción `NavigateToPose`) / planificador de movimientos para brazos |
| Gimbal lock | Pérdida de un grado de libertad en Euler cuando el pitch llega a ±90°. Los cuaterniones no lo tienen |
| Static transform | TF que no cambia (montaje de la cámara), publicado una vez en `/tf_static` |
| Cuaternión | Rotación como (x, y, z, w). Identidad (0, 0, 0, 1) |
| Encoding | Formato de píxel de una imagen: `bgr8`, `rgb8`, `mono8`, `16UC1`, `32FC1` |
| `cv_bridge` | Conversión entre `sensor_msgs/Image` y arrays de OpenCV/NumPy |
| CameraInfo (K, D) | Intrínsecos (focal y centro) y distorsión de la cámara |
| Intrínsecos / extrínsecos | Cómo proyecta la cámara / dónde está la cámara respecto al robot |
| Modelo pinhole | `u = fx·X/Z + cx`, `v = fy·Y/Z + cy` |
| HSV | Tono, saturación y valor. Separa el color de la iluminación |
| Morfología | Abrir (quitar puntos sueltos) y cerrar (rellenar huecos) una máscara |
| Momentos | Sumas sobre un contorno. Centroide = (m10/m00, m01/m00) |
| Homografía | Mapeo entre dos planos (imagen y mesa o suelo) |
| Paralaje | Error al tratar un punto con altura como si estuviera en el suelo. Crece con su altura y con la distancia al centro de la imagen |
| Nadir | El punto del suelo justo debajo de la cámara |
| Transformada de distancia | Imagen donde cada píxel vale su distancia al fondo. Sirve para separar objetos que se tocan |
| Watershed | Segmentación que hace crecer semillas hasta que chocan entre sí. Separa objetos pegados |
| PnP | Pose 3D de un objeto a partir de puntos 2D de la imagen con su posición 3D conocida |
| `rvec`, `tvec` | Rotación (eje por ángulo) y traslación que da OpenCV |
| ArUco / AprilTag | Marcadores cuadrados con id, para pose 3D fácil |
| NMS | Supresión de no máximos: quitar cajas repetidas y quedarse con la mejor |
| IoU | Intersección sobre unión. Solape entre dos cajas, de 0 a 1 |
| Visual servoing | Controlar el robot cerrando el lazo con el error medido en la imagen |
| PID | Control proporcional, integral y derivativo |
| Saturar | Limitar la salida de un controlador a un máximo (por ejemplo 0,2 m/s) |
| Windup | La integral de un PI se acumula mientras la salida está saturada y luego provoca un sobrepaso. Se evita limitando la integral |
| Sobrepaso | Pasarse del objetivo antes de estabilizarse |
| Zona muerta | Ignorar errores pequeños para que el robot no tiemble |
| Histéresis | Umbral de entrada distinto del de salida, para no parpadear |
| Watchdog | Timer que para el sistema si una señal deja de llegar |
| EMA | Media exponencial: suaviza dando más peso a lo reciente |
| Filtro de Kalman | Predice con un modelo y corrige con cada medida, ponderando la incertidumbre |
| A* | Búsqueda de camino más corto con heurística |
| Dijkstra | A* sin heurística. Mismo camino, explora más |
| Rejilla de ocupación | Mapa en celdas libres u ocupadas (`nav_msgs/OccupancyGrid`) |
| Inflado | Engordar los obstáculos con el radio del robot para planificar como si fuera un punto |
| 2-opt | Mejora de una ruta que invierte tramos mientras la ruta se acorte |
| Pure pursuit | Seguidor de caminos que persigue un punto a distancia fija por delante sobre el camino |
| Lazo cerrado | Medir, calcular el error y corregir en cada ciclo (frente a lazo abierto, mandar y esperar) |
| Tracking | Mantener la identidad (id) de cada objeto entre imágenes |
| Standoff | Punto de espera delante de un objetivo (por ejemplo sobre la normal de un marcador) antes de la maniobra final |
| Asignación húngara | Emparejamiento de coste mínimo entre dos conjuntos (n³) |
