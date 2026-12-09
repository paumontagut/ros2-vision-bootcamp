# Problemas frecuentes y solución rápida

| Síntoma | Causa probable | Solución |
| --- | --- | --- |
| `Package 'my_pkg' not found` | Terminal sin `source` o paquete no compilado | `colcon build` y `source install/setup.bash` en esa terminal |
| `No executable found` | Falta el `entry_points` en `setup.py` o no se recompiló | Añadir `"nodo = pkg.modulo:main"` y volver a compilar |
| Cambio el `.py` y no pasa nada | Compilado sin `--symlink-install` | `colcon build --symlink-install` (una vez) |
| Me suscribo a la cámara y no llega nada, sin errores | QoS incompatible (cámara `BEST_EFFORT`) | Suscribirse con `qos_profile_sensor_data` |
| `ros2 topic echo` no muestra nada | Topic con otro nombre o namespace | `ros2 topic list`, y remapear con `-r` |
| Nodos en distintos PCs no se ven | `ROS_DOMAIN_ID` distinto o red | `echo $ROS_DOMAIN_ID`, igualarlo en todas las terminales |
| `ModuleNotFoundError: cv_bridge` | No instalado o falta en `package.xml` | `sudo apt install ros-$ROS_DISTRO-cv-bridge`, añadir `<depend>cv_bridge</depend>` |
| `cv_bridge` falla con NumPy 2 | Versiones incompatibles | `pip install "numpy<2"` en el entorno, o convertir a mano con `np.frombuffer` |
| Compila bien pero los nodos mueren al arrancar con `AttributeError: _ARRAY_API not found` | NumPy 2 instalado con `pip --user` en `~/.local` tapa el NumPy 1.x del sistema, y `cv_bridge` está compilado contra 1.x | `export PYTHONNOUSERSITE=1` antes del `source` (ignora `~/.local` solo en esa terminal). Comprobar con `python3 -c "import numpy; print(numpy.__file__)"` |
| `ros2 topic list` o `echo` fallan con `xmlrpc.client.Fault ... !rclpy.ok()` | El daemon de `ros2` se quedó colgado (por ejemplo, arrancó con un entorno roto) | `ros2 daemon stop` y repetir el comando, o añadir `--no-daemon` |
| `ImportError` de un módulo propio | Falta `__init__.py` o el paquete Python no se llama igual que el ROS | Revisar carpeta `my_pkg/my_pkg/__init__.py` |
| Error de encoding en cv_bridge | La imagen es `rgb8`, `mono8` o profundidad | `desired_encoding="bgr8"` o `"passthrough"` y mirar `msg.encoding` |
| Colores raros (rojo sale azul) | Imagen en RGB tratada como BGR | `cv2.cvtColor(img, cv2.COLOR_RGB2BGR)` |
| `cv2.imshow` no abre ventana o se congela | Sin pantalla o sin `waitKey` | Publicar imagen de debug y verla en `rqt_image_view`, o `cv2.imwrite` |
| La detección falla al cambiar la luz | Umbral fijo en BGR | HSV, umbral sobre S y V más permisivo, parámetros ajustables |
| Divide by zero en el centroide | Contorno de área 0 | Filtrar por área mínima y saltar si `m00 == 0` |
| La profundidad da 0 o valores absurdos | Píxeles sin dato | Mediana de la zona central ignorando ceros |
| Coordenadas cambiadas | `img[y, x]` frente a `(x, y)` | Revisar el orden en cada llamada |
| TF `lookup_transform` falla | El frame no existe aún o el orden está al revés | `ros2 run tf2_ros tf2_echo A B`, usar `Time()` y comprobar target/source |
| El nodo va lento o se queda atrás | Procesar imágenes grandes en cada frame | Reducir tamaño (`cv2.resize`), procesar 1 de cada N frames, cola de 1 |
| El launch no encuentra el archivo | Launch o config no instalados en `setup.py` | Añadir `data_files` y recompilar |
| `colcon build` falla sin motivo claro | Restos de compilaciones antiguas | `rm -rf build install log` y compilar de nuevo |
| `colcon build` falla con `Invalid email ... for person` | Email de `<maintainer>` no válido en `package.xml` (por ejemplo `a@b.c`) | Poner uno con dominio real (`tu@example.com`) |
| Pose con orientación inválida o RViz no la pinta | Cuaternión `(0, 0, 0, 0)` | `orientation.w = 1.0` para la identidad |
| Pose girada 90° o con los ejes cambiados | Mezclar frame óptico (z delante) y `camera_link` (x delante) | Publicar el TF `camera_link → camera_optical_frame` y transformar con TF2, no a mano |
| ArUco: `module 'cv2.aruco' has no attribute 'ArucoDetector'` | OpenCV menor que 4.7 (Humble trae 4.5.4) | `cv2.aruco.detectMarkers(gray, dict, parameters=cv2.aruco.DetectorParameters_create())`, o `detect_aruco()` de `vision_utils.py` |
| ArUco detecta pero `ids` es `None` siempre | Diccionario equivocado | Probar `DICT_4X4_50`, `5X5_100`, `6X6_250`, `APRILTAG_36h11`, o preguntar |
| PnP da distancia absurda o rotación de 180° | Orden de esquinas de `obj` distinto del de ArUco (TL, TR, BR, BL) | `marker_object_points()` de `vision_utils.py` |
| Nodo muere con `LinAlgError: Eigenvalues did not converge` al transformar una pose | La pose trae NaN (por ejemplo `IPPE_SQUARE` con el marcador de frente) | Comprobar `np.isfinite` antes de publicar. `marker_pose()` ya lo hace |
| El robot oscila alrededor del objetivo | Ganancia alta o sin zona muerta | Bajar Kp, saturar, añadir zona muerta |
| La detección parpadea | Umbral justo o cambios de luz | Histéresis + confirmación de N frames |
| El robot sigue moviéndose al perder el objeto | Sin watchdog | Timer que publica `Twist()` si no hay detección en 0,5 s |
| Un nodo muere sin que se vea por qué | Excepción en un callback | Mirar la salida del launch (`output="screen"`), envolver PnP y TF en `try` |
| TF: `extrapolation into the future` o `past` | Mezcla de relojes (sim y real) o stamps viejos | `use_sim_time` igual en todos los nodos, `Time()` para "el último" |
| `AttributeError: handle cannot be modified` | Usar `self.handle` en un nodo (nombre reservado) | Renombrar a `goal_handle` (ver lista completa en 02) |
| `AssertionError: The 'x' field must be of type 'float'` | `int` o `np.float32` en un campo `float64` | `float(v)` |
| `InvalidParameterTypeException ... expecting type 'DOUBLE'` | En el yaml `300` en vez de `300.0` | Escribir el número con decimal |
| Traza con `ExternalShutdownException` al cerrar | SIGTERM (`ros2 launch`, `timeout`) en Humble | `except (KeyboardInterrupt, ExternalShutdownException)` + `rclpy.try_shutdown()` |
| `read_points_numpy(..., uvs=[(u, v)])` da `ValueError` | En Humble `uvs` son índices planos | `reshape(height, width, 3)[v, u]` |

## Secuencia de diagnóstico (en este orden, menos de un minuto)

```bash
ros2 topic list -t                          # ¿existe el topic y con qué tipo?
ros2 topic hz /camera/image_raw             # ¿llegan mensajes y a qué ritmo?
ros2 topic info /camera/image_raw -v        # ¿quién publica, quién escucha y con qué QoS?
ros2 topic echo /detections --once          # ¿qué contiene de verdad?
ros2 node info /detector                    # ¿a qué está conectado mi nodo?
ros2 run tf2_ros tf2_echo base_link camera_optical_frame   # ¿existe la transformación?
```

Bisección por eslabones: ¿llega la imagen? → ¿la imagen de debug dibuja bien la detección? → ¿la pose tiene sentido (signo, unidades, frame)? → ¿se publica el comando? → ¿el robot lo obedece? Di en voz alta qué eslabón falla.

## Si nada funciona

1. Probar la visión **sin ROS**, con una imagen guardada en un script normal.
2. Probar ROS **sin visión**, publicando y escuchando un `String`.
3. Unir las dos partes.

Dividir así encuentra el fallo en minutos.
