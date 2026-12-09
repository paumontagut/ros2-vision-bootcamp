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

## Si nada funciona

1. Probar la visión **sin ROS**, con una imagen guardada en un script normal.
2. Probar ROS **sin visión**, publicando y escuchando un `String`.
3. Unir las dos partes.

Dividir así encuentra el fallo en minutos.
