# Plantillas

Un archivo por patrón de ROS 2. Se ejecutan tal cual, sin crear paquete:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
python3 templates/node_minimal.py
```

| Archivo | Muestra |
| --- | --- |
| [`node_minimal.py`](node_minimal.py) | Publisher, subscriber, timer, parámetros y validación de cambios en vivo |
| [`service_example.py`](service_example.py) | Servidor y cliente asíncrono (`Trigger`, `SetBool`). `server` o `client` como argumento |
| [`action_example.py`](action_example.py) | Servidor y cliente de acción con feedback, resultado y cancelación (`Fibonacci`). Mismo patrón para Nav2 |
| [`executors_example.py`](executors_example.py) | Llamar a un servicio desde un callback sin bloquearse (dos formas) |
| [`tf_example.py`](tf_example.py) | TF estático, `lookup_transform` y transformar un punto de la cámara a `base_link` |
| [`fake_robot.py`](fake_robot.py) | Robot diferencial falso: `/cmd_vel` → `/odom` + TF `odom → base_link`, con watchdog |
| [`launch_reference.launch.py`](launch_reference.launch.py) | Argumentos, include, namespace, parámetros, remapping, condiciones, retardos, respawn |

Cada línea lleva un comentario con su etiqueta: `[BASE]` imprescindible en ROS 2, `[TÍPICO]` opcional pero casi siempre presente, `[BUENA]` buena práctica que se espera en una prueba, `[EXTRA]` añadido para enseñar algo y que puedes borrar. El docstring de cada archivo trae la versión mínima del patrón (solo las líneas `[BASE]`).

Para meter uno en un paquete: copia la clase al módulo, añade `"nombre = pkg.modulo:main"` a `entry_points` y recompila.

## Herramientas ([`../tools/`](../tools))

| Archivo | Para |
| --- | --- |
| [`hsv_tuner.py`](../tools/hsv_tuner.py) | Encontrar el rango HSV de un objeto en una imagen (con ventana y deslizadores, o `--at X Y` sin pantalla) |
| [`save_frames.py`](../tools/save_frames.py) | Guardar imágenes de un topic para ajustar la visión sin ROS |
| [`bag_to_images.py`](../tools/bag_to_images.py) | Sacar las imágenes de un rosbag a PNG sin reproducirlo |
