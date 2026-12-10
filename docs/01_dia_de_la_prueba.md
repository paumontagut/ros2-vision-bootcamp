# Plan del día

## Al llegar (10:00)

Preguntas que conviene hacer antes de empezar:

- "Can I use the internet, official documentation or AI tools?" / "¿Puedo consultar documentación o internet?"
- ¿Qué distro de ROS2 es? (`echo $ROS_DISTRO`, normalmente Humble o Jazzy)
- ¿El input viene de una cámara real, de un rosbag o de imágenes sueltas?
- ¿Qué tiene que salir al final? ¿Un topic, un servicio, mover un robot, una visualización?
- ¿Qué se valora más: que funcione, la calidad del código o el razonamiento?
- ¿Hay alguien a quien pueda preguntar durante el día?
- ¿La cámara está calibrada y publica `CameraInfo`, o tengo que suponer una K?
- ¿En qué frame queréis el resultado: cámara, `base_link` o `map`?
- ¿Hay un rosbag o una escena de prueba para iterar sin mover el robot?
- ¿Qué cuenta como éxito: detección estable, pose con un error menor de X cm, o la acción completa?
- ¿Puedo usar RViz, rqt y topics de debug, o solo cuenta el resultado final?
- ¿Python o C++? ¿Hay una estructura de paquete que tenga que respetar?

Elige 3 o 4. No las sueltes todas seguidas.

## Si trabajas en una máquina que no es la tuya

- Pregunta si puedes abrir este repo en el navegador o clonarlo (`git clone https://github.com/paumontagut/ros2-vision-bootcamp`).
- Mira versiones antes de escribir código: `echo $ROS_DISTRO` y `python3 -c "import cv2, numpy; print(cv2.__version__, numpy.__version__)"`. Con OpenCV menor que 4.7, ArUco usa la API antigua (ver [03](03_vision.md)).
- Mira el `ROS_DOMAIN_ID`. Si ves topics que no son tuyos, hay otra máquina en la misma red.
- Crea tu propio workspace (`~/ws_prueba/src`) en vez de tocar el que tengan.

## Reconocer el entorno (10 minutos)

```bash
echo $ROS_DISTRO
ros2 topic list            # ¿hay ya una cámara publicando?
ros2 topic info /camera/image_raw -v   # tipo y QoS
ros2 topic hz /camera/image_raw
ros2 bag info <bag>        # si te dan un rosbag
ros2 bag play <bag> --loop
python3 -c "import cv2; print(cv2.__version__)"
```

## Reparto del tiempo

| Hora | Objetivo |
| --- | --- |
| 10:00 a 10:30 | Entender el enunciado, preguntar, reconocer el entorno, dibujar el pipeline en papel |
| 10:30 a 12:00 | Paquete creado, nodo que recibe la imagen y la muestra (debug image) |
| 12:00 a 13:30 | Detección funcionando sobre las imágenes reales |
| 13:30 a 14:30 | Comida (llevarla) |
| 14:30 a 16:30 | Algoritmo + publicar la salida final. Versión simple que funcione de punta a punta |
| 16:30 a 17:30 | Mejoras, robustez, parámetros, launch file, limpieza |
| Al final | Explicar qué has hecho, qué limitaciones tiene y qué mejorarías |

## Mapa mental del pipeline

```
[cámara / rosbag / simulador]
      │  sensor_msgs/Image + CameraInfo
      ▼
[visión]  cv_bridge → OpenCV → detección (color, ArUco, contornos, red)
      │  centro (u, v), caja, id, confianza   ← publica SIEMPRE una imagen de debug
      ▼
[geometría]  píxel → 3D (profundidad, PnP, homografía) → TF2 a base_link
      │  PoseStamped / PointStamped con frame_id y stamp de la imagen
      ▼
[decisión]  filtro, tracking, confirmación, máquina de estados
      ▼
[acción]  Twist / goal de Nav2 / servicio / topic de comando
```

Cada flecha es un topic que se puede comprobar con `ros2 topic echo`. Ejemplos de cada caja en [`pipeline_ws/`](../pipeline_ws).

## Cómo trabajar

- **Dibuja el pipeline** en papel con nodos, topics y tipos de mensaje. Enséñalo si puedes.
- **Una pieza cada vez** y comprobada: `ros2 topic echo`, `rqt_image_view`, logs.
- **Parámetros en vez de números mágicos** (umbrales HSV, tamaños mínimos) para poder ajustarlos en vivo con `ros2 param set`.
- **Si te atascas más de 15 minutos**, dilo en voz alta, por ejemplo "I'm stuck on X, I've tried Y and Z". Es lo que harías en un trabajo real. Vuelve al último eslabón que funciona y nómbralo ("la detección es estable, el problema está en pasar a `base_link`").
- **Si una vía no sale en 20 o 25 minutos, cambia de estrategia**: detección más simple, control solo proporcional, o entregar el pipeline hasta la pose sin la acción final, pero funcionando y explicado.
- **Commit o copia** cuando algo funcione, antes de cambiarlo.

## Al cerrar

Cuenta en 2 minutos:

1. Cómo está montado el pipeline (nodos y topics).
2. Qué decisiones tomaste y por qué.
3. Limitaciones conocidas (iluminación, oclusiones, latencia, casos que no cubre).
4. Qué harías con más tiempo.

Una frase de cierre que funciona es "Con otra hora haría X, probaría Y y mediría Z".
