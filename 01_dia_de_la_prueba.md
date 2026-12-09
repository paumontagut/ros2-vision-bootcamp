# Plan del día

## Al llegar (10:00)

Preguntas que conviene hacer antes de empezar:

- "Can I use the internet, official documentation or AI tools?" / "¿Puedo consultar documentación o internet?"
- ¿Qué distro de ROS2 es? (`echo $ROS_DISTRO`, normalmente Humble o Jazzy)
- ¿El input viene de una cámara real, de un rosbag o de imágenes sueltas?
- ¿Qué tiene que salir al final? ¿Un topic, un servicio, mover un robot, una visualización?
- ¿Qué se valora más: que funcione, la calidad del código o el razonamiento?
- ¿Hay alguien a quien pueda preguntar durante el día?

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

## Cómo trabajar

- **Dibuja el pipeline** en papel con nodos, topics y tipos de mensaje. Enséñalo si puedes.
- **Una pieza cada vez** y comprobada: `ros2 topic echo`, `rqt_image_view`, logs.
- **Parámetros en vez de números mágicos** (umbrales HSV, tamaños mínimos) para poder ajustarlos en vivo con `ros2 param set`.
- **Si te atascas más de 15 minutos**, dilo: "I'm stuck on X, I've tried Y and Z". Es lo que harías en un trabajo real.
- **Commit o copia** cuando algo funcione, antes de cambiarlo.

## Al cerrar

Cuenta en 2 minutos:

1. Cómo está montado el pipeline (nodos y topics).
2. Qué decisiones tomaste y por qué.
3. Limitaciones conocidas (iluminación, oclusiones, latencia, casos que no cubre).
4. Qué harías con más tiempo.
