# Visión con OpenCV · chuleta

Funciones listas en [`snippets/vision_utils.py`](../snippets/vision_utils.py).

## Lo básico

```python
import cv2, numpy as np
img = cv2.imread("img.png")                 # BGR, shape (h, w, 3), uint8
h, w = img.shape[:2]
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)  # H en [0,179], S y V en [0,255]
blur = cv2.GaussianBlur(img, (5, 5), 0)
cv2.imwrite("debug.png", img)               # sin pantalla: guardar y abrir el archivo
```

Coordenadas: `img[y, x]` (fila, columna). En `cv2.circle(img, (x, y), ...)` el orden es `(x, y)`.

## Segmentar por color (HSV)

```python
mask = cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, s_max, v_max))
# el rojo está en los dos extremos del H
red = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 70), (179, 255, 255))
kernel = np.ones((5, 5), np.uint8)
mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)   # quita ruido
mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # rellena huecos
```

Rangos de H orientativos: rojo 0 a 10 y 170 a 179, naranja 10 a 25, amarillo 25 a 35, verde 35 a 85, azul 90 a 130.

**Calibrar rápido**: mira el valor HSV de un píxel del objeto, `hsv[y, x]`, y abre un margen de ±10 en H.

## Contornos, centroides y cajas

```python
contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
contours = [c for c in contours if cv2.contourArea(c) > min_area]
for c in contours:
    M = cv2.moments(c)
    if M["m00"] == 0:
        continue
    cx, cy = M["m10"] / M["m00"], M["m01"] / M["m00"]
    x, y, bw, bh = cv2.boundingRect(c)          # caja alineada
    (rx, ry), (rw, rh), angle = cv2.minAreaRect(c)   # caja rotada, con orientación
    cv2.drawContours(img, [c], -1, (0, 255, 0), 2)
    cv2.circle(img, (int(cx), int(cy)), 4, (0, 0, 255), -1)
```

Forma aproximada: `cv2.approxPolyDP(c, 0.02 * cv2.arcLength(c, True), True)` → 4 vértices = rectángulo.

## Bordes, líneas y círculos

```python
edges = cv2.Canny(gray, 50, 150)
lines = cv2.HoughLinesP(edges, 1, np.pi / 180, 50, minLineLength=40, maxLineGap=10)
circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1.2, minDist=30, param1=100, param2=30, minRadius=5, maxRadius=80)
_, th = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
```

## ArUco (marcadores)

**La API cambia según la versión de OpenCV.** Mira `python3 -c "import cv2; print(cv2.__version__)"` lo primero.

```python
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
# OpenCV >= 4.7
detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
corners, ids, _ = detector.detectMarkers(gray)
# OpenCV 4.5 / 4.6 (Ubuntu 22.04 y ROS 2 Humble traen 4.5.4): ArucoDetector NO existe
corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=cv2.aruco.DetectorParameters_create())
cv2.aruco.drawDetectedMarkers(debug, corners, ids)          # igual en las dos
```

`detect_aruco()` en [`vision_utils.py`](../snippets/vision_utils.py) funciona con las dos. Para generar un marcador de prueba: `aruco_marker_image(id, px)` (por debajo usa `generateImageMarker` en 4.7 o superior y `drawMarker` en 4.5).

- `ids` es `None` si no hay ninguno. Compruébalo antes de iterar.
- `corners[i]` tiene forma `(1, 4, 2)`, en orden **TL, TR, BR, BL** (superior izquierda y sentido horario).
- **El diccionario tiene que ser el correcto** (4X4_50, 5X5_100, 6X6_250...). Con otro no detecta nada y no da error. Pregunta cuál es.
- El tamaño es el lado del **cuadrado negro** en metros, sin el borde blanco.

### Pose de un marcador (PnP)

```python
L = 0.10                                                    # lado en metros
obj = np.array([[-L/2,  L/2, 0], [ L/2,  L/2, 0],           # TL, TR
                [ L/2, -L/2, 0], [-L/2, -L/2, 0]], np.float64)   # BR, BL. ESTE orden
ok, rvec, tvec = cv2.solvePnP(obj, corners[i].reshape(4, 2).astype(np.float64), K, dist,
                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
R, _ = cv2.Rodrigues(rvec)                                  # rvec (eje por ángulo) a matriz 3x3
cv2.drawFrameAxes(debug, K, dist, rvec, tvec, L / 2)        # ejes dibujados: rojo x, verde y, azul z
```

Tres trampas, comprobadas con una pose conocida:

1. **El orden de `obj` importa.** Con la `y` cambiada de signo (`(-L/2, -L/2)` primero), `solvePnP` normal da la posición bien pero la orientación girada 180°. `IPPE_SQUARE` da además una distancia falsa (0,07 m en vez de 0,80 m).
2. **`IPPE_SQUARE` puede devolver `NaN` con `ok=True`** cuando el marcador está exactamente de frente. Ese NaN tumba TF2 más adelante (`LinAlgError: Eigenvalues did not converge`). Comprueba `np.isfinite` y si falla repite con `SOLVEPNP_ITERATIVE`. `marker_pose()` ya lo hace.
3. **La orientación de un marcador pequeño visto de frente es poco fiable** (ambigüedad de pose plana, porque dos inclinaciones dan casi la misma imagen). La posición sí es fiable. Si necesitas orientación, usa marcadores más grandes, más cerca, o varios.

`tvec` es la posición del centro del marcador en el **frame óptico** de la cámara (z hacia delante). `rvec_to_quaternion(rvec)` da el cuaternión para un `PoseStamped`. Nodo completo con TF: [`aruco_pose.py`](../pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/aruco_pose.py).

Para AprilTag, en ROS 2 suele estar el paquete `apriltag_ros`, que ya publica TF. En OpenCV también hay diccionarios AprilTag, como `cv2.aruco.DICT_APRILTAG_36h11`.

## Frames de cámara (REP 103), la causa de las poses giradas 90°

```
camera_link (convención robot)          camera_optical_frame (convención imagen)
   z arriba                                 z hacia delante (lo que mira la cámara)
   x hacia delante                          x a la derecha de la imagen
   y a la izquierda                         y hacia abajo de la imagen
```

- PnP, `pixel_to_3d` y la profundidad dan coordenadas en el **frame óptico**.
- `base_link` usa x hacia delante, y a la izquierda y z arriba.
- La rotación fija `camera_link → camera_optical_frame` es roll = -π/2, yaw = -π/2. Se publica como TF estático ([`camera_tf.launch.py`](../pipeline_ws/src/bootcamp_pipeline/launch/camera_tf.launch.py)) y se deja que TF2 convierta. **No hagas el cambio de ejes a mano.**

## De píxel a mundo

**Con profundidad** (cámara RGBD, modelo pinhole).

```
X = (u - cx) / fx * Z
Y = (v - cy) / fy * Z
```

`fx, fy, cx, cy` salen de `CameraInfo.k` = `[fx, 0, cx, 0, fy, cy, 0, 0, 1]`. Usa la **mediana** de la profundidad en la zona central del objeto (los bordes caen en el fondo) y descarta ceros.

**Sin profundidad, objetos sobre un plano** (mesa, cinta, palé): **homografía** con 4 puntos conocidos.

```python
H, _ = cv2.findHomography(pixel_pts, world_pts)        # 4 o más pares
world = cv2.perspectiveTransform(np.array([[[u, v]]], np.float32), H)[0, 0]
top_view = cv2.warpPerspective(img, H_pix2pix, (out_w, out_h))  # vista cenital de out_w x out_h píxeles
```

`H` lleva píxeles a metros. Para dibujar la vista cenital hace falta otra homografía, `H_pix2pix`, calculada igual pero con `world_pts` pasados a píxeles de la imagen de salida (por ejemplo, metros × 1000 para 1 px por mm). No llames `H` a la altura de la imagen, porque pisas la homografía.

**Escala simple**: si la cámara mira perpendicular al plano, `mm_por_pixel = medida_real / medida_en_pixeles`.

## Distorsión

```python
undist = cv2.undistort(img, K, dist)
```

## Formas, blobs y plantillas

```python
shape_name(contour)                         # "triangle", "square", "rectangle", "circle", "polygonN"
match_template(gray, template, 0.8)         # [((x, y), score), ...] con NMS ya aplicado
```

- `approxPolyDP` con `0.02` a `0.04` del perímetro da el número de vértices. Circularidad = `4πA / P²` (1 es un círculo perfecto).
- **Template matching** solo funciona si el objeto sale con el mismo tamaño y giro que la plantilla. Si cambia de escala, prueba varias escalas o usa color o forma.
- **SimpleBlobDetector** encuentra manchas por área, circularidad e inercia, sin umbral de color:

```python
params = cv2.SimpleBlobDetector_Params()
params.filterByArea, params.minArea = True, 100
params.filterByCircularity, params.minCircularity = True, 0.7
keypoints = cv2.SimpleBlobDetector_create(params).detect(gray)   # busca manchas OSCURAS por defecto
# claras: params.filterByColor, params.blobColor = True, 255
```

## Detección con red (si la piden)

```python
from ultralytics import YOLO
model = YOLO("yolov8n.pt")                  # cargar UNA vez en __init__, nunca en el callback
res = model(img, conf=0.4, verbose=False)[0]
for box, cls, conf in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy()):
    x1, y1, x2, y2 = box
    name = model.names[int(cls)]
```

Si el modelo ya te lo dan (otro nodo, otro formato), lo importante es el posproceso:

- **Formato de las cajas:** píxeles o normalizado a 0..1. Y `xyxy` (esquinas) o `xywh` (centro y tamaño). Compruébalo con una imagen antes de seguir.
- **Filtra** por confianza y por la clase que pide el enunciado.
- **NMS** si hay cajas repetidas sobre el mismo objeto: `nms(boxes_xyxy, scores, 0.5, 0.45)` en `vision_utils.py` (usa `cv2.dnn.NMSBoxes`). Sin NMS cuentas el mismo objeto dos veces. `iou(a, b)` mide el solape.
- **Centro** = `((x1 + x2) / 2, (y1 + y2) / 2)`. Para 3D, mediana de la profundidad dentro de la caja.
- Para publicarlo, `vision_msgs/Detection2DArray` es el estándar.

Si no hay internet ni pesos descargados, no pierdas tiempo y usa visión clásica.

## Estéreo y nubes de puntos

- **Estéreo:** `Z = fx * baseline / disparidad`. Más disparidad significa más cerca.
- **PointCloud2** (cámaras RGBD y LiDAR), en Python:

```python
from sensor_msgs_py import point_cloud2 as pc2
pts = pc2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)   # (N, 3)
# nube organizada (height > 1, una fila por fila de imagen): el punto del píxel (u, v)
grid = pc2.read_points_numpy(cloud, field_names=("x", "y", "z")).reshape(cloud.height, cloud.width, 3)
xyz = grid[v, u]                                            # puede ser NaN: compruébalo
roi = grid[y1:y2, x1:x2].reshape(-1, 3)
center = np.nanmedian(roi, axis=0)                          # centro 3D robusto de una caja
```

En Humble, `uvs=` espera **índices planos** (`v * cloud.width + u`), no pares `(u, v)`. Con pares da `ValueError: setting an array element with a sequence`. Y no lo mezcles con `skip_nans=True`, porque al quitar los NaN los índices se desplazan. El `reshape` de arriba evita los dos problemas.

Para el centro 3D de un objeto, recorta los puntos de la caja o la máscara, quita NaN y haz la mediana. Es más robusto que un solo píxel.

## Imagen de depuración

Publica siempre una imagen con lo detectado dibujado (contornos, centros, texto). Es la forma más rápida de ver qué falla y de enseñarlo.

```python
cv2.putText(img, f"{label} ({cx:.0f},{cy:.0f})", (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
```
