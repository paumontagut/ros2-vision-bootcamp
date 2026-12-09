# Visión con OpenCV · chuleta

Funciones listas en [`snippets/vision_utils.py`](snippets/vision_utils.py).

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

```python
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())  # OpenCV ≥ 4.7
corners, ids, _ = detector.detectMarkers(gray)
# versiones antiguas: corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
```

Pose de un marcador de lado `L` metros con `K` y `dist`:

```python
obj = np.array([[-L/2, L/2, 0], [L/2, L/2, 0], [L/2, -L/2, 0], [-L/2, -L/2, 0]], np.float32)
ok, rvec, tvec = cv2.solvePnP(obj, corners[i].reshape(4, 2), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
R, _ = cv2.Rodrigues(rvec)
```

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
top_view = cv2.warpPerspective(img, H_pix2pix, (W, H))  # vista cenital
```

**Escala simple**: si la cámara mira perpendicular al plano, `mm_por_pixel = medida_real / medida_en_pixeles`.

## Distorsión

```python
undist = cv2.undistort(img, K, dist)
```

## Detección con red (si la piden)

```python
from ultralytics import YOLO
model = YOLO("yolov8n.pt")
res = model(img, conf=0.4)[0]
for box, cls in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy()):
    x1, y1, x2, y2 = box
```

Si no hay internet ni pesos descargados, no pierdas tiempo y usa visión clásica.

## Imagen de depuración

Publica siempre una imagen con lo detectado dibujado (contornos, centros, texto). Es la forma más rápida de ver qué falla y de enseñarlo.

```python
cv2.putText(img, f"{label} ({cx:.0f},{cy:.0f})", (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
```
