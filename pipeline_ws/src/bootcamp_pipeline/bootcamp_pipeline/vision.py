"""Funciones de OpenCV reutilizables para una cadena de visión (sin dependencia de ROS).

Qué hace: detección por color, contornos y centroides, profundidad de una caja,
retroproyección de un píxel a 3D, homografías de un plano, marcadores ArUco y su
pose, forma de un contorno, búsqueda por plantilla y NMS.

Qué entra y qué sale: imágenes NumPy normales (BGR, uint8, forma (alto, ancho, 3)),
que es lo que devuelve cv_bridge con `imgmsg_to_cv2(msg, "bgr8")`. Salen listas de
`Detection`, máscaras, puntos 3D o poses. Nada publica ni se suscribe a nada.

Cómo se usa: copia lo que necesites en un nodo, o impórtalo. Como no depende de
ROS, puedes probar cada función con una foto guardada antes de arrancar nada.
En el workspace hay una copia idéntica en
pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/vision.py (un test exige que
sean iguales, así que si cambias este archivo, cópialo allí).

Convenciones de OpenCV que conviene tener presentes:
  * Las imágenes son arrays indexados img[fila, columna] = img[y, x]. Pero las
    funciones de OpenCV que reciben puntos los quieren como (x, y).
  * El color va en orden BGR, no RGB.
  * El origen (0, 0) es la esquina superior izquierda. x crece a la derecha, y hacia abajo.
"""

# Hace que las anotaciones de tipo no se evalúen al cargar el módulo (se guardan como texto).
# Así `float | None` o `tuple[int, int]` no dan error en versiones de Python antiguas.
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

# Rangos HSV aproximados por color: lista de pares (mínimo, máximo), cada uno (H, S, V).
# En OpenCV, para imágenes uint8, H va de 0 a 179 (son los grados del círculo divididos
# entre 2, para que quepan en un byte), y S y V van de 0 a 255.
# S (saturación) mínima de 80 a 120 descarta grises y blancos. V (brillo) mínimo descarta sombras.
# El rojo está en los dos extremos del círculo de tono (cerca de 0 y cerca de 179),
# por eso necesita dos rangos que luego se unen con un OR.
# Tipo: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]]
HSV_RANGES = {
    "red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "orange": [((10, 120, 70), (25, 255, 255))],
    "yellow": [((25, 100, 100), (35, 255, 255))],
    "green": [((35, 80, 50), (85, 255, 255))],
    "blue": [((90, 80, 50), (130, 255, 255))],
}


# frozen=True hace la clase inmutable (no puedes cambiar d.cx después de crearla) y hashable.
# @dataclass genera solo el __init__, el __repr__ y el __eq__ a partir de los campos.
@dataclass(frozen=True)
class Detection:
    """Un blob detectado (una mancha de píxeles conectados en una máscara).

    Atributos:
        cx (float): x del centroide, en píxeles (columna).
        cy (float): y del centroide, en píxeles (fila, crece hacia abajo).
        area (float): área del contorno, en píxeles cuadrados.
        bbox (tuple[int, int, int, int]): caja alineada con los ejes (x, y, ancho, alto),
            con (x, y) la esquina superior izquierda.
        angle (float): orientación en grados según cv2.minAreaRect (ver find_blobs).
        label (str): nombre del color o de la clase.
    """

    cx: float
    cy: float
    area: float
    bbox: tuple[int, int, int, int]
    angle: float
    label: str = ""


def color_mask(bgr: np.ndarray, color: str, kernel: int = 5) -> np.ndarray:
    """Máscara binaria de un color (255 donde está el color, 0 en el resto), limpiada con apertura y cierre.

    bgr: imagen BGR uint8. color: una clave de HSV_RANGES.
    kernel: lado en píxeles del elemento estructurante cuadrado. Mejor impar
    (así tiene un píxel central). Más grande limpia más pero se come detalles.
    """
    # Flujo: BGR -> HSV -> umbral por rango -> apertura -> cierre -> máscara limpia.
    #
    # Convierte de BGR a HSV. Por qué HSV y no BGR/RGB: en BGR, un rojo a la sombra y
    # el mismo rojo al sol tienen los tres canales distintos, así que el rango tendría
    # que ser enorme y se colarían otros colores. En HSV el tono (H) apenas cambia con
    # la luz, que se va casi toda a V. Es lo que hacen casi todos los tutoriales.
    # Alternativas: espacio LAB (cv2.COLOR_BGR2LAB, más uniforme para la vista humana,
    # se usa cuando HSV falla con colores poco saturados) o umbral directo en BGR
    # (solo vale con luz muy controlada). Si en otro sitio ves COLOR_RGB2HSV, es porque
    # la imagen venía en RGB (por ejemplo de matplotlib o PIL). Con cv_bridge y "bgr8" es BGR.
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    # Máscara vacía del mismo alto y ancho que la imagen. shape[:2] = (alto, ancho),
    # sin el tercer eje de canales. np.uint8 es el tipo que esperan las funciones de máscara.
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in HSV_RANGES[color]:
        # cv2.inRange(imagen, mínimo, máximo): 255 en los píxeles cuyos 3 canales están
        # dentro de [mínimo, máximo] (ambos extremos incluidos), 0 en el resto.
        # |= es un OR bit a bit en el sitio: une los dos rangos del rojo.
        mask |= cv2.inRange(hsv, low, high)
    # Elemento estructurante: matriz kernel x kernel de unos (un cuadrado lleno).
    # Define la "vecindad" que miran la erosión y la dilatación.
    # Alternativa habitual: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel, kernel)),
    # un disco, que redondea menos las esquinas raras. Para limpiar ruido da casi igual.
    k = np.ones((kernel, kernel), np.uint8)
    # Por qué apertura antes que cierre: primero se quita el ruido suelto del fondo. Si se
    # cerrara antes, la dilatación del cierre juntaría puntitos de ruido vecinos en manchas
    # más grandes que la apertura ya no podría borrar. El orden inverso sirve cuando lo que
    # sobra son agujeros y no ruido. En tutoriales antiguos verás la misma idea escrita a
    # mano con cv2.erode(mask, k, iterations=1) seguido de cv2.dilate(...), que es lo mismo
    # que MORPH_OPEN (y dilate + erode es MORPH_CLOSE).
    # cv2.morphologyEx(imagen, operación, elemento).
    # MORPH_OPEN = erosión y luego dilatación. Borra puntitos blancos sueltos (ruido)
    # más pequeños que el elemento y deja casi igual los objetos grandes.
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    # MORPH_CLOSE = dilatación y luego erosión. Rellena agujeros negros pequeños
    # dentro del objeto (brillos, reflejos) sin hacerlo crecer.
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)


def find_blobs(mask: np.ndarray, min_area: float = 200.0, label: str = "") -> list[Detection]:
    """Detecciones a partir de una máscara binaria, de mayor a menor área.

    mask: imagen uint8 de un canal (0 y 255). min_area: área mínima en píxeles
    cuadrados para descartar ruido. label: texto que se copia en cada Detection.
    """
    # cv2.findContours(máscara, modo, método) devuelve (contornos, jerarquía) en OpenCV 4.
    # (En OpenCV 3 devolvía tres valores, por eso a veces verás `_, contours, _`.)
    #   RETR_EXTERNAL: solo los contornos exteriores. Los agujeros de dentro de un objeto
    #     no salen como contornos aparte. La jerarquía (quién está dentro de quién) no se usa.
    #   CHAIN_APPROX_SIMPLE: comprime los tramos rectos horizontales, verticales y diagonales
    #     y guarda solo sus extremos (un rectángulo queda en 4 puntos). CHAIN_APPROX_NONE
    #     guardaría todos los píxeles del borde.
    # Cada contorno es un array int32 de forma (N, 1, 2) con puntos (x, y).
    # Alternativa: cv2.connectedComponentsWithStats(mask) da de una vez área, caja y
    # centroide de cada mancha (más rápido), pero no da el contorno, que hace falta para
    # minAreaRect, la forma o dibujar el borde. Por eso aquí se usan contornos.
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in contours:
        # Área encerrada por el polígono del contorno (fórmula de Green), en píxeles cuadrados.
        # Ojo: es algo menor que el número de píxeles blancos, porque el polígono pasa por
        # los centros de los píxeles del borde (un rectángulo de 41x21 píxeles da 800, no 861).
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        # Momentos de imagen del contorno, un diccionario. m00 es el área, m10 la suma de las x
        # y m01 la suma de las y. El centroide es (m10/m00, m01/m00).
        # Por qué el centroide y no el centro de la caja (x + w/2, y + h/2), que verás en
        # muchos tutoriales: el centroide es el "centro de masas" de la forma y no se
        # desplaza con salientes finos ni con objetos girados. Para un objeto simétrico dan igual.
        m = cv2.moments(c)
        if m["m00"] == 0:  # contorno degenerado (una línea): evitaría dividir entre cero
            continue
        # cv2.minAreaRect(contorno) devuelve ((centro_x, centro_y), (ancho, alto), ángulo):
        # el rectángulo girado más pequeño que contiene el contorno. Aquí solo se usa el ángulo,
        # en grados. Su rango depende de la versión: en OpenCV >= 4.5.1 (Humble trae 4.5.4)
        # va de (0, 90], y una caja alineada con los ejes da 90. En versiones viejas iba de [-90, 0).
        # Como ancho y alto pueden salir intercambiados, el ángulo es ambiguo cada 90 grados.
        (_, _), (_, _), angle = cv2.minAreaRect(c)
        out.append(
            Detection(
                cx=m["m10"] / m["m00"],  # centroide x en píxeles
                cy=m["m01"] / m["m00"],  # centroide y en píxeles
                area=area,
                # cv2.boundingRect(contorno): caja recta (sin girar) más pequeña, (x, y, ancho, alto), enteros.
                bbox=cv2.boundingRect(c),
                angle=angle,
                label=label,
            )
        )
    # reverse=True ordena de mayor a menor área: la primera detección es la más grande.
    return sorted(out, key=lambda d: d.area, reverse=True)


def detect_colors(bgr: np.ndarray, colors=("red", "green", "blue"), min_area: float = 200.0) -> list[Detection]:
    """Detecciones de varios colores a la vez (una máscara por color). Ordenadas por color, no por área."""
    dets = []
    for color in colors:
        dets += find_blobs(color_mask(bgr, color), min_area, label=color)
    return dets


def draw_detections(bgr: np.ndarray, dets: list[Detection]) -> np.ndarray:
    """Copia de la imagen con cajas, centros y etiquetas dibujados (para depurar o publicar en un topic de debug)."""
    # Las funciones de dibujo de OpenCV pintan encima de la imagen que reciben.
    # Se trabaja sobre una copia para no ensuciar la original.
    img = bgr.copy()
    for d in dets:
        x, y, w, h = d.bbox
        # cv2.rectangle(imagen, esquina1, esquina2, color BGR, grosor en píxeles).
        # (0, 255, 0) es verde porque el orden es B, G, R.
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        # cv2.circle(imagen, centro, radio, color, grosor). Grosor -1 = círculo relleno.
        # El centro tiene que ser de enteros, por eso int().
        cv2.circle(img, (int(d.cx), int(d.cy)), 4, (0, 0, 255), -1)
        # cv2.putText(imagen, texto, origen, fuente, escala, color, grosor).
        # El origen es la esquina INFERIOR izquierda del texto. Se pone 5 px encima de la caja,
        # y max(..., 10) evita que se salga por arriba si la caja toca el borde superior.
        # FONT_HERSHEY_SIMPLEX es la fuente sencilla de siempre. 0.5 es la escala (la mitad del tamaño base).
        cv2.putText(img, f"{d.label} ({d.cx:.0f},{d.cy:.0f})", (x, max(y - 5, 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return img


def median_depth(depth: np.ndarray, bbox: tuple[int, int, int, int], valid=(1, 10000)) -> float | None:
    """Mediana de la profundidad en la mitad central de una caja, ignorando ceros y valores fuera de rango.

    depth: imagen de profundidad alineada con la de color (mismo tamaño y mismos píxeles).
    bbox: (x, y, ancho, alto) en píxeles.
    valid: (mínimo, máximo), ambos excluidos, en las MISMAS unidades que la imagen.
    El valor por defecto (1, 10000) está pensado para profundidad en milímetros
    (codificación 16UC1, la habitual en cámaras RealSense y similares). Si tu imagen
    es 32FC1 (metros, float), cambia valid, por ejemplo a (0.1, 10.0), o lo filtrará todo.
    Devuelve la mediana en esas unidades, o None si no queda ningún píxel válido.
    """
    x, y, w, h = bbox
    # Recorte de la parte central: de 1/4 a 3/4 en cada eje. El borde de la caja suele
    # incluir fondo, y la mitad central es casi seguro el objeto.
    # Ojo al orden: el array se indexa [filas (y), columnas (x)]. // es división entera.
    roi = depth[y + h // 4: y + 3 * h // 4, x + w // 4: x + 3 * w // 4]
    # Indexado con máscara booleana: se queda con los valores que cumplen las dos condiciones
    # (& es el Y elemento a elemento de NumPy, los paréntesis son obligatorios).
    # El 0 significa "sin medida" en las cámaras de profundidad, y lo quita el mínimo.
    vals = roi[(roi > valid[0]) & (roi < valid[1])]
    # Por qué mediana y no media: si un 20 % de los píxeles son fondo a 3 m y el resto
    # objeto a 0.5 m, la media sale en 1 m (un sitio donde no hay nada), y la mediana
    # sigue en 0.5 m. La mediana ignora los valores extremos mientras sean menos de la mitad.
    # Alternativas: el valor de un solo píxel central (depth[cy, cx], el de muchos tutoriales,
    # muy sensible a agujeros con 0) o un percentil bajo (np.percentile(vals, 10)) si quieres
    # la cara más cercana del objeto.
    # vals.size es el número de elementos. float() convierte el escalar de NumPy a float de Python.
    return float(np.median(vals)) if vals.size else None


def pixel_to_3d(u: float, v: float, z: float, fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    """Retroproyección pinhole de un píxel al frame óptico de la cámara (x derecha, y abajo, z hacia delante).

    u, v: columna y fila del píxel. z: profundidad de ese píxel (distancia a lo largo del eje
    óptico, no distancia en línea recta). fx, fy: distancias focales en píxeles.
    cx, cy: punto principal (centro óptico) en píxeles. Los cuatro salen de CameraInfo.k.
    Devuelve [X, Y, Z] en las mismas unidades que z (si z va en metros, el punto va en metros).

    Es el modelo de proyección u = fx * X / Z + cx despejado para X (igual para v e Y).
    El frame óptico (sufijo _optical_frame en ROS) NO es el frame de la cámara de REP 103
    (x delante, y izquierda, z arriba). Para pasar de uno a otro, usa tf2.

    Por qué a mano: es una línea y se ve la fórmula. Alternativas que verás en otros sitios:
    image_geometry.PinholeCameraModel (paquete de ROS, fromCameraInfo(msg) y luego
    projectPixelTo3dRay((u, v)), que da un rayo unitario que hay que escalar para que su z
    sea la profundidad), o depth_image_proc, que convierte la imagen de profundidad entera
    en una nube de puntos. Ojo: esta fórmula supone píxel sin distorsión (imagen rectificada,
    topic image_rect). Con distorsión fuerte, antes pasa el píxel por cv2.undistortPoints.
    """
    return np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])


def intrinsics_from_camera_info(k) -> tuple[float, float, float, float]:
    """(fx, fy, cx, cy) a partir de CameraInfo.k, un array de 9 valores.

    k es la matriz 3x3 de la cámara guardada por filas:
        [fx  0 cx]
        [ 0 fy cy]   ->  k = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        [ 0  0  1]
    Por eso fx es k[0], cx es k[2], fy es k[4] y cy es k[5]. Todo en píxeles.
    """
    return k[0], k[4], k[2], k[5]


def plane_homography(pixel_pts, world_pts) -> np.ndarray:
    """Homografía que lleva píxeles de la imagen a coordenadas de un plano (una mesa, el suelo).

    pixel_pts: lista de (u, v) en píxeles. world_pts: los mismos puntos en el plano, (x, y)
    en las unidades que quieras (metros, por ejemplo). Hacen falta 4 pares o más, y no tres
    en línea. Solo vale para puntos que están EN ese plano (un objeto alto saldrá desplazado).
    """
    # cv2.findHomography(puntos_origen, puntos_destino) devuelve (H, máscara).
    # H es la matriz 3x3 que cumple [x, y, 1]^T proporcional a H @ [u, v, 1]^T.
    # Sin tercer argumento usa el método 0: mínimos cuadrados con todos los puntos
    # (con exactamente 4, la solución es exacta). Con cv2.RANSAC ignoraría puntos erróneos.
    # La máscara dice qué puntos se usaron, y aquí se descarta con _.
    # Ojo: si los puntos son degenerados devuelve H = None.
    # Alternativa: cv2.getPerspectiveTransform(src, dst), que exige exactamente 4 puntos y es
    # la que sale en los tutoriales de "vista de pájaro". findHomography acepta 4 o más y,
    # con más puntos, reparte el error de medida, así que es más robusta.
    # Por qué homografía y no pixel_to_3d: no necesita profundidad ni intrínsecos, solo
    # cuatro puntos conocidos en la mesa. A cambio, solo vale sobre ese plano.
    # np.asarray(..., np.float32) convierte las listas al tipo que acepta OpenCV.
    H, _ = cv2.findHomography(np.asarray(pixel_pts, np.float32), np.asarray(world_pts, np.float32))
    return H


def pixel_to_plane(H: np.ndarray, u: float, v: float) -> np.ndarray:
    """Coordenadas (x, y) en el plano de un píxel (u, v), usando la homografía de plane_homography."""
    # cv2.perspectiveTransform(puntos, H) exige los puntos con forma (1, N, 2) o (N, 1, 2) y
    # tipo float. Por eso el punto suelto se mete en [[[u, v]]], forma (1, 1, 2).
    # Por dentro multiplica H por [u, v, 1] y divide entre la tercera componente.
    # [0, 0] saca el único punto del resultado (1, 1, 2) como un array [x, y].
    return cv2.perspectiveTransform(np.array([[[u, v]]], np.float32), H)[0, 0]


def detect_aruco(gray: np.ndarray, dictionary=cv2.aruco.DICT_4X4_50):
    """Esquinas e ids de los marcadores ArUco de una imagen, con la API vieja y la nueva de OpenCV.

    gray: imagen en escala de grises (también acepta BGR). dictionary: la familia de marcadores.
    DICT_4X4_50 significa 4x4 bits de datos por marcador e ids del 0 al 49. Tiene que ser
    la misma familia con la que se imprimieron. Diccionarios pequeños confunden menos.

    OpenCV >= 4.7 tiene cv2.aruco.ArucoDetector. Las versiones anteriores (la 4.5.4 que
    traen Ubuntu 22.04 y ROS 2 Humble) solo tienen cv2.aruco.detectMarkers.

    Devuelve (corners, ids):
        corners: tupla con un array por marcador, de forma (1, 4, 2), con las esquinas en
            píxeles en el orden superior izquierda, superior derecha, inferior derecha,
            inferior izquierda (vistas en el marcador, no en la imagen: si el marcador está
            girado, la "superior izquierda" puede estar en cualquier sitio de la imagen).
        ids: array (N, 1) de enteros, o None si no hay ninguno. Usa ids.ravel() para tener una lista plana.
    """
    # Carga una de las familias de marcadores que trae OpenCV.
    # En tutoriales antiguos verás cv2.aruco.Dictionary_get(...), el nombre viejo de lo mismo
    # (desaparece en 4.7). getPredefinedDictionary existe en las dos versiones.
    d = cv2.aruco.getPredefinedDictionary(dictionary)
    # hasattr comprueba si existe la API nueva sin tener que mirar números de versión.
    if hasattr(cv2.aruco, "ArucoDetector"):
        # API nueva: se crea un detector (diccionario, parámetros por defecto) y se le pasa la imagen.
        # El tercer valor devuelto son los candidatos rechazados, que aquí no se usan.
        corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
    else:
        # API vieja (Humble): función suelta (imagen, diccionario, parámetros).
        # DetectorParameters_create() crea los parámetros por defecto en esa versión.
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=cv2.aruco.DetectorParameters_create())
    return corners, ids


def aruco_marker_image(marker_id: int, side_px: int, dictionary=cv2.aruco.DICT_4X4_50) -> np.ndarray:
    """Imagen en grises de un marcador (para tests o para imprimirlo). Funciona en OpenCV viejo y nuevo.

    marker_id: id dentro del diccionario (0 a 49 en DICT_4X4_50). side_px: lado de la imagen en píxeles.
    Al imprimirlo, deja un margen blanco alrededor: sin borde blanco el detector no lo encuentra.
    """
    d = cv2.aruco.getPredefinedDictionary(dictionary)
    if hasattr(cv2.aruco, "generateImageMarker"):
        # API nueva: (diccionario, id, lado en píxeles).
        return cv2.aruco.generateImageMarker(d, marker_id, side_px)
    # API vieja, mismos argumentos.
    return cv2.aruco.drawMarker(d, marker_id, side_px)


def marker_object_points(side: float) -> np.ndarray:
    """Esquinas 3D de un marcador cuadrado de lado `side` metros, en el orden en que las da ArUco.

    El origen está en el centro del marcador, x a la derecha, y hacia arriba, z saliendo
    del marcador hacia la cámara. Las esquinas, todas con z = 0:
    superior izquierda, superior derecha, inferior derecha, inferior izquierda =
    (-s/2, s/2), (s/2, s/2), (s/2, -s/2), (-s/2, -s/2).
    Este orden es el que exige SOLVEPNP_IPPE_SQUARE. Con el signo de y al revés la
    rotación sale girada 180 grados, y IPPE_SQUARE devuelve una distancia errónea.
    `side` es el lado del cuadrado negro (sin el margen blanco), y la pose sale en sus unidades.
    """
    h = side / 2
    # float64 porque solvePnP trabaja en doble precisión.
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)


def marker_pose(corners, side: float, K, dist=None):
    """(ok, rvec, tvec) de un marcador cuadrado en el frame óptico de la cámara. tvec en metros.

    corners: las 4 esquinas en la imagen de UN marcador (cualquier forma que se pueda
        convertir a (4, 2), por ejemplo corners[i] de detect_aruco).
    side: lado del marcador en metros.
    K: matriz 3x3 de la cámara (CameraInfo.k, sirve la lista de 9 valores).
    dist: coeficientes de distorsión (CameraInfo.d) o None si la imagen ya está rectificada.

    rvec: vector de rotación (eje de giro multiplicado por el ángulo en radianes, la
        representación de Rodrigues). tvec: posición del centro del marcador vista desde
        la cámara (x derecha, y abajo, z delante). Juntos llevan puntos del frame del
        marcador al de la cámara: p_cam = R(rvec) @ p_marcador + tvec.
    """
    # reshape(4, 2): 4 puntos de (u, v), quite la forma que traiga (por ejemplo (1, 4, 2)).
    img = np.asarray(corners, np.float64).reshape(4, 2)
    K = np.asarray(K, np.float64).reshape(3, 3)
    # Sin distorsión se pasan 5 ceros (k1, k2, p1, p2, k3, el modelo plumb_bob de ROS).
    # Si CameraInfo.d llega vacío también se trata como sin distorsión.
    dist = np.zeros(5) if dist is None or len(dist) == 0 else np.asarray(dist, np.float64)
    obj = marker_object_points(side)
    # cv2.solvePnP(puntos_3d, puntos_2d, K, distorsión, flags=método) devuelve (ok, rvec, tvec):
    # la pose del objeto que hace que sus puntos 3D se proyecten en esos píxeles.
    # SOLVEPNP_IPPE_SQUARE es un método específico para 4 puntos de un cuadrado plano,
    # rápido y preciso, pero exige el orden de marker_object_points.
    # Por qué IPPE_SQUARE: es una solución analítica (sin iterar ni partir de una suposición
    # inicial), pensada justo para marcadores cuadrados. La alternativa que sale en casi todos
    # los tutoriales es cv2.aruco.estimatePoseSingleMarkers(corners, side, K, dist), que en
    # 4.5.4 funciona, pero desde 4.7 está marcada como obsoleta (su documentación remite a
    # solvePnP) y en muchas instalaciones nuevas ya no existe. Por dentro también usa solvePnP.
    # SOLVEPNP_ITERATIVE es el método general por defecto: vale para cualquier objeto, pero
    # con 4 puntos coplanares a veces cae en la solución "espejo" (el marcador girado al revés).
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    # IPPE_SQUARE puede devolver NaN con ok=True cuando el marcador se ve exactamente de frente.
    # Una pose con NaN luego rompe tf2 (LinAlgError). En ese caso se reintenta con ITERATIVE
    # (Levenberg-Marquardt, el método general por defecto).
    # np.isfinite da False para NaN e infinito, y np.all exige que lo sean todos los valores.
    if not (ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    ok = bool(ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)))
    # solvePnP devuelve rvec y tvec con forma (3, 1). ravel() los aplana a (3,).
    return ok, rvec.ravel(), tvec.ravel()


def rvec_to_quaternion(rvec) -> tuple[float, float, float, float]:
    """Cuaternión (x, y, z, w) a partir de un vector de rotación de OpenCV (eje por ángulo).

    Es el orden de geometry_msgs/Quaternion. Fórmula: con ángulo theta = |rvec| (radianes)
    y eje unitario a = rvec / theta, q = (a * sin(theta/2), cos(theta/2)).
    Alternativas equivalentes que verás en otros sitios: cv2.Rodrigues(rvec) da la matriz 3x3
    y de ahí se saca el cuaternión (con tf_transformations.quaternion_from_matrix, que pide
    una 4x4), o scipy.spatial.transform.Rotation.from_rotvec(rvec).as_quat(), que ya da el
    orden (x, y, z, w). Aquí va a mano para no depender de SciPy ni de tf_transformations
    (este último no viene instalado por defecto en Humble).
    """
    rvec = np.asarray(rvec, float).ravel()
    # np.linalg.norm de un vector = su longitud euclídea, que aquí es el ángulo girado en radianes.
    angle = float(np.linalg.norm(rvec))
    if angle < 1e-12:  # sin giro: cuaternión identidad (evita dividir entre cero al sacar el eje)
        return 0.0, 0.0, 0.0, 1.0
    axis = rvec / angle  # eje de giro unitario
    s = math.sin(angle / 2)
    return float(axis[0] * s), float(axis[1] * s), float(axis[2] * s), math.cos(angle / 2)


def shape_name(contour) -> str:
    """Forma aproximada según el número de vértices del polígono simplificado.

    Devuelve "triangle", "square", "rectangle", "circle" o "polygonN".
    """
    # cv2.arcLength(contorno, cerrado): perímetro en píxeles. True = contorno cerrado
    # (suma también el tramo del último punto al primero).
    peri = cv2.arcLength(contour, True)
    # cv2.approxPolyDP(contorno, epsilon, cerrado): simplifica el contorno a un polígono con
    # menos vértices (algoritmo de Douglas-Peucker). epsilon es la distancia máxima en píxeles
    # entre el contorno original y el polígono. 4 % del perímetro es el valor clásico: menos
    # da demasiados vértices en bordes ruidosos, más convierte formas distintas en triángulos.
    n = len(cv2.approxPolyDP(contour, 0.04 * peri, True))
    if n == 3:
        return "triangle"
    if n == 4:
        _, _, w, h = cv2.boundingRect(contour)
        # Relación de aspecto ancho/alto cercana a 1 = cuadrado. float() evita la división entera.
        # Ojo: con la caja recta, un rectángulo girado 45 grados puede parecer cuadrado.
        return "square" if 0.9 <= w / float(h) <= 1.1 else "rectangle"
    area = cv2.contourArea(contour)
    # Circularidad = 4 * pi * área / perímetro^2. Vale 1 en un círculo perfecto y menos en
    # cualquier otra forma (un cuadrado da 0.785). No tiene unidades (px^2 / px^2).
    circularity = 4 * math.pi * area / (peri * peri) if peri else 0
    return "circle" if circularity > 0.8 else f"polygon{n}"


def match_template(gray: np.ndarray, template: np.ndarray, threshold: float = 0.8):
    """Esquinas superiores izquierdas (x, y) y puntuaciones donde la plantilla encaja por encima del umbral.

    gray y template: imágenes del mismo tipo (por ejemplo las dos en grises uint8).
    threshold: puntuación mínima entre -1 y 1. No aguanta cambios de escala ni giros.
    Los aciertos vecinos del mismo objeto se juntan con NMS.
    Devuelve una lista de ((x, y), puntuación), de mejor a peor.
    """
    # cv2.matchTemplate(imagen, plantilla, método) desliza la plantilla por toda la imagen y
    # da un mapa de puntuaciones de tamaño (H - h + 1, W - w + 1). El valor en [y, x] es
    # la puntuación con la esquina superior izquierda de la plantilla en (x, y).
    # TM_CCOEFF_NORMED: correlación normalizada restando la media, entre -1 y 1 (1 = idéntico).
    # Al normalizar aguanta cambios de brillo y contraste uniformes.
    # Alternativas: TM_SQDIFF / TM_SQDIFF_NORMED (diferencia al cuadrado, donde el MEJOR es
    # el MÍNIMO, cuidado al copiar de otros sitios) y TM_CCORR_NORMED (sin restar la media,
    # se engaña con zonas muy brillantes). Muchos tutoriales usan cv2.minMaxLoc(res) para
    # quedarse con el único mejor acierto. Aquí se usa un umbral para encontrar varios objetos.
    res = cv2.matchTemplate(gray, template, cv2.TM_CCOEFF_NORMED)
    # np.where(condición) da los índices donde se cumple, como (filas, columnas) = (ys, xs).
    ys, xs = np.where(res >= threshold)
    th, tw = template.shape[:2]  # alto y ancho de la plantilla
    # Cajas (x1, y1, x2, y2) de cada acierto. int() pasa los enteros de NumPy a Python.
    boxes = [(int(x), int(y), int(x) + tw, int(y) + th) for x, y in zip(xs, ys)]
    scores = [float(res[y, x]) for x, y in zip(xs, ys)]  # res se indexa [fila, columna]
    # Un objeto da muchos aciertos en píxeles vecinos. NMS deja el mejor de cada grupo
    # (0.3 = solape IoU a partir del cual dos cajas se consideran el mismo objeto).
    keep = nms(boxes, scores, threshold, 0.3)
    return [((boxes[i][0], boxes[i][1]), scores[i]) for i in keep]


def nms(boxes_xyxy, scores, score_threshold: float = 0.5, iou_threshold: float = 0.45) -> list[int]:
    """Índices que sobreviven a la supresión de no máximos (NMS). Cajas (x1, y1, x2, y2) en píxeles.

    NMS: se ordena por puntuación, se coge la mejor y se descartan las que se solapan con
    ella más que iou_threshold, y así sucesivamente. Lo usa cualquier detector (YOLO incluido).
    score_threshold: descarta antes las cajas con puntuación menor.
    Devuelve los índices conservados, de mayor a menor puntuación.

    Por qué cv2.dnn.NMSBoxes: ya viene con OpenCV y está probada. Alternativas: escribirla a
    mano con iou() (un bucle de diez líneas, típico en entrevistas) o torchvision.ops.nms
    si ya usas PyTorch.
    """
    if len(boxes_xyxy) == 0:
        return []
    # cv2.dnn.NMSBoxes quiere las cajas como (x, y, ancho, alto), no como dos esquinas, y en float.
    xywh = [[float(x1), float(y1), float(x2 - x1), float(y2 - y1)] for x1, y1, x2, y2 in boxes_xyxy]
    # cv2.dnn.NMSBoxes(cajas, puntuaciones, umbral_puntuación, umbral_IoU) devuelve los índices conservados.
    idx = cv2.dnn.NMSBoxes(xywh, [float(s) for s in scores], score_threshold, iou_threshold)
    # Según la versión de OpenCV, idx sale con forma (N,), (N, 1) o como tupla vacía.
    # np.asarray(...).ravel() lo deja siempre plano y tolist() lo pasa a enteros de Python.
    return sorted(np.asarray(idx).ravel().tolist(), key=lambda i: -scores[i])


def iou(a, b) -> float:
    """Intersección sobre unión de dos cajas (x1, y1, x2, y2). 0 = no se tocan, 1 = idénticas."""
    # Ancho y alto del rectángulo de intersección. max(0, ...) lo deja en 0 si no se solapan.
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    # Área de la unión = área de a + área de b - intersección (si no, se contaría dos veces).
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0
