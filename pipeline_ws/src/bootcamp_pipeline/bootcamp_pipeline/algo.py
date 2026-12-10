"""Algoritmos pequeños para el paso entre la detección y la acción (sin ROS).

Qué hace: transformaciones rígidas 2D y 3D, orden de visita de puntos, asignación
(qué detección va con qué objetivo), seguimiento de ids entre frames, A* en una
rejilla, colocación de rectángulos (paletizado) y suavizado exponencial.

Qué entra y qué sale: listas, tuplas y arrays de NumPy. Nada de mensajes de ROS.
Las unidades son las que le pases (metros, píxeles, celdas): ninguna función las
convierte. Los ángulos, en radianes.

Cómo se usa: impórtalo o copia la función que necesites. Hay una copia idéntica en
pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/algo.py (un test exige que sean
iguales, así que si cambias este archivo, cópialo allí).
"""

# Hace que las anotaciones de tipo no se evalúen al cargar el módulo (se guardan como texto).
# Así `dict[int, np.ndarray]` no da error en versiones de Python antiguas.
from __future__ import annotations

import heapq  # cola de prioridad (montículo de mínimos) sobre una lista normal
import math

import numpy as np

# --------------------------------------------------------------- transformaciones


def rot2d(theta: float) -> np.ndarray:
    """Matriz de rotación 2D de un ángulo theta en radianes (positivo = antihorario).

    R = [[cos, -sin], [sin, cos]]. R @ p gira el punto p alrededor del origen.
    """
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def rot_z(theta: float) -> np.ndarray:
    """Matriz 3x3 de rotación alrededor del eje Z, ángulo en radianes (el yaw de un robot en el suelo)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def make_transform(R: np.ndarray, t) -> np.ndarray:
    """Transformación homogénea 4x4 a partir de una rotación 3x3 y una traslación de 3 valores.

    T = [[R, t], [0 0 0 1]]. Si T es T_a_b (de b a a), T @ [p_b, 1] = [p_a, 1].
    """
    T = np.eye(4)        # matriz identidad 4x4 (la última fila ya queda [0, 0, 0, 1])
    T[:3, :3] = R        # bloque superior izquierdo 3x3: la rotación
    T[:3, 3] = t         # primeras 3 filas de la última columna: la traslación
    return T


def invert_transform(T: np.ndarray) -> np.ndarray:
    """Inversa de una transformación rígida: rotación R^T y traslación -R^T t.

    Más barata y más estable que np.linalg.inv, y aprovecha que la inversa de una
    rotación es su traspuesta. Si T es T_a_b, devuelve T_b_a.
    Por qué: si p_a = R p_b + t, despejando p_b = R^T p_a - R^T t.
    Alternativas: np.linalg.inv(T) (lo que verás en muchos sitios, da lo mismo salvo
    errores numéricos pequeños) o pedir directamente a tf2 la transformación en sentido
    contrario (lookup_transform con los frames intercambiados).
    """
    R, t = T[:3, :3], T[:3, 3]
    # .T es la traspuesta y @ el producto de matrices.
    return make_transform(R.T, -R.T @ t)


def apply_transform(T: np.ndarray, p) -> np.ndarray:
    """Aplica una transformación 4x4 a un punto 3D y devuelve el punto 3D resultante."""
    # np.append(p, 1.0) añade el 1 de coordenadas homogéneas: [x, y, z, 1].
    # Multiplicar por T gira y traslada a la vez. [:3] quita el 1 del resultado.
    return (T @ np.append(np.asarray(p, float), 1.0))[:3]


# --------------------------------------------------------------- orden de visita


def nearest_first(points, origin) -> list[int]:
    """Índices de los puntos ordenados por distancia al origen, del más cercano al más lejano."""
    # points (N, D) menos origin (D,): NumPy resta origin a cada fila (broadcasting).
    # np.linalg.norm(..., axis=1) calcula la norma euclídea de cada fila, así que d tiene N distancias.
    d = np.linalg.norm(np.asarray(points, float) - np.asarray(origin, float), axis=1)
    # np.argsort da los índices que ordenarían d. kind="stable" mantiene el orden original
    # cuando hay empates, para que el resultado sea siempre el mismo.
    return list(np.argsort(d, kind="stable"))


def greedy_route(points, start) -> list[int]:
    """Orden de visita yendo siempre al punto no visitado más cercano (vecino más próximo).

    Rápido y suele ser razonable, pero no es la ruta más corta (eso es el problema del viajante).
    """
    pts = np.asarray(points, float)
    left = set(range(len(pts)))  # índices que quedan por visitar
    cur = np.asarray(start, float)
    order = []
    while left:
        # min con key: el índice k cuya distancia a la posición actual es menor.
        i = min(left, key=lambda k: np.linalg.norm(pts[k] - cur))
        order.append(i)
        cur = pts[i]
        left.remove(i)
    return order


# --------------------------------------------------------------- asignación


def greedy_assignment(cost: np.ndarray) -> list[tuple[int, int]]:
    """Parejas (fila, columna) cogiendo cada vez la pareja libre más barata. No es óptimo.

    cost[i, j]: coste de asignar la fila i (por ejemplo un robot) a la columna j (una pieza).
    Cada fila y cada columna se usan como mucho una vez. Devuelve las parejas ordenadas.
    """
    cost = np.asarray(cost, float)
    pairs, used_r, used_c = [], set(), set()
    # np.argsort con axis=None aplana la matriz y ordena todos los valores de menor a mayor.
    # Devuelve índices planos: el elemento (r, c) tiene índice r * n_columnas + c.
    for flat in np.argsort(cost, axis=None):
        # divmod(índice, n_columnas) = (cociente, resto) = (fila, columna).
        # Es lo mismo que np.unravel_index(flat, cost.shape).
        r, c = divmod(int(flat), cost.shape[1])
        if r not in used_r and c not in used_c:
            pairs.append((r, c))
            used_r.add(r)
            used_c.add(c)
    return sorted(pairs)


def optimal_assignment(cost: np.ndarray) -> list[tuple[int, int]]:
    """Algoritmo húngaro con SciPy (minimiza el coste total). Si no hay SciPy, usa el voraz."""
    try:
        # Import dentro de la función para que el módulo cargue aunque SciPy no esté instalado.
        from scipy.optimize import linear_sum_assignment
    except ImportError:
        return greedy_assignment(cost)
    # linear_sum_assignment(cost) devuelve dos arrays (filas, columnas) con la asignación de
    # coste total mínimo. Admite matrices no cuadradas: entonces asigna min(filas, columnas) parejas.
    rows, cols = linear_sum_assignment(np.asarray(cost, float))
    # tolist() pasa los enteros de NumPy a int de Python, y zip los junta en parejas.
    return sorted(zip(rows.tolist(), cols.tolist()))


# --------------------------------------------------------------- seguimiento


class CentroidTracker:
    """Mantiene ids estables para las detecciones entre frames, emparejando por el centroide más cercano.

    max_dist: distancia máxima (en las unidades de los centroides, normalmente píxeles)
        para considerar que una detección es el mismo objeto que en el frame anterior.
    max_missed: frames seguidos sin ver un objeto antes de olvidar su id.
    El emparejamiento es voraz, pista a pista. Con objetos que se cruzan puede intercambiar ids.

    Flujo: el nodo llama a update() una vez por imagen con los centroides detectados.
    update() 1) empareja cada pista existente con la detección libre más cercana,
    2) da id nuevo a las detecciones sobrantes y 3) borra las pistas perdidas demasiado tiempo.
    Alternativas más serias: emparejar todo a la vez con optimal_assignment sobre una matriz
    de distancias (como hace SORT), y predecir la posición con KalmanCV2D antes de emparejar.
    """

    def __init__(self, max_dist: float = 50.0, max_missed: int = 5):
        self.max_dist = max_dist
        self.max_missed = max_missed
        self.tracks: dict[int, np.ndarray] = {}  # id -> última posición conocida
        self.missed: dict[int, int] = {}         # id -> frames seguidos sin verlo
        self._next = 0                           # siguiente id libre (nunca se reutilizan)

    def update(self, centroids) -> dict[int, np.ndarray]:
        """Empareja los centroides nuevos con las pistas, crea pistas nuevas y borra las viejas.

        centroids: lista de (x, y) de este frame. Devuelve una copia de {id: posición}.
        """
        pts = [np.asarray(c, float) for c in centroids]
        unmatched = set(range(len(pts)))  # detecciones aún sin pista
        # list(...) copia las claves porque el diccionario se modifica dentro del bucle.
        for tid in list(self.tracks):
            if not unmatched:  # no quedan detecciones: esta pista no se ha visto
                self.missed[tid] += 1
                continue
            # La detección libre más cercana a la última posición de esta pista.
            j = min(unmatched, key=lambda k: np.linalg.norm(pts[k] - self.tracks[tid]))
            if np.linalg.norm(pts[j] - self.tracks[tid]) <= self.max_dist:
                self.tracks[tid] = pts[j]
                self.missed[tid] = 0
                unmatched.remove(j)
            else:  # la más cercana está demasiado lejos: no es este objeto
                self.missed[tid] += 1
        # Las detecciones que nadie ha reclamado son objetos nuevos y reciben id nuevo.
        for j in sorted(unmatched):
            self.tracks[self._next] = pts[j]
            self.missed[self._next] = 0
            self._next += 1
        # Olvida las pistas que llevan demasiados frames sin verse.
        for tid in [t for t, m in self.missed.items() if m > self.max_missed]:
            del self.tracks[tid], self.missed[tid]
        return dict(self.tracks)


# --------------------------------------------------------------- planificación


def astar(grid, start, goal):
    """Camino más corto con 4 vecinos (arriba, abajo, izquierda, derecha) en una rejilla, o None.

    grid: lista de listas (o array) indexada grid[fila][columna], 0 = libre, 1 = obstáculo.
    start y goal: tuplas (fila, columna). Tienen que ser tuplas (no listas) porque se usan
    como claves de diccionario. Devuelve la lista de celdas de start a goal, ambas incluidas.
    Cada paso cuesta 1, así que la longitud del camino en pasos es len(camino) - 1.

    Idea: Dijkstra expande primero las celdas con menor coste acumulado g. A* expande las de
    menor f = g + h, con h una estimación de lo que falta, así que va directo hacia la meta
    y mira muchas menos celdas. Alternativas: con todos los pasos de coste 1, una búsqueda
    en anchura (BFS con collections.deque) da el mismo camino de igual longitud y es más
    simple. Con 8 vecinos (diagonales de coste raíz de 2) la heurística correcta sería la
    distancia octil o la euclídea, no la Manhattan. En otros sitios verás queue.PriorityQueue
    en vez de heapq: es lo mismo con bloqueos para hilos, más lento y sin ventaja aquí.
    """
    rows, cols = len(grid), len(grid[0])

    def h(p):
        # Heurística: distancia Manhattan (|dfila| + |dcolumna|) hasta la meta. Con 4 vecinos
        # y coste 1 nunca sobrestima, así que A* devuelve el camino óptimo.
        return abs(p[0] - goal[0]) + abs(p[1] - goal[1])

    # Cola de prioridad con tuplas (f, g, celda), con f = g + h. heapq saca siempre la tupla
    # menor, comparando primero f, luego g y luego la celda.
    open_set = [(h(start), 0, start)]
    came_from = {start: None}  # celda -> celda desde la que se llegó (para reconstruir el camino)
    g = {start: 0}             # celda -> coste del mejor camino conocido desde start
    while open_set:
        # heappop saca el elemento con menor f.
        _, cost, cur = heapq.heappop(open_set)
        if cur == goal:
            # Reconstruye el camino yendo hacia atrás por came_from y le da la vuelta.
            path = []
            while cur is not None:
                path.append(cur)
                cur = came_from[cur]
            return path[::-1]  # [::-1] invierte la lista
        # heapq no permite actualizar prioridades, así que una celda puede estar varias veces
        # en la cola. Si esta entrada es de un camino peor que el ya conocido, se ignora.
        if cost > g[cur]:
            continue
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):  # los 4 vecinos (dfila, dcolumna)
            nxt = (cur[0] + dr, cur[1] + dc)
            # Dentro de la rejilla y libre.
            if 0 <= nxt[0] < rows and 0 <= nxt[1] < cols and grid[nxt[0]][nxt[1]] == 0:
                ng = cost + 1  # coste de llegar al vecino por aquí
                # g.get(nxt, math.inf): infinito si aún no se conocía ningún camino a nxt.
                if ng < g.get(nxt, math.inf):
                    g[nxt] = ng
                    came_from[nxt] = cur
                    heapq.heappush(open_set, (ng + h(nxt), ng, nxt))
    return None  # la cola se vació sin llegar: no hay camino


# --------------------------------------------------------------- colocación


def rects_overlap(a, b) -> bool:
    """True si dos rectángulos (x, y, ancho, alto) se solapan con área mayor que cero.

    Se solapan si se cruzan en x Y en y. Tocarse por un borde no cuenta (desigualdades estrictas).
    """
    return a[0] < b[0] + b[2] and b[0] < a[0] + a[2] and a[1] < b[1] + b[3] and b[1] < a[1] + a[3]


def place_rectangles(sizes, area_w: float, area_h: float, allow_rotation: bool = True):
    """Colocación 2D voraz: primero el más grande, probando en el origen y junto a las cajas ya puestas.

    sizes: lista de (ancho, alto) de cada caja. area_w, area_h: tamaño de la zona (palé),
    en las mismas unidades. allow_rotation: permite girar la caja 90 grados.
    Devuelve una lista de (índice, x, y, ancho, alto) de las cajas colocadas, con (x, y) la
    esquina de menor x e y, y una lista con los índices de las que no cupieron.
    Es una heurística: no garantiza meter el máximo posible.
    """
    # Índices ordenados por área (ancho * alto) de mayor a menor.
    order = sorted(range(len(sizes)), key=lambda i: sizes[i][0] * sizes[i][1], reverse=True)
    placed, unplaced = [], []
    for i in order:
        w0, h0 = sizes[i]
        # Orientaciones a probar: la original y, si se permite y la caja no es cuadrada, la girada.
        options = [(w0, h0)] + ([(h0, w0)] if allow_rotation and w0 != h0 else [])
        # Posiciones candidatas: el origen y, por cada caja puesta, a su derecha y encima de ella.
        candidates = {(0.0, 0.0)}
        for _, x, y, w, h in placed:
            candidates |= {(x + w, y), (x, y + h)}  # |= une conjuntos
        best = None
        for x, y in candidates:
            for w, h in options:
                r = (x, y, w, h)
                if x + w > area_w or y + h > area_h:  # se sale de la zona
                    continue
                if any(rects_overlap(r, p[1:]) for p in placed):  # p[1:] quita el índice
                    continue
                key = (y, x)  # primero la fila más baja, luego la más cercana al origen
                # Las tuplas se comparan elemento a elemento, así que gana la menor y, y a igual y, la menor x.
                if best is None or key < best[0]:
                    best = (key, r)
        if best is None:
            unplaced.append(i)
        else:
            placed.append((i, *best[1]))  # *best[1] desempaqueta (x, y, w, h) dentro de la tupla
    return placed, unplaced


# --------------------------------------------------------------- suavizado


class ExpFilter:
    """Suavizado exponencial de una medida (escalar o vector): valor = alpha * nuevo + (1 - alpha) * anterior.

    alpha entre 0 y 1 es el peso de la medida nueva. Cerca de 1 sigue rápido pero deja pasar
    ruido. Cerca de 0 suaviza mucho pero va con retraso.
    Por qué este y no una media móvil de las últimas N medidas: no guarda historial (un solo
    valor), y las medidas viejas pesan cada vez menos en vez de caer de golpe. Si el objeto
    se mueve con velocidad, KalmanCV2D (en control_utils) sigue mejor porque modela esa velocidad.
    """

    def __init__(self, alpha: float = 0.3):
        self.alpha = alpha
        self.value = None  # None hasta la primera medida

    def update(self, x) -> np.ndarray:
        """Mete una medida y devuelve el valor suavizado."""
        x = np.asarray(x, float)
        # La primera medida se toma tal cual. Así no arranca desde cero.
        self.value = x if self.value is None else self.alpha * x + (1 - self.alpha) * self.value
        return self.value
