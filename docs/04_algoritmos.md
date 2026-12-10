# Algoritmos · chuleta

Funciones listas y probadas en [`snippets/algo_utils.py`](../snippets/algo_utils.py).
Pensado para lo típico entre "detecto objetos" y "le digo al robot qué hacer".
El control (PID, máquina de estados, servoing, watchdog, Kalman) está en [05_control.md](05_control.md).

## Transformaciones de coordenadas

Matriz homogénea 4×4 (rotación R + traslación t). Para pasar un punto del marco de la cámara al de la base:

```python
T_base_cam = make_transform(R, t)          # pose de la cámara expresada en la base
p_base = apply_transform(T_base_cam, p_cam)
T_cam_base = invert_transform(T_base_cam)  # la inversa: R^T y -R^T t
```

En 2D (planos, cintas): `rot2d(theta) @ p + t`. Ojo con grados y radianes (`np.deg2rad`).

## Elegir qué objeto coger primero

Criterios típicos, de más simple a más elaborado:

1. **El más cercano** al robot o a la posición actual (`nearest_first`).
2. **Por orden** de llegada en la cinta (el que va a salir antes del campo de visión).
3. **Por prioridad** (tipo, tamaño o color) y desempate por distancia.
4. **Ruta corta** para visitar todos: vecino más cercano encadenado (`greedy_route`). No es óptimo, pero es rápido y suficiente.

## Asignar detecciones (n objetos a n destinos o robots)

```python
from scipy.optimize import linear_sum_assignment
cost = np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2)
rows, cols = linear_sum_assignment(cost)
```

Sin scipy: `greedy_assignment` (coge la pareja más barata, repite). Explica que no es óptimo.

## Seguir objetos entre frames (tracking)

`CentroidTracker`: asocia cada detección nueva al track más cercano si está a menos de `max_dist` píxeles. Si un track pasa más de `max_missed` frames seguidos sin detección, se borra. Suficiente para objetos en una cinta.

## Planificación en una rejilla (A*)

`astar(grid, start, goal)` con 4 vecinos y heurística Manhattan. `grid[r][c] == 1` es obstáculo. Devuelve la lista de celdas o `None`.

## Empaquetar o colocar (estilo paletizado)

Si te piden colocar cajas en un área:

1. **Ordenar** primero las grandes (área de mayor a menor).
2. **Candidatos**: esquina de origen y posiciones pegadas a las cajas ya colocadas.
3. **Comprobar** que cabe (límites) y que no choca (solapamiento de rectángulos).
4. **Elegir** el candidato con mejor puntuación (más abajo, más cerca del origen).

`place_rectangles` hace exactamente eso en 2D.

## Filtrar ruido de medidas

- **Media móvil** de las últimas N posiciones.
- **Filtro exponencial**: `x = alpha * nuevo + (1 - alpha) * x` (alpha 0,2 a 0,5).
- **Mediana** si hay valores atípicos.
- **Kalman de velocidad constante** (`KalmanCV2D` en [`control_utils.py`](../snippets/control_utils.py)) si el objeto se mueve y a veces se pierde. Predice dónde estará y corrige con cada medida.

## Tracking con predicción

Si los objetos se mueven rápido, asocia cada detección con la **posición predicha** (`última + velocidad · dt`) y no con la última vista. Con un `KalmanCV2D` por track: `predict(dt)` en cada frame, `update(z)` si hay detección asociada, y borra el track si lleva más de N frames solo prediciendo.

## Complejidad (por si preguntan)

- Vecino más cercano entre n puntos: O(n²) sin estructura, O(n log n) con KD-tree (`scipy.spatial.cKDTree`).
- A*: O(E log V) con cola de prioridad.
- Asignación húngara: O(n³).
- Colocación de rectángulos (`place_rectangles`): O(n² · c) con c candidatos por pieza. Es heurística (voraz), no garantiza el óptimo.
