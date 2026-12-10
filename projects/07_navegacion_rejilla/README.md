[← Índice de proyectos](../README.md) · [← Anterior: 06 Paletizado](../06_paletizado/)

# 07 · Navegación en rejilla: mapa desde el techo, A* y pure pursuit

> Convertir una imagen cenital en un mapa de ocupación, planificar con A* un camino sin choques hasta una caja verde y seguirlo en lazo cerrado, replanificando cuando aparece un obstáculo nuevo.

![Trayectoria real en lazo cerrado sobre el mapa](img/07_trayectoria.png)

## El enunciado

> Un robot diferencial está en una esquina de una nave con pasillos formados por cajas grises. Una cámara de techo da una imagen cenital de toda la zona. En algún sitio hay una caja verde, y el robot debe llegar junto a ella sin tocar nada.
>
> **Entradas:** imagen cenital (`/sim/top_view`, `sensor_msgs/Image`), odometría (`/odom`).
>
> **Salidas:** mapa de ocupación `/map` (`nav_msgs/OccupancyGrid`), camino `/plan` (`nav_msgs/Path`), ambos visibles en RViz, y velocidades `/cmd_vel`.
>
> **Criterio de éxito:** el robot llega a menos de 0,5 m de la caja verde, en ningún momento su centro está a menos de su radio (0,18 m) de un obstáculo, y si un obstáculo nuevo corta el camino el robot busca otro.

## Qué practica

- Segmentar por color y morfología (apertura, dilatación): [docs/03_vision.md](../../docs/03_vision.md#segmentar-por-color-hsv), [`color_mask` y `find_blobs`](../../snippets/vision_utils.py).
- Planificación en rejilla con A*: [docs/04_algoritmos.md](../../docs/04_algoritmos.md#planificación-en-una-rejilla-a), [`astar`](../../snippets/algo_utils.py) (4 vecinos, la usamos como referencia).
- Ir a un punto y control de velocidad: [docs/05_control.md](../../docs/05_control.md#ir-a-un-punto-gotopoint), [`clamp`, `Watchdog`, `quaternion_to_yaw`](../../snippets/control_utils.py).
- Mensajes de navegación de ROS 2 y QoS latched: [docs/02_ros2.md](../../docs/02_ros2.md#qos), [mensajes útiles](../../docs/02_ros2.md#mensajes-útiles).

Los nodos importan esas funciones desde `bootcamp_pipeline.algo`, `bootcamp_pipeline.vision` y `bootcamp_pipeline.control`, que son copias idénticas de los archivos de `snippets/` instaladas como paquete.

## Cómo pensarlo en los primeros 10 minutos

1. **Descomponer.** Son cuatro piezas independientes: imagen a rejilla, rejilla a camino, camino a velocidades, y un bucle que vigila si el camino sigue libre. Cada pieza se prueba sola.
2. **Decidir la representación.** Una rejilla de ocupación (*occupancy grid*) es una matriz donde cada celda es libre u ocupada. Hay que fijar tres cosas: la resolución (metros por celda), el origen (dónde está la celda (0, 0) en el mundo) y el orden de filas. ROS usa fila 0 en la `y` más baja. La imagen tiene fila 0 arriba. Ese volteo es el error más común.
3. **Preguntas al evaluador.** ¿La cámara de techo está calibrada (homografía al suelo) o me dais metros por píxel? ¿El robot es redondo y de qué radio? ¿Los obstáculos se mueven? ¿Vale parar a un lado de la caja objetivo o hay que tocarla? ¿Puedo usar Nav2 o lo quieren a mano?
4. **Lo primero que funciona.** Máscara por umbral, rejilla a 5 cm, `astar` de 4 vecinos de `snippets/`, y `go_to_point` waypoint a waypoint. Con eso el robot ya llega. Después se mejora: inflado, 8 vecinos, atajos, pure pursuit y replanificación.

## Arquitectura

```mermaid
flowchart LR
    SIM["sim_world"] -->|"/sim/top_view Image"| MB["map_builder"]
    SIM -->|"/odom Odometry"| MB
    SIM -->|"/odom Odometry"| GP["grid_planner"]
    MB -->|"/map OccupancyGrid"| GP
    MB -->|"/goal_pose PoseStamped"| GP
    MB -->|"/map_builder/debug Image"| DBG1["rqt_image_view"]
    GP -->|"/plan Path"| RVIZ["RViz"]
    MB -->|"/map OccupancyGrid"| RVIZ
    GP -->|"/nav/debug Image"| DBG2["rqt_image_view"]
    GP -->|"/nav/state String"| LOG["ros2 topic echo"]
    GP -->|"/cmd_vel Twist"| SIM
```

| Topic | Tipo | Publica | QoS | Para qué |
|---|---|---|---|---|
| `/sim/top_view` | `sensor_msgs/Image` | sim_world | reliable (se lee con sensor_data) | la "cámara de techo", 5 Hz |
| `/odom` | `nav_msgs/Odometry` | sim_world | reliable | pose del robot en `odom` |
| `/map` | `nav_msgs/OccupancyGrid` | map_builder | reliable + transient local | rejilla 100x100, 5 cm, 0 libre y 100 ocupado |
| `/goal_pose` | `geometry_msgs/PoseStamped` | map_builder | reliable + transient local | centro de la caja verde |
| `/map_builder/debug` | `sensor_msgs/Image` | map_builder | reliable | máscara de obstáculos en rojo sobre la imagen |
| `/plan` | `nav_msgs/Path` | grid_planner | reliable + transient local | waypoints suavizados en `odom` |
| `/cmd_vel` | `geometry_msgs/Twist` | grid_planner | reliable | velocidad, 20 Hz |
| `/nav/state` | `std_msgs/String` | grid_planner | reliable | IDLE, FOLLOWING, NO_PATH, ARRIVED |
| `/nav/debug` | `sensor_msgs/Image` | grid_planner | reliable | rejilla inflada, plan, robot y punto de anticipación |

*Transient local* significa que el último mensaje se guarda y le llega a quien se suscriba tarde (como hace `map_server`). Así RViz recibe el mapa aunque lo abras después.

## La solución paso a paso

### Paso 0 · De dónde sale la imagen cenital

En el simulador usamos `/sim/top_view`, una vista ortográfica (sin perspectiva) con escala fija de 120 px/m. Es justo lo que daría una cámara de techo ya rectificada. En la vida real tendrías una de estas dos cosas:

- **Una cámara fija en el techo.** Es una cámara pinhole, con perspectiva. Se rectifica al suelo con una homografía (4 puntos del suelo con coordenadas conocidas). La figura lo hace con `plane_homography` de `snippets/vision_utils.py`. El suelo queda perfecto, pero la parte de arriba de cada caja se desplaza hacia fuera porque no está en el plano del suelo. Aquí el error llega a **23 cm** con cajas de 30 cm vistas desde 5 m. Solución: usar solo la base de los objetos, cámara más alta o un margen de inflado mayor.
- **Un mapa de SLAM** (por ejemplo `slam_toolbox` con un lidar), que ya sale como `OccupancyGrid` y se sirve con `map_server`. Entonces te saltas el paso 1 y el planificador es el mismo.

![Cámara de techo pinhole, rectificada y vista ortográfica](img/01_camara_techo.png)

### Paso 1 · Imagen a máscara, máscara a rejilla, rejilla inflada

**Máscara.** Las cajas son grises oscuras, con saturación baja y brillo bajo. El suelo es casi blanco (V de 245), las líneas de la cuadrícula tienen V de 200 o más, y lo dibujado en color (rastro, campo de visión) tiene saturación alta. Una apertura 3x3 quita líneas de 1 px y el texto.

```python
hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
mask = ((hsv[..., 2] < 180) & (hsv[..., 1] < 50)).astype(np.uint8) * 255
mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
```

Dos detalles que hay que pensar:

- **La cámara ve al propio robot.** El triángulo oscuro del robot pasaría por obstáculo y el planificador no encontraría salida. Se borra un círculo de 24 cm alrededor de la pose de `/odom`.
- **La caja objetivo también es un obstáculo.** Se detecta con `color_mask(bgr, "green")` y `find_blobs`, se guarda su centro como objetivo y se añade a la máscara solo ese blob (la flecha verde del eje del top view no debe contar).

**Rejilla.** Con resolución de 5 cm cada celda son 6x6 píxeles. `cv2.resize` con `INTER_AREA` da la fracción de píxeles ocupados por celda, y basta un píxel para marcarla ocupada (lo seguro). Luego se voltean las filas:

```python
frac = cv2.resize((mask > 0).astype(np.float32), (spec.cols, spec.rows), interpolation=cv2.INTER_AREA)
grid = np.flipud((frac > 1e-6).astype(np.uint8))     # fila 0 = y mínima, como OccupancyGrid
```

La conversión entre celda y metros es la que guarda `OccupancyGrid.info`:

```python
row, col = floor((y - origin_y) / res), floor((x - origin_x) / res)    # metros a celda
x, y = origin_x + (col + 0.5) * res, origin_y + (row + 0.5) * res      # celda a metros (centro)
```

Ejemplo de la figura. Con el origen en `(-0.5, -2.5)` m, el robot en `(0.00, -2.00)` m cae en la celda de la fila 10 y la columna 10.

**Inflado.** A* trata al robot como un punto. Para que un punto libre signifique "el robot entero cabe", se engordan los obstáculos con el radio del robot. Es una dilatación morfológica con un disco:

```python
r = ceil(radius_m / res)
kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
inflated = cv2.dilate(grid, kernel)
```

Se infla 30 cm: 18 cm de radio del robot más 12 cm de margen. El margen cubre el error del mapa y que pure pursuit recorta un poco las curvas. Sin inflado, el camino pasa rozando las esquinas y el robot choca con el lateral. Con demasiado inflado se cierran los pasillos: aquí el 14,2 % de celdas son obstáculo y el 62,6 % queda no transitable.

![Imagen, máscara, rejilla e inflado](img/02_mascara_rejilla.png)

### Paso 2 · A* con 4 y con 8 vecinos

A* expande primero la celda con menor `f = g + h`. `g` es el coste acumulado desde el inicio y `h` es una estimación del coste que falta (la heurística). Si `h` nunca sobreestima (heurística *admisible*), el camino es óptimo.

- **4 vecinos** (`astar` de `snippets/algo_utils.py`): solo arriba, abajo, izquierda y derecha, coste 1, heurística Manhattan `|dr| + |dc|`.
- **8 vecinos** (nuestra `grid_astar`): añade diagonales con coste `sqrt(2)` y heurística octil `|dr| + |dc| + (sqrt(2) - 2) min(|dr|, |dc|)`, que es la distancia exacta en una rejilla vacía de 8 vecinos.

La diagonal no puede **cortar esquinas**. Si una de las dos celdas que toca la diagonal está ocupada, el robot rozaría la esquina del obstáculo.

```python
for dr, dc, step in neighbors:
    nr, nc = r + dr, c + dc
    if not (0 <= nr < rows and 0 <= nc < cols) or not free[nr, nc]:
        continue
    if dr and dc and not (free[r + dr, c] and free[r, c + dc]):
        continue                  # la diagonal cortaría la esquina
    ng = g[cur] + step
    if ng < g.get((nr, nc), math.inf):
        g[(nr, nc)] = ng
        came_from[(nr, nc)] = cur
        h = heuristic((nr, nc), goal, connectivity)
        heapq.heappush(open_heap, (ng + heuristic_weight * h, h, (nr, nc)))
```

El desempate `(f, h, celda)` hace que, a igual `f`, salga antes la celda más cerca del objetivo. Reduce nodos expandidos sin cambiar el coste.

**Dijkstra y BFS.** Con `heuristic_weight = 0` el mismo código es Dijkstra, con el mismo camino óptimo pero explora en círculos sin dirección. BFS (búsqueda en anchura con una cola) es Dijkstra cuando todos los pasos cuestan lo mismo, así que vale para 4 vecinos pero no para 8 (la diagonal cuesta más).

**El objetivo está dentro de un obstáculo.** El centro de la caja verde está ocupado. Se busca la celda libre más cercana **que esté conectada con el robot** (componentes conexas de la zona libre con `cv2.connectedComponents`). Si buscas solo "la libre más cercana" puede caer en un hueco cerrado detrás de la caja, y A* explora todo el mapa para decir que no hay camino. Nos pasó al diseñar el mundo.

![A* con 4 vecinos, 8 vecinos y Dijkstra](img/03_astar_4_vs_8.png)

### Paso 3 · Simplificar el camino

El camino de A* va de celda en celda, con escalones. Como el seguidor solo necesita los puntos donde cambia de dirección, se hace un **atajo por línea de visión** (*line of sight shortcut*): desde el punto actual, saltar al punto más lejano del camino al que se llega en línea recta sin pisar celdas ocupadas de la rejilla inflada.

```python
out, i = [path[0]], 0
while i < len(path) - 1:
    j = len(path) - 1
    while j > i + 1 and not line_of_sight(grid, path[i], path[j]):
        j -= 1
    out.append(path[j])
    i = j
```

`line_of_sight` muestrea el segmento cada cuarto de celda. Es suficiente porque la rejilla ya está inflada. La versión exacta es una línea *supercover* (todas las celdas que toca el segmento). El camino de 8 vecinos baja de 148 celdas a 13 puntos y de 8,61 m a 8,37 m, porque las rectas ya no tienen que ir en múltiplos de 45 grados.

![Simplificación por línea de visión](img/04_suavizado.png)

### Paso 4 · Seguir el camino con pure pursuit

Pure pursuit persigue un punto que está a una distancia fija `L` (*lookahead*, distancia de anticipación) por delante sobre el camino. En el frame del robot ese punto está en `(x_r, y_r)`. El arco de circunferencia que sale del robot con su orientación actual y pasa por ese punto tiene curvatura `k = 2 y_r / L^2`. Con la velocidad lineal `v` se manda `w = v k`.

```python
xr, yr = c * dx + s * dy, -s * dx + c * dy               # punto de anticipación en base_link
alpha = math.atan2(yr, xr)
if abs(alpha) > self.turn_in_place:                      # está detrás: girar en el sitio
    return 0.0, clamp(self.k_turn * alpha, -self.max_w, self.max_w), False
curvature = 2.0 * yr / (xr * xr + yr * yr)
v = clamp(self.max_v * dist_end / self.slow_radius, self.min_v, self.max_v)
w = v * curvature
if abs(w) > self.max_w:            # mantener el arco: bajar v en vez de recortar solo w
    v *= self.max_w / abs(w)
    w = math.copysign(self.max_w, w)
```

Tres decisiones importantes:

- El punto más cercano del camino se busca **solo hacia delante** desde el último índice. Si no, en un camino que vuelve sobre sí mismo el robot salta a otro tramo.
- Si `w` se satura, se baja `v` en la misma proporción. Recortar solo `w` cambia la curvatura y el robot se sale del arco.
- `L` es el compromiso: con L pequeña sigue pegado pero oscila, con L grande es suave pero recorta las esquinas. En un giro de 90 grados medimos un error máximo de 3,8 cm con L = 0,15 m, 9,0 cm con L = 0,35 m y 21,2 cm con L = 0,8 m. Usamos 0,35 m, y por eso el margen de inflado (12 cm) es mayor que ese error.

La alternativa sencilla es `go_to_point` de `snippets/control_utils.py` waypoint a waypoint: girar, avanzar y cambiar de waypoint al llegar. Funciona, pero se para en cada esquina.

![Pure pursuit: geometría y efecto de la distancia de anticipación](img/05_pure_pursuit.png)

### Paso 5 · Lazo cerrado y replanificación

Cada 0,2 s (cada imagen nueva) se reconstruye la rejilla y se comprueba si **lo que queda de camino** pisa la rejilla *letal*, inflada solo con el radio del robot. Si la pisa, se replanifica desde la posición actual. Se comprueba con la letal y no con la de planificar porque el robot puede entrar un momento en el margen de seguridad al recortar una curva, y eso no debe disparar una replanificación en cada imagen.

```python
def update_grid(self, grid, spec, robot_xy, t):
    self.inflated = inflate(grid, self.cfg.inflation, spec.resolution)   # para planificar
    self.lethal = inflate(grid, self.cfg.robot_radius, spec.resolution)  # para decidir si está bloqueado
    if self.state == self.FOLLOWING and not self.path_blocked():
        return False
    return self.plan(robot_xy, t, reason)
```

En el mundo hay una puerta escondida en la pared que, al arrancar, se desliza y cierra el hueco central (hueco 1). El plan inicial pasa por ahí. Mientras la puerta entra, el camino queda bloqueado varias veces. Las dos primeras replanificaciones todavía pasan por la parte libre del hueco, y la tercera ya da la vuelta por el hueco de arriba (hueco 2), con un camino de 11,20 m en vez de 8,61 m. Si no hay camino, el estado pasa a NO_PATH, el robot se para y se vuelve a intentar con cada mapa nuevo.

![Replanificación al cerrarse la puerta](img/06_replanificacion.png)

## Resultados

Salida real de `solve_offline.py` (simulación de 39,6 s con paso de 25 ms, control a 20 Hz y mapa a 5 Hz). Los tiempos de cálculo cambian con la carga de la máquina, las longitudes y los nodos expandidos no.

**Mapa y búsqueda** (rejilla 100x100 de 5 cm, desde el inicio hasta la celda libre junto a la caja verde):

| Algoritmo | Longitud | Nodos expandidos | Tiempo (mediana de 5) | Celdas |
|---|---|---|---|---|
| A* 4 vecinos | 10,40 m | 2940 | 12,2 ms | 209 |
| A* 8 vecinos | 8,61 m | 2878 | 19,7 ms | 148 |
| Dijkstra 8 vecinos | 8,61 m | 3717 | 20,9 ms | 148 |
| `astar` de snippets (4 vecinos) | 10,40 m | no lo cuenta | 7,4 ms | 209 |

- 8 vecinos da un camino un 17 % más corto. Expande casi los mismos nodos, pero cada nodo tiene el doble de vecinos, así que tarda más.
- Dijkstra da el mismo coste y expande todas las celdas libres alcanzables. En un laberinto la heurística ayuda menos que en campo abierto porque el camino real se aleja mucho de la línea recta.
- `astar` de snippets coincide en longitud con nuestro 4 vecinos y es más rápido porque no guarda la lista de nodos para las figuras.

**Simplificación:**

| Camino | Antes | Después | Tiempo |
|---|---|---|---|
| A* 4 vecinos | 209 celdas, 10,40 m | 14 puntos, 8,85 m | 53,8 ms |
| A* 8 vecinos | 148 celdas, 8,61 m | 13 puntos, 8,37 m | 33,1 ms |

El atajo es lento en Python (prueba desde el final hacia atrás). Si importa, se puede hacer con búsqueda binaria o solo entre esquinas.

**Navegación en lazo cerrado** (verdad del simulador):

| Métrica | Valor |
|---|---|
| ¿Llega al objetivo? | sí, estado ARRIVED |
| Tiempo hasta el objetivo | 39,6 s |
| Distancia recorrida | 11,27 m |
| Plan inicial / plan final | 8,61 m / 11,20 m |
| Replanificaciones | 3 (en t = 2,4, 3,0 y 3,6 s) |
| Distancia mínima del centro del robot a un obstáculo | 0,257 m (t = 32,7 s) |
| Holgura mínima con el círculo del robot (radio 0,18 m) | 7,7 cm, nunca choca |
| Distancia final al centro de la caja verde | 0,472 m (0,344 m a su superficie) |
| Velocidad media en marcha | 0,287 m/s (máxima 0,30) |
| `build_map` por imagen | 2,6 ms (mediana) |

La holgura mínima (7,7 cm) es menor que el margen de 12 cm porque pure pursuit recorta la curva al rodear la caja de la derecha. Es lo que se esperaba del paso 4 y sigue lejos del choque.

![Navegación completa con replanificación](img/navegacion.gif)

**Captura de la ejecución en ROS 2.** Imagen guardada con [capture_ros.py](capture_ros.py) durante `ros2 launch bootcamp_p07_navigation navigation.launch.py` con `ROS_DOMAIN_ID=28`. El panel derecho dibuja lo que llegó por `/map`, `/plan` y `/odom`. En esa ejecución el robot llegó en 39,7 s desde el primer plan, con 3 replanificaciones (plan inicial 8,68 m, final 11,20 m). El número de replanificaciones cambia entre ejecuciones porque el primer mapa llega cuando la puerta ya se ha movido un poco.

![Captura de la ejecución en ROS 2](img/ros_capture.png)

## Cómo ejecutarlo

**Sin ROS** (desde la raíz del repo):

```bash
export PYTHONNOUSERSITE=1
python3 projects/07_navegacion_rejilla/solve_offline.py          # regenera img/ e imprime las métricas
python3 projects/07_navegacion_rejilla/test_navegacion.py        # 15 tests
```

**Con ROS 2:**

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
cd pipeline_ws
colcon build --symlink-install --packages-up-to bootcamp_p07_navigation
source install/setup.bash
ros2 launch bootcamp_p07_navigation navigation.launch.py              # simulador + map_builder + grid_planner
ros2 launch bootcamp_p07_navigation navigation.launch.py rviz:=true   # lo mismo y abre RViz configurado
```

En otra terminal (desde `pipeline_ws`, con `export PYTHONNOUSERSITE=1`, `source /opt/ros/humble/setup.bash` y `source install/setup.bash`):

```bash
ros2 topic echo /nav/state                                # IDLE, FOLLOWING ... ARRIVED
ros2 run rqt_image_view rqt_image_view /nav/debug         # rejilla inflada, plan y robot
ros2 topic echo /plan --once                              # waypoints en odom
ros2 topic echo /map --once --field info                  # resolución, tamaño y origen
python3 ../projects/07_navegacion_rejilla/capture_ros.py  # guarda img/ros_capture.png al llegar
```

En el log de `grid_planner` deberías ver `plan (initial)`, una o varias `plan (blocked)` en los primeros 4 segundos y `state FOLLOWING -> ARRIVED in ~40 s`.

**En RViz** (si lo abres a mano): pon **Fixed Frame = `odom`** (el mapa y el plan vienen en ese frame) y añade:

- **Map** con topic `/map`. Pon *Durability Policy* en *Transient Local* para recibir el último mapa aunque llegues tarde. Se ve gris oscuro donde hay obstáculos.
- **Path** con topic `/plan`. Es la polilínea de waypoints suavizados. Cambia cuando se replanifica.
- **Odometry** con `/odom` y **Pose** con `/goal_pose` para el robot y la caja verde.

El archivo `config/navigation.rviz` del paquete ya trae todo esto con vista cenital.

## Variantes que te pueden pedir

1. **El mapa viene de SLAM o de `map_server`.** Quita `map_builder` y suscríbete al `/map` que te den. `grid_planner` ya trata las celdas desconocidas (-1) como ocupadas. Si el mapa está en `map` y la odometría en `odom`, transforma la pose del robot con TF2 al frame del mapa.
2. **Objetivo dado por un ArUco o por un clic en RViz.** Cambia la fuente de `/goal_pose`: un detector de marcadores o la herramienta *2D Goal Pose* de RViz, que publica justo en `/goal_pose`. Quita el "me quedo con el primero" de `on_goal` si el objetivo puede cambiar.
3. **Costes en vez de ocupado o libre (costmap).** Con `cv2.distanceTransform` sobre la zona libre, suma a cada paso un coste que crece cerca de los obstáculos. A* sigue igual (el paso cuesta `step + peso * coste`) y el robot va por el centro de los pasillos.
4. **Obstáculos que se mueven.** Replanifica también cada N segundos aunque no esté bloqueado, o usa D* Lite (replanificación incremental). Para obstáculos rápidos, frena si alguno entra en un círculo alrededor del robot.
5. **Usar Nav2.** Publica el mapa, lanza `nav2_bringup` y manda la meta con la acción `NavigateToPose` ([docs/02_ros2.md](../../docs/02_ros2.md#navegar-con-nav2-navigatetopose)). Su costmap hace el inflado y su controlador (Regulated Pure Pursuit) es la versión industrial de nuestro seguidor.
6. **Robot que no gira en el sitio (tipo coche).** A* en rejilla no respeta el radio de giro mínimo. Usa Hybrid A* o limita la curvatura de pure pursuit y quita el giro en el sitio.

## Errores típicos en este problema

| Síntoma | Causa | Solución |
|---|---|---|
| El mapa sale espejado en RViz | Fila 0 de la imagen (arriba) usada como fila 0 de la rejilla (abajo) | `np.flipud` al pasar de imagen a rejilla |
| A* no encuentra camino desde el principio | El robot aparece como obstáculo en su propia imagen | Borrar un círculo alrededor de la pose de `/odom` |
| "No path" aunque se ve hueco | Inflado mayor que la mitad del pasillo | Bajar el margen o la resolución, medir el pasillo más estrecho |
| A* explora todo y falla, pero el objetivo se ve | La celda objetivo libre más cercana está en un hueco cerrado | Buscarla en la componente conexa del robot (`nearest_reachable`) |
| El robot roza esquinas | Diagonales que cortan esquinas, o L de pure pursuit grande sin margen | Prohibir el corte de esquinas y dejar margen de inflado mayor que el recorte |
| Replanifica en cada imagen | Comprobar el bloqueo con la rejilla de planificación cuando el robot está en el margen | Comprobar con la rejilla letal (solo radio del robot) |
| El robot da vueltas o se va hacia atrás | El punto más cercano se busca en todo el camino | Buscar solo hacia delante desde el último índice |
| RViz no muestra el mapa | QoS: el mapa se publicó antes de abrir RViz | Publicar con *transient local* y ponerlo igual en el display Map |
| Celdas de obstáculo que aparecen y desaparecen | Texto o líneas finas de la imagen pasan el umbral | Apertura morfológica antes de pasar a rejilla |

## Preguntas que te pueden hacer

1. **¿Por qué inflar los obstáculos en vez de comprobar el robot entero en cada paso de A*?** Porque inflar una vez cuesta una dilatación y luego el robot es un punto. Comprobar la huella en cada nodo multiplica el coste de la búsqueda. Es lo que se llama espacio de configuraciones.
2. **¿Cuándo es A* óptimo?** Cuando la heurística es admisible (nunca sobreestima). Manhattan lo es con 4 vecinos y octil con 8. Euclídea también lo es, pero informa menos.
3. **¿A* o Dijkstra?** Mismo resultado. A* expande menos porque la heurística lo dirige. Dijkstra sirve cuando quieres distancias a todos los puntos (por ejemplo varios objetivos).
4. **¿Qué resolución eliges?** La mayor que deje ver el pasillo más estrecho con varias celdas libres tras inflar. Más fina es más precisa pero el número de celdas crece con el cuadrado. Aquí 5 cm da 10 000 celdas y unos 20 ms por plan.
5. **¿Qué pasa si subes la L de pure pursuit?** Más suave y estable, pero recorta más las esquinas (21 cm con L = 0,8 m en un giro de 90 grados). Si la bajas, sigue mejor el camino pero oscila y es más sensible al ruido de la pose.
6. **¿Cómo detectas que hay que replanificar?** Comprobando el resto del camino contra el mapa nuevo. Replanificar siempre es simple pero hace que el camino salte entre alternativas parecidas.
7. **¿Por qué 8 vecinos sin cortar esquinas?** Porque una diagonal entre dos celdas ocupadas en esquina deja pasar a un punto por donde el robot real no cabe.
8. **¿Cómo lo harías en un robot real?** Mapa de SLAM o de cámara de techo calibrada, Nav2 con costmap (capa estática, de obstáculos e inflado) y su controlador, y TF entre `map`, `odom` y `base_link`.

## Archivos

| Archivo | Qué hace |
|---|---|
| [solve_offline.py](solve_offline.py) | Ejecuta todo el proyecto sin ROS y genera las figuras y el GIF de `img/` |
| [test_navegacion.py](test_navegacion.py) | 15 tests: conversión celda y metros, volteo de filas, inflado, A* 4 y 8, Dijkstra, atajos, pure pursuit, replanificación |
| [capture_ros.py](capture_ros.py) | Escucha la ejecución en ROS 2 y guarda `img/ros_capture.png` al llegar |
| [logic.py](../../pipeline_ws/src/projects/bootcamp_p07_navigation/bootcamp_p07_navigation/logic.py) | Lógica pura: `build_map`, `inflate`, `grid_astar`, `nearest_reachable`, `shortcut_path`, `PurePursuit`, `GridNavigator` |
| [map_builder.py](../../pipeline_ws/src/projects/bootcamp_p07_navigation/bootcamp_p07_navigation/map_builder.py) | Nodo: `/sim/top_view` a `/map` y `/goal_pose` |
| [grid_planner.py](../../pipeline_ws/src/projects/bootcamp_p07_navigation/bootcamp_p07_navigation/grid_planner.py) | Nodo: A*, atajos, pure pursuit y replanificación. Publica `/plan`, `/cmd_vel`, `/nav/state` y `/nav/debug` |
| [navigation.launch.py](../../pipeline_ws/src/projects/bootcamp_p07_navigation/launch/navigation.launch.py) | Simulador con el laberinto, los dos nodos y RViz opcional |
| [params.yaml](../../pipeline_ws/src/projects/bootcamp_p07_navigation/config/params.yaml) | Resolución, radio, margen, vecinos, L, velocidades |
| [navigation.rviz](../../pipeline_ws/src/projects/bootcamp_p07_navigation/config/navigation.rviz) | RViz con Fixed Frame `odom`, Map, Path, Odometry y Goal |
| [maze.yaml](../../pipeline_ws/src/projects/bootcamp_p07_navigation/worlds/maze.yaml) | Mundo: paredes grises, cajas sueltas, caja verde y la puerta corredera |
