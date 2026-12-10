# Fundamentos · la base que hay debajo de todo

Lo que necesitas tener claro para no perderte: frames, transformaciones, rotaciones, el modelo de cámara, cómo se pasa de un píxel a metros, color, control y ruido. Cada idea viene con una figura, un ejemplo con números y el código que la hace.

Las figuras se generan con [`img/make_figures.py`](img/make_figures.py), así que puedes cambiar valores y verlas de nuevo.

**Índice**
1. [Sistemas de referencia (frames)](#1-sistemas-de-referencia-frames)
2. [Transformaciones rígidas](#2-transformaciones-rígidas)
3. [Rotaciones: Euler, matrices y cuaterniones](#3-rotaciones-euler-matrices-y-cuaterniones)
4. [TF2: el árbol de frames](#4-tf2-el-árbol-de-frames)
5. [La cámara pinhole](#5-la-cámara-pinhole)
6. [De un píxel a metros: los cuatro métodos](#6-de-un-píxel-a-metros-los-cuatro-métodos)
7. [Color, máscaras y morfología](#7-color-máscaras-y-morfología)
8. [Control en lazo cerrado](#8-control-en-lazo-cerrado)
9. [Ruido: media, mediana y filtros](#9-ruido-media-mediana-y-filtros)
10. [Cómo encaja todo en un pipeline de ROS 2](#10-cómo-encaja-todo-en-un-pipeline-de-ros-2)

---

## 1. Sistemas de referencia (frames)

Un **frame** es un sistema de coordenadas, con un origen y tres ejes. Un mismo punto tiene coordenadas distintas en cada frame. "La caja está a 1 m" no significa nada hasta que dices **respecto a qué**. Por eso todo mensaje con posición lleva `header.frame_id`.

ROS sigue una convención (REP 103) y conviene sabérsela de memoria:

![Frames REP 103](img/fig_frames_rep103.png)

- **Frames de robot** (`base_link`, `camera_link`, `odom`, `map`): x hacia delante, y a la izquierda, z arriba. Regla de la mano derecha.
- **Frames ópticos** (`camera_optical_frame`): z hacia delante (hacia donde mira la cámara), x a la derecha de la imagen, y hacia abajo de la imagen. Es la convención de OpenCV.
- Colores en RViz y en todas las figuras: **x rojo, y verde, z azul** (RGB = XYZ).

¿Por qué hay dos frames para la misma cámara? OpenCV y la matemática de la cámara usan el frame óptico. El resto del robot usa la convención de robot. El TF estático `camera_link → camera_optical_frame` (roll -90°, yaw -90°) convierte entre ellas. **PnP, la profundidad y `CameraInfo` dan resultados en el frame óptico.** Si olvidas esto, las poses salen "giradas 90°".

Los frames que vas a ver siempre:

| Frame | Qué es | Quién lo publica |
| --- | --- | --- |
| `map` | Mundo fijo. No deriva, pero puede saltar cuando la localización corrige | AMCL, SLAM |
| `odom` | Mundo según la odometría. Continuo (sin saltos), pero acumula error | El driver del robot |
| `base_link` | El robot. Su origen suele estar en el centro del eje de las ruedas, a ras de suelo | (es el hijo de `odom`) |
| `camera_link` | La cámara, con convención de robot | TF estático (montaje) |
| `camera_optical_frame` | La cámara, con convención de OpenCV | TF estático |

## 2. Transformaciones rígidas

Una transformación rígida es una **rotación R** más una **traslación t**. Lleva coordenadas de un frame a otro sin deformar nada.

![Mismo punto en dos frames](img/fig_transform_chain.png)

En 2D (robot en el suelo), con el robot en `t = (1.5, 1.0)` y girado `θ = 35°`:

```
R(θ) = | cos θ  -sin θ |        p_odom = R(θ) · p_base + t
       | sin θ   cos θ |
```

Un ejemplo que puedes comprobar a mano, con un objeto que el robot ve en `p_base = (1.2, 0.4)`:

```
x = 1.2·cos35° - 0.4·sin35° + 1.5 = 0.983 - 0.229 + 1.5 = 2.25
y = 1.2·sin35° + 0.4·cos35° + 1.0 = 0.688 + 0.328 + 1.0 = 2.02
```

En 3D se usa la **matriz homogénea 4x4** para hacer rotación y traslación en una sola multiplicación:

```
T = | R  t |      p' = T · [x, y, z, 1]ᵀ
    | 0  1 |
```

Tres reglas que resuelven casi todo:

1. **Notación**: `T_a_b` es "la pose de b expresada en a". Lleva puntos de b a a: `p_a = T_a_b · p_b`.
2. **Composición**: los subíndices de en medio se "cancelan", así `T_odom_cam = T_odom_base · T_base_cam`.
3. **Inversa**: `T_b_a = T_a_b⁻¹ = | Rᵀ  -Rᵀt |`. No uses `np.linalg.inv` a ciegas, esta fórmula es exacta.

```python
import math
from algo_utils import make_transform, invert_transform, apply_transform, rot_z
T_odom_base = make_transform(rot_z(math.radians(35)), [1.5, 1.0, 0.0])
p_odom = apply_transform(T_odom_base, [1.2, 0.4, 0.0])        # → [2.25, 2.02, 0.0]
p_back = apply_transform(invert_transform(T_odom_base), p_odom)  # → [1.2, 0.4, 0.0]
```

En ROS **no haces esto a mano**. TF2 compone la cadena por ti (sección 4). Pero tienes que entenderlo para saber qué pedirle y para depurar cuando algo sale mal.

## 3. Rotaciones: Euler, matrices y cuaterniones

Hay cuatro formas habituales de escribir una orientación:

| Forma | Qué es | Para qué |
| --- | --- | --- |
| Euler (roll, pitch, yaw) | Tres giros sobre x, y, z | Para escribirlas y entenderlas. El problema es que dependen del orden y tienen singularidades (gimbal lock) |
| Matriz de rotación 3x3 | Columnas = ejes del frame girado | Para calcular (multiplicar puntos, componer) |
| Cuaternión (x, y, z, w) | 4 números con norma 1 | Es lo que usan los mensajes de ROS. Sin singularidades, fácil de interpolar |
| Vector de rotación (`rvec`) | Eje · ángulo (3 números) | Lo que devuelve OpenCV (`solvePnP`). `cv2.Rodrigues` lo pasa a matriz |

Para un robot en el suelo solo importa el **yaw** (giro sobre z), y el cuaternión es muy sencillo:

![Cuaternión de un yaw](img/fig_quaternion.png)

```python
q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))            # yaw → cuaternión
yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))   # cuaternión → yaw
```

Las dos funciones están en [`control_utils.py`](../snippets/control_utils.py) (`yaw_to_quaternion` y `quaternion_to_yaw`), y `rvec_to_quaternion` en [`vision_utils.py`](../snippets/vision_utils.py).

Trampas:
- **`(0, 0, 0, 0)` no es una rotación.** Un `Pose()` recién creado tiene todo a cero. Pon siempre `orientation.w = 1.0` si no hay giro.
- `q` y `-q` son la misma rotación.
- Para comparar ángulos, normaliza a [-π, π): `wrap_angle(a)`. Si no, 359° y 1° parecen muy distintos.
- Para un cuaternión 3D completo desde Euler: `euler_to_quaternion(roll, pitch, yaw)` en [`templates/tf_example.py`](../templates/tf_example.py), o `scipy.spatial.transform.Rotation`.

## 4. TF2: el árbol de frames

TF2 guarda todas las transformaciones entre frames **a lo largo del tiempo** y compone la cadena que pidas.

![Árbol TF](img/fig_tf_tree.png)

- Es un **árbol**: cada frame tiene un único padre. Dos nodos publicando el mismo hijo con padres distintos lo rompen.
- **Estáticos** (montaje de sensores): se publican una vez en `/tf_static`. **Dinámicos** (odometría, articulaciones, objetos detectados): en `/tf`, continuamente.
- `lookup_transform(target, source, time)` devuelve la transformación que **lleva puntos de `source` a `target`**. Es decir, `T_target_source`.
- `time = Time()` (cero) significa "la última disponible". Para objetos en movimiento usa el stamp del mensaje.
- Siempre `try/except TransformException`, porque al arrancar, el árbol aún no está completo.

```bash
ros2 run tf2_tools view_frames                       # genera frames.pdf con el árbol
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
```

Plantilla ejecutable: [`templates/tf_example.py`](../templates/tf_example.py). En el código del repo: [`aruco_pose.py`](../pipeline_ws/src/bootcamp_pipeline/bootcamp_pipeline/aruco_pose.py).

## 5. La cámara pinhole

El modelo pinhole dice cómo un punto 3D (en el frame óptico) cae en un píxel. Sale de triángulos semejantes:

![Modelo pinhole](img/fig_pinhole.png)

- `fx`, `fy`: distancia focal **en píxeles**. Cuanto mayor, más zoom.
- `cx`, `cy`: centro óptico, casi siempre cerca del centro de la imagen.
- Todo esto está en `CameraInfo.k` (la matriz K). La distorsión está en `CameraInfo.d`.

Ejemplo, con `fx = 500` y `cx = 320`: un punto a `X = 0.2 m` a la derecha y `Z = 2 m` delante cae en `u = 500 · 0.2 / 2 + 320 = 370`. Y al revés: el píxel `u = 370` con `Z = 2 m` está en `X = (370 - 320) · 2 / 500 = 0.2 m`.

**La idea más importante:** proyectar (3D → píxel) siempre se puede. **Retroproyectar (píxel → 3D) no**, porque un píxel es un rayo y le falta la distancia Z. La sección 6 trata de cómo conseguirla.

Campo de visión horizontal: `FOV = 2 · atan(ancho / (2·fx))`. Con 640 px y `fx = 500` sale 65°.

## 6. De un píxel a metros: los cuatro métodos

| Método | Necesitas | Ventaja | Falla cuando |
| --- | --- | --- | --- |
| **A. Profundidad** (RGB-D) | Imagen de profundidad alineada + K | Funciona para cualquier objeto | Hay reflejos, superficies negras o huecos (ceros) |
| **B. Plano conocido** (rayo ∩ plano) | K + pose de la cámara (TF) + altura del plano | Sin sensor de profundidad | El objeto tiene altura (paralaje) o el suelo no es plano |
| **C. Homografía** | 4 o más puntos del plano con coordenadas conocidas | No necesitas ni K ni la pose de la cámara | El objeto sale del plano, o la cámara se mueve |
| **D. Tamaño conocido** | K + tamaño real del objeto | Una sola cámara y nada más | El tamaño aparente se mide mal (oclusión, giro) |

**A. Con profundidad.** Lee Z en el píxel (mejor, la mediana de una zona sin ceros) y aplica las fórmulas del pinhole:

![Retroproyección con profundidad](img/fig_backprojection.png)

```python
z = median_depth(depth, det.bbox) / 1000.0          # 16UC1 viene en mm
p_opt = pixel_to_3d(det.cx, det.cy, z, fx, fy, cx, cy)   # frame óptico
# y luego TF2 a base_link
```

Fíjate en el panel 3. El punto estimado cae en la **cara visible** del objeto, no en su centro. Es correcto, porque la cámara solo ve la superficie. Si necesitas el centro, súmale medio objeto en la dirección del rayo, o usa la cara superior.

**B. Rayo contra un plano.** El píxel define un rayo `d` (en el mundo) que sale de la cámara en `c`. El punto donde el rayo toca el plano `z = h` es `p = c + s·d` con `s = (h - c_z) / d_z`. Así lo hace el simulador para pintar el suelo ([`sim_core._floor`](../pipeline_ws/src/bootcamp_sim/bootcamp_sim/sim_core.py)). Si el objeto tiene altura, usa `h = altura de su cara superior`, o el error de paralaje crece con la distancia al centro de la imagen.

**C. Homografía.** Una homografía H (matriz 3x3, 8 grados de libertad) lleva puntos de un plano a otro. Con 4 puntos del suelo cuyas coordenadas conoces, `cv2.findHomography` la calcula y ya puedes pasar cualquier píxel del suelo a metros, o rectificar la imagen a vista cenital:

![Homografía](img/fig_homography.png)

```python
H = plane_homography(pixel_pts, world_pts)       # 4+ pares (u, v) ↔ (X, Y)
X, Y = pixel_to_plane(H, u, v)
top = cv2.warpPerspective(img, H_pix2pix, (w, h))  # H_pix2pix: otra homografía, de píxeles de la imagen a píxeles de la vista cenital
```

Mira la imagen de la derecha. Las cajas tienen 2 cm de alto y aun así salen "tumbadas" en la vista cenital. **La homografía solo es exacta para puntos del plano.** Para cajas altas mide la base, o corrige con la altura.

**D. Tamaño conocido.** Si sabes que un objeto mide `W` metros y ocupa `w` píxeles: `Z = fx · W / w`. Por ejemplo, una caja de 0,2 m que ocupa 50 px con `fx = 500` está a 2 m. Es lo que usa un seguidor visual sin cámara de profundidad.

## 7. Color, máscaras y morfología

OpenCV carga las imágenes en **BGR** (no RGB). Para segmentar por color se pasa a **HSV**, porque el tono (H) cambia poco con la iluminación y el brillo se queda en V:

![HSV](img/fig_hsv.png)

- H va de 0 a 179 (grados / 2). S y V van de 0 a 255.
- **El rojo está en los dos extremos** del tono, así que necesita dos `inRange` unidos con `|`.
- Para calibrar, mira `hsv[y, x]` en un píxel del objeto y abre un margen de ±10 en H ([`tools/hsv_tuner.py`](../tools/hsv_tuner.py) lo hace por ti).

La máscara de `inRange` siempre trae ruido. La morfología lo limpia:

![Morfología](img/fig_morphology.png)

- **Erosión**: encoge el blanco. **Dilatación**: lo agranda.
- **Apertura** (OPEN = erosión y luego dilatación): quita puntos sueltos sin cambiar el tamaño de los objetos.
- **Cierre** (CLOSE = dilatación y luego erosión): rellena agujeros dentro de los objetos.
- Después, `findContours` + **área mínima** para descartar lo que quede.

## 8. Control en lazo cerrado

**Lazo abierto** es mandar "avanza 2 s a 0,5 m/s" y esperar que llegue a 1 m. **Lazo cerrado** es medir dónde está, calcular el error y corregir en cada ciclo. Con visión siempre es lazo cerrado. La cámara mide, el controlador corrige.

![PID](img/fig_pid.png)

- **P** (proporcional): la corrección es proporcional al error. Con P sola casi siempre queda un **error fijo** (en la figura, 0,5 y 0,8 en vez de 1). Si subes mucho la ganancia, oscila.
- **I** (integral): acumula el error pasado y elimina el error fijo, también tras una perturbación. En exceso provoca sobrepasos (windup), así que hay que limitarla.
- **D** (derivativa): frena según la velocidad del error. Amplifica el ruido de la medida, y con visión ruidosa a menudo sobra.
- En la práctica: **P saturada con zona muerta**, y PI si queda error fijo. Detalle y código en [05_control.md](05_control.md).

## 9. Ruido: media, mediana y filtros

Las medidas reales traen ruido, ceros (píxeles de profundidad sin dato) y valores atípicos:

![Media vs mediana](img/fig_noise_median.png)

- Un solo cero arrastra la media. **La mediana ignora los atípicos.** En profundidad, quita los ceros y haz la mediana de la zona central del objeto.
- Para suavizar en el tiempo: media exponencial (`ExpFilter`), mediana de los últimos N valores, o Kalman si además quieres predecir (por ejemplo durante una oclusión).
- Para decisiones on/off: histéresis y confirmación de N frames, no un umbral a pelo.

## 10. Cómo encaja todo en un pipeline de ROS 2

![Grafo típico](img/fig_ros_graph.png)

Cada flecha es un topic que puedes comprobar con `ros2 topic echo`. Cada caja es un nodo que puedes probar por separado: la visión con una imagen guardada, la geometría con un punto conocido y el control con el simulador. Así se construye y se depura un sistema real, por eslabones.

Para ver todo esto funcionando con números reales, mira los [proyectos](../projects/).
