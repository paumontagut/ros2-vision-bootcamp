# Estructura de workspace y paquetes · chuleta

Qué es cada archivo, para qué sirve y qué pasa si falta. Los tres tipos de paquete que vas a ver, con ejemplos reales en [`pipeline_ws/src/`](pipeline_ws/src).

## El workspace

```
pipeline_ws/                  ← la raíz del workspace: aquí se ejecuta colcon build
├── src/                      ← SOLO código fuente. Un paquete por carpeta
│   ├── bootcamp_interfaces/  ← mensajes y servicios propios (ament_cmake + rosidl)
│   ├── bootcamp_pipeline/    ← nodos en Python (ament_python)
│   └── bootcamp_cpp/         ← nodo en C++ (ament_cmake)
├── build/                    ← generado: archivos intermedios de compilación
├── install/                  ← generado: lo que se ejecuta. setup.bash vive aquí
└── log/                      ← generado: logs de colcon
```

`build/`, `install/` y `log/` se generan y no se suben a git. Si algo se comporta raro después de cambiar nombres o mover archivos, se borran y se compila de nuevo (`rm -rf build install log`).

## Comandos de colcon

```bash
cd ~/ws                                        # SIEMPRE desde la raíz, nunca desde src/
colcon build --symlink-install                 # todo. Con symlink los .py no necesitan recompilar
colcon build --packages-select mi_pkg          # solo un paquete (más rápido)
colcon build --packages-up-to mi_pkg           # ese paquete y sus dependencias
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release   # C++ optimizado
colcon test --packages-select mi_pkg && colcon test-result --verbose
source install/setup.bash                      # en CADA terminal nueva, después de compilar
rosdep install --from-paths src -y --ignore-src   # instala dependencias de package.xml (si hay internet)
```

`colcon build` ordena los paquetes según las dependencias de `package.xml`. Aquí compila primero `bootcamp_interfaces`, porque `bootcamp_pipeline` lo declara como `<depend>`.

**Cuándo hay que recompilar** (con `--symlink-install`):

| Cambias | ¿Recompilar? |
| --- | --- |
| Un `.py` de un nodo que ya existía | No, basta con relanzar el nodo |
| `params.yaml` o un `.launch.py` que ya existía | No (están enlazados), basta con relanzar |
| Añades un `.launch.py` o `.yaml` nuevo | Sí (el `glob` de `setup.py` se evalúa al compilar) |
| Añades un nodo nuevo a `entry_points` | Sí |
| Un `.cpp`, `CMakeLists.txt` o un `.msg/.srv` | Sí |
| `package.xml` o `setup.py` | Sí |

Sin `--symlink-install` hay que recompilar ante **cualquier** cambio, porque `install/` guarda una copia.

## Paquete Python (`ament_python`)

Crear: `ros2 pkg create --build-type ament_python mi_pkg --dependencies rclpy sensor_msgs cv_bridge`

```
bootcamp_pipeline/
├── package.xml                 ← nombre, dependencias, tipo de build
├── setup.py                    ← qué se instala y qué ejecutables existen
├── setup.cfg                   ← dónde se instalan los scripts (lib/<pkg>). No tocar
├── resource/bootcamp_pipeline  ← archivo vacío. Marca el paquete en el índice de ament. No borrar
├── bootcamp_pipeline/          ← el módulo Python. MISMO nombre que el paquete
│   ├── __init__.py             ← vacío, pero obligatorio
│   ├── detector.py             ← un nodo (tiene una función main)
│   └── vision.py               ← código compartido, importado con `from .vision import ...`
├── launch/*.launch.py          ← se instalan con data_files
├── config/params.yaml          ← se instalan con data_files
└── test/                       ← opcional (flake8, pep257, tests propios)
```

### `setup.py`, las dos partes que importan

```python
data_files=[
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),   # obligatorio
    ("share/" + package_name, ["package.xml"]),                                      # obligatorio
    (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),    # launch
    (os.path.join("share", package_name, "config"), glob("config/*.yaml")),         # parámetros
],
entry_points={
    "console_scripts": [
        "detector = bootcamp_pipeline.detector:main",   # ros2 run <pkg> detector → función main
    ],
},
```

- Si un nodo no está en `entry_points`, sale `No executable found`.
- Si el launch o el yaml no están en `data_files`, sale `file not found` al lanzar.
- Después de tocar `setup.py` hay que recompilar.

### Dónde acaba cada cosa en `install/`

```
install/bootcamp_pipeline/
├── lib/bootcamp_pipeline/detector                   ← el ejecutable que busca ros2 run
├── lib/python3.10/site-packages/bootcamp_pipeline/  ← el módulo
└── share/bootcamp_pipeline/{package.xml,launch/,config/}   ← lo que encuentra get_package_share_directory
```

Desde un launch, el yaml se encuentra con `get_package_share_directory("bootcamp_pipeline")` o `FindPackageShare`. Nunca con rutas relativas a `src/`.

## Paquete C++ (`ament_cmake`)

Crear: `ros2 pkg create --build-type ament_cmake mi_pkg --dependencies rclcpp sensor_msgs cv_bridge`

```
bootcamp_cpp/
├── package.xml           ← <buildtool_depend>ament_cmake</buildtool_depend> + <depend> de cada librería
├── CMakeLists.txt        ← find_package, add_executable, ament_target_dependencies, install
├── src/color_detector.cpp
├── include/bootcamp_cpp/ ← cabeceras (.hpp) si las hay
└── launch/
```

Los 3 pasos de `CMakeLists.txt` (ver [`bootcamp_cpp/CMakeLists.txt`](pipeline_ws/src/bootcamp_cpp/CMakeLists.txt)):

1. `find_package(X REQUIRED)` por cada dependencia.
2. `add_executable(nodo src/nodo.cpp)` + `ament_target_dependencies(nodo rclcpp ...)` (+ `target_link_libraries` para OpenCV).
3. `install(TARGETS nodo DESTINATION lib/${PROJECT_NAME})`. **Sin esta línea compila pero `ros2 run` no lo encuentra.** Lo mismo para `install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})`.

Más detalle en [08_cpp_rclcpp.md](08_cpp_rclcpp.md).

## Paquete de interfaces (mensajes, servicios, acciones propios)

Solo si los tipos estándar no sirven. Antes mira `std_msgs`, `geometry_msgs`, `sensor_msgs`, `vision_msgs`, `std_srvs` y `example_interfaces`. Siempre es `ament_cmake`, aunque los nodos sean Python.

```
bootcamp_interfaces/
├── package.xml           ← rosidl_default_generators, rosidl_default_runtime, member_of_group
├── CMakeLists.txt        ← rosidl_generate_interfaces(... "msg/Blob.msg" ...)
├── msg/Blob.msg          ← un campo por línea: tipo nombre
├── msg/BlobArray.msg     ← std_msgs/Header header + Blob[] blobs
└── srv/SetTarget.srv     ← petición, ---, respuesta
```

Reglas:
- El nombre del archivo es CamelCase (`Blob.msg`). Los campos son snake_case.
- Tipos básicos: `bool`, `int32`, `float32`, `float64`, `string`, `T[]` (lista) y `T[4]` (fija). También otros mensajes (`geometry_msgs/Point`).
- Una acción (`action/Mover.action`) tiene tres bloques: goal, `---`, result, `---`, feedback.
- En `package.xml` hacen falta las tres líneas:
  ```xml
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  ```
  Sin `member_of_group` el build falla con mensajes confusos.
- En el paquete que lo usa: `<depend>bootcamp_interfaces</depend>` y `from bootcamp_interfaces.msg import Blob`.
- Comprobar: `ros2 interface show bootcamp_interfaces/msg/BlobArray`.

## `package.xml`, qué etiqueta usar

| Etiqueta | Significa |
| --- | --- |
| `<depend>` | Hace falta para compilar y para ejecutar (lo normal) |
| `<build_depend>` | Solo para compilar |
| `<exec_depend>` | Solo para ejecutar (en Python casi todo podría ir aquí, pero `<depend>` también vale) |
| `<buildtool_depend>` | La herramienta de build (`ament_cmake`, `ament_python`, `rosidl_default_generators`) |
| `<test_depend>` | Solo para tests |

Nombres de dependencias del sistema (rosdep): `python3-opencv`, `python3-numpy`, `libopencv-dev`.

## Nombres: paquete, ejecutable, nodo y topic

```bash
ros2 run bootcamp_pipeline detector --ros-args -r __node:=det2 -r __ns:=/robot1
#        └ paquete         └ ejecutable (entry_points)    └ nombre del nodo  └ namespace
```

- **Paquete** es la carpeta con `package.xml`.
- **Ejecutable** es el nombre en `entry_points` o en `add_executable`.
- **Nodo** es el nombre de `super().__init__("detector")`. Es el que sale en `ros2 node list` y la clave del yaml.
- **Topic**: `"/camera/image_raw"` (con `/`) es absoluto y no le afecta el namespace. `"camera/image_raw"` (sin `/`) es relativo y sí lo recibe. `"~/debug"` es privado y queda como `/<nodo>/debug`.

## El yaml de parámetros

```yaml
detector:                 # nombre del NODO (no del ejecutable ni del paquete)
  ros__parameters:        # dos guiones bajos, obligatorio
    min_area: 300.0       # 300 sería int y fallaría si el nodo declara un double
    colors: ["red", "blue"]
/**:                      # comodín: parámetros para todos los nodos
  ros__parameters:
    use_sim_time: false
```

Si un parámetro del yaml no cambia nada, revisa que la clave coincide con el nombre del nodo (o con `namespace/nodo`).
