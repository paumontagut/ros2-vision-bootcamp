# setup.py de un paquete ROS 2 de Python (build_type ament_python en package.xml).
#
# QUÉ ES Y QUIÉN LO USA
#   colcon build no compila nada en Python. Para un paquete ament_python llama a setuptools
#   (este archivo) y le pide que "instale" el paquete dentro de install/bootcamp_pipeline/.
#   Instalar significa copiar (o enlazar, con --symlink-install) tres cosas:
#     1. El código Python (packages=...) a install/bootcamp_pipeline/lib/python3.10/site-packages/
#     2. Archivos que no son código (data_files=...) a install/bootcamp_pipeline/share/...
#     3. Un pequeño ejecutable por nodo (entry_points=...) a install/bootcamp_pipeline/lib/bootcamp_pipeline/
#   Después, `source install/setup.bash` añade install/ a las rutas de búsqueda (AMENT_PREFIX_PATH,
#   PYTHONPATH, PATH...) y así ros2 run y ros2 launch encuentran todo.
#
# CÓMO SE COMPILA (desde pipeline_ws/)
#   colcon build --symlink-install --packages-select bootcamp_pipeline
#     --symlink-install       en vez de copiar, crea enlaces simbólicos al código fuente. Editar un .py,
#                             un launch o el params.yaml tiene efecto sin recompilar. Lo que SÍ exige
#                             recompilar es tocar este setup.py (por ejemplo añadir un entry_point) o
#                             añadir un archivo nuevo a launch/ o config/ (el enlace aún no existe).
#     --packages-select X     compila solo X (más rápido). --packages-up-to X compila X y sus dependencias.
#   source install/setup.bash
#     ejecuta en tu terminal el script que exporta las variables de entorno del workspace. Hay que
#     hacerlo en cada terminal nueva (y después de compilar un paquete NUEVO por primera vez).
#
# ALTERNATIVA HABITUAL
#   En tutoriales antiguos verás `from setuptools import find_packages` y `packages=find_packages(exclude=["test"])`.
#   Hace lo mismo que listar [package_name] cuando solo hay una carpeta de código. Aquí se lista a mano
#   porque es más explícito y es lo que genera `ros2 pkg create --build-type ament_python`.

import os                                       # para os.path.join (construir rutas sin pelearse con las barras)
from glob import glob                           # para glob("launch/*.launch.py"): lista de archivos que cumplen un patrón

from setuptools import setup                    # [BASE] la herramienta estándar de empaquetado de Python

package_name = "bootcamp_pipeline"              # [BASE] debe coincidir con <name> de package.xml y con la carpeta de código

setup(
    name=package_name,                          # [BASE] nombre del paquete para setuptools
    version="0.1.0",                            # [BASE] conviene que coincida con <version> de package.xml
    # [BASE] carpetas con código Python (las que tienen __init__.py). Se instalan como módulo importable,
    # por eso en los nodos funciona `from .vision import ...` y desde fuera `import bootcamp_pipeline.vision`.
    packages=[package_name],
    # data_files: lista de tuplas (carpeta destino, [archivos origen]). La carpeta destino es RELATIVA
    # a install/bootcamp_pipeline/. Los archivos origen son relativos a la carpeta de este setup.py.
    data_files=[
        # [BASE] Marcador del "ament index". Copia el archivo VACÍO resource/bootcamp_pipeline a
        # install/bootcamp_pipeline/share/ament_index/resource_index/packages/bootcamp_pipeline.
        # El contenido da igual: lo que cuenta es que exista un archivo con el nombre del paquete.
        # ros2 run, ros2 launch, ros2 pkg list y get_package_share_directory() buscan ese archivo en
        # cada ruta de AMENT_PREFIX_PATH para saber dónde está instalado el paquete.
        # Si falta: ros2 run da "Package 'bootcamp_pipeline' not found" y get_package_share_directory()
        # lanza PackageNotFoundError "package 'bootcamp_pipeline' not found, searching: [...]".
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        # [BASE] Copia package.xml a install/bootcamp_pipeline/share/bootcamp_pipeline/package.xml.
        # Lo leen herramientas como `ros2 pkg xml` y rosdep. Va en todos los paquetes.
        ("share/" + package_name, ["package.xml"]),
        # [TÍPICO] Copia los launch a install/bootcamp_pipeline/share/bootcamp_pipeline/launch/.
        # `ros2 launch bootcamp_pipeline pipeline.launch.py` NO mira en src/: busca el archivo en
        # <share del paquete>/ (en cualquier subcarpeta). Si olvidas esta línea, el error es:
        #   file 'pipeline.launch.py' was not found in the share directory of package
        #   'bootcamp_pipeline' which is at '.../install/bootcamp_pipeline/share/bootcamp_pipeline'
        # Por qué así:
        #   os.path.join("share", package_name, "launch") forma "share/bootcamp_pipeline/launch" con
        #   la barra correcta del sistema. Es la forma de la documentación oficial. Escribir
        #   "share/" + package_name + "/launch" funciona igual en Linux.
        #   glob("launch/*.launch.py") recoge todos los launch que terminen así, así que un launch nuevo
        #   se instala sin tocar este archivo (solo recompilar). La alternativa de listarlos a mano,
        #   ["launch/pipeline.launch.py", "launch/aruco.launch.py", ...], obliga a acordarse de añadirlos.
        #   Otra variante habitual es glob(os.path.join("launch", "*launch.[pxy][yma]*")), que acepta
        #   launch en .py, .xml y .yaml. Aquí todos son .launch.py, así que basta el patrón simple.
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        # [TÍPICO] Igual para los YAML de parámetros: van a share/bootcamp_pipeline/config/ y los launch
        # los encuentran con get_package_share_directory("bootcamp_pipeline") + "config/params.yaml".
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],            # [BASE] lo pone la plantilla. Las dependencias de ROS van en package.xml, no aquí.
    zip_safe=True,                              # [BASE] de la plantilla. Indica que el paquete puede funcionar comprimido. No afecta en la práctica.
    maintainer="Pau Montagut",                  # [BASE] metadatos, deben coincidir con package.xml
    maintainer_email="paumontagut@users.noreply.github.com",
    description="Reference nodes: fake camera, color detector, planner, ArUco pose, follower, RGBD locator.",
    license="MIT",
    # [BASE] entry_points crea los ejecutables que lanza `ros2 run`.
    # Formato de cada línea: "nombre_del_ejecutable = paquete.modulo:funcion"
    #   detector                       nombre que escribes en `ros2 run bootcamp_pipeline detector`
    #                                  y en Node(executable="detector") de los launch
    #   bootcamp_pipeline.detector     el módulo, es decir bootcamp_pipeline/detector.py
    #   main                           la función que se ejecuta (la def main() del archivo)
    # Al compilar, setuptools genera un script pequeño por línea que importa el módulo y llama a main().
    # setup.cfg hace que esos scripts vayan a install/bootcamp_pipeline/lib/bootcamp_pipeline/, que es
    # justo donde `ros2 run <paquete> <ejecutable>` busca (en lib/<paquete>/ de cada prefijo).
    # Si falta la línea de un nodo: ros2 run responde "No executable found".
    # Alternativa que verás en otros sitios: ejecutar el archivo directamente con python3 detector.py
    # (funciona por el `if __name__ == "__main__"`), pero así no lo encuentran ni ros2 run ni los launch.
    entry_points={
        "console_scripts": [
            "image_publisher = bootcamp_pipeline.image_publisher:main",
            "detector = bootcamp_pipeline.detector:main",
            "planner = bootcamp_pipeline.planner:main",
            "aruco_pose = bootcamp_pipeline.aruco_pose:main",
            "follower = bootcamp_pipeline.follower:main",
            "rgbd_locator = bootcamp_pipeline.rgbd_locator:main",
        ],
    },
)
