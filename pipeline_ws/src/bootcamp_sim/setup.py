# setup.py del simulador (paquete ament_python).
# La explicación completa de cada línea (qué copia data_files y a dónde, por qué glob, qué es el
# ament index, cómo funcionan entry_points y qué error sale si falta algo) está en
# bootcamp_pipeline/setup.py. Aquí se comenta lo que cambia.

import os                                       # os.path.join para las rutas de destino
from glob import glob                           # lista de archivos que cumplen un patrón

from setuptools import setup                    # [BASE]

package_name = "bootcamp_sim"                   # [BASE] igual que <name> en package.xml y la carpeta del código

setup(
    name=package_name,                          # [BASE]
    version="0.1.0",                            # [BASE]
    packages=[package_name],                    # [BASE] instala bootcamp_sim/ (sim_core.py y sim_world.py) como módulo
    # (destino relativo a install/bootcamp_sim/, [archivos origen relativos a esta carpeta])
    data_files=[
        # [BASE] marca vacía del ament index. Sin ella: "Package 'bootcamp_sim' not found".
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),  # [BASE]
        # [TÍPICO] launch a share/bootcamp_sim/launch, donde los busca `ros2 launch bootcamp_sim ...`
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        # [EXTRA] mundos a share/bootcamp_sim/worlds. resolve_world() en sim_world.py los busca ahí con
        # get_package_share_directory, así que world:=arena funciona desde cualquier carpeta.
        # Si faltara esta línea: FileNotFoundError "world 'arena' not found (looked for ...)".
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.yaml")),
        # [EXTRA] configuración de RViz a share/bootcamp_sim/rviz, la abre sim.launch.py con rviz:=true
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],            # [BASE] de la plantilla. Las dependencias de ROS van en package.xml.
    zip_safe=True,                              # [BASE] de la plantilla, sin efecto práctico
    maintainer="Pau Montagut",                  # [BASE] metadatos (iguales que en package.xml)
    maintainer_email="paumontagut@users.noreply.github.com",
    description="Small 2.5D simulator: differential robot, pinhole camera with depth, boxes and ArUco markers.",
    license="MIT",
    # [BASE] "ejecutable = paquete.modulo:funcion". Crea install/bootcamp_sim/lib/bootcamp_sim/sim_world
    # (la carpeta la fija setup.cfg), que es lo que lanza `ros2 run bootcamp_sim sim_world`.
    # sim_core.py no tiene entrada porque no es un nodo, es una librería que importa sim_world.
    entry_points={
        "console_scripts": [
            "sim_world = bootcamp_sim.sim_world:main",
        ],
    },
)
