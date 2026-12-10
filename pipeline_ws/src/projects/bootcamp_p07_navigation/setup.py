import os
from glob import glob

from setuptools import setup

package_name = "bootcamp_p07_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Pau Montagut",
    maintainer_email="paumontagut@users.noreply.github.com",
    description="Project 07: occupancy grid from a ceiling image, A*, pure pursuit and replanning.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "map_builder = bootcamp_p07_navigation.map_builder:main",
            "grid_planner = bootcamp_p07_navigation.grid_planner:main",
        ],
    },
)
