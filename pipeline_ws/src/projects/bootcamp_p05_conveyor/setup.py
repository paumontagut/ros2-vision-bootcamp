import os
from glob import glob

from setuptools import setup

package_name = "bootcamp_p05_conveyor"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Pau Montagut",
    maintainer_email="paumontagut@users.noreply.github.com",
    description="Project 05: track pieces on a conveyor, estimate belt speed, count and predict pick times.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "conveyor_tracker = bootcamp_p05_conveyor.conveyor_tracker:main",
        ],
    },
)
