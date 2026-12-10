import os
from glob import glob

from setuptools import setup

package_name = "bootcamp_p06_palletizing"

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
    description="Project 06: measure boxes from a top-down RGBD camera and plan their placement on a pallet.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "box_measurer = bootcamp_p06_palletizing.box_measurer:main",
            "pallet_planner = bootcamp_p06_palletizing.pallet_planner:main",
        ],
    },
)
