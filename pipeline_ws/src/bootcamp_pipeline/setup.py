import os
from glob import glob

from setuptools import setup

package_name = "bootcamp_pipeline"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Pau Montagut",
    maintainer_email="paumontagut@users.noreply.github.com",
    description="Reference pipeline: image source, color detector and target planner.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "image_publisher = bootcamp_pipeline.image_publisher:main",
            "detector = bootcamp_pipeline.detector:main",
            "planner = bootcamp_pipeline.planner:main",
        ],
    },
)
