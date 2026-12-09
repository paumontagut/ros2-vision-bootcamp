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
    description="Reference nodes: fake camera, color detector, planner, ArUco pose, follower, RGBD locator.",
    license="MIT",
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
