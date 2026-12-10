"""Capture a real ROS 2 run of project 07 into img/ros_capture.png.

With the launch running (same ROS_DOMAIN_ID):
    PYTHONNOUSERSITE=1 python3 projects/07_navegacion_rejilla/capture_ros.py

Listens to /sim/top_view, /nav/debug, /map, /plan, /odom and /nav/state until the
state is ARRIVED (or a timeout) and draws a figure: the ceiling image, the debug
image of grid_planner and the received /map + /plan + odometry trail, which is what
RViz shows with Fixed Frame = odom and the Map, Path and Odometry displays.
"""

from pathlib import Path

import cv2
import matplotlib
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

OUT = Path(__file__).resolve().parent / "img" / "ros_capture.png"
TIMEOUT = 150.0


class Capture(Node):
    def __init__(self):
        super().__init__("capture_p07")
        self.bridge = CvBridge()
        self.top = self.debug = self.map = None
        self.plans, self.trail, self.state = [], [], None
        self.events = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, "/sim/top_view", self.on_top, qos_profile_sensor_data)
        self.create_subscription(Image, "/nav/debug", self.on_debug, 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(PathMsg, "/plan", self.on_plan, latched)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(String, "/nav/state", self.on_state, 10)
        self.t0 = self.get_clock().now()

    def elapsed(self) -> float:
        return (self.get_clock().now() - self.t0).nanoseconds * 1e-9

    def on_top(self, msg):
        self.top = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_debug(self, msg):
        self.debug = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_map(self, msg):
        self.map = msg

    def on_plan(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if pts and (not self.plans or pts != self.plans[-1]):
            self.plans.append(pts)

    def on_odom(self, msg):
        self.trail.append((msg.pose.pose.position.x, msg.pose.pose.position.y))

    def on_state(self, msg):
        if msg.data != self.state:
            self.events.append((round(self.elapsed(), 1), msg.data))
            self.get_logger().info(f"{self.elapsed():.1f} s: state {msg.data}")
        self.state = msg.data


def draw(node: Capture):
    fig, axes = plt.subplots(1, 3, figsize=(18, 6.2))
    info = node.map.info
    ext = (info.origin.position.x, info.origin.position.x + info.width * info.resolution,
           info.origin.position.y, info.origin.position.y + info.height * info.resolution)
    axes[0].imshow(cv2.cvtColor(node.top, cv2.COLOR_BGR2RGB), extent=ext)
    axes[0].set_title("/sim/top_view (la cámara de techo)", fontsize=10)
    axes[1].imshow(cv2.cvtColor(node.debug, cv2.COLOR_BGR2RGB), extent=ext)
    axes[1].set_title("/nav/debug (rejilla inflada, plan, robot)", fontsize=10)
    data = np.asarray(node.map.data, np.int16).reshape(info.height, info.width)
    axes[2].imshow(np.where(data > 50, 0.25, 1.0), origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1)
    for i, plan in enumerate(node.plans):
        p = np.array(plan)
        axes[2].plot(p[:, 0], p[:, 1], "--", lw=1.2, color="tab:blue", alpha=0.5,
                     label="/plan (todos los recibidos)" if i == 0 else None)
    tr = np.array(node.trail)
    axes[2].plot(tr[:, 0], tr[:, 1], "-", color="tab:purple", lw=2, label="/odom (trayectoria real)")
    axes[2].set_title(f"/map + /plan + /odom en frame odom (lo que muestra RViz)\n{len(node.plans)} planes recibidos",
                      fontsize=10)
    axes[2].legend(loc="lower right", fontsize=8)
    for ax in axes:
        ax.set_xlabel("x odom (m)")
        ax.set_ylabel("y odom (m)")
    fig.suptitle("Captura de la ejecución en ROS 2 (ros2 launch bootcamp_p07_navigation navigation.launch.py)")
    fig.tight_layout()
    fig.savefig(OUT, dpi=80, bbox_inches="tight")
    print(f"saved {OUT}")


def main():
    rclpy.init()
    node = Capture()
    try:
        while rclpy.ok() and node.elapsed() < TIMEOUT:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.state == "ARRIVED" and node.debug is not None and node.elapsed() > 2.0:
                for _ in range(20):                    # one more debug image with the final state
                    rclpy.spin_once(node, timeout_sec=0.1)
                break
        print("state events:", node.events)
        if node.top is not None and node.debug is not None and node.map is not None and node.trail:
            draw(node)
        else:
            print("missing data, nothing saved")
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # Ctrl+C under ros2 launch: terminal and launch both send SIGINT
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
