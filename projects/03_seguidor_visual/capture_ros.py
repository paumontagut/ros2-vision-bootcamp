"""Save one debug image and one top view from a running follower (ROS 2), for the README.

    ros2 launch bootcamp_p03_follower follower.launch.py &
    python3 projects/03_seguidor_visual/capture_ros.py --at 12

Waits until --at seconds after start, then saves img/ros_captura.png (debug
image + top view side by side) and prints the states seen on /follower/state.
"""

import argparse
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class Capture(Node):
    def __init__(self):
        super().__init__("p03_capture")
        self.bridge = CvBridge()
        self.debug = self.top = None
        self.states = []
        self.create_subscription(Image, "/follower/debug_image", self.on_debug, qos_profile_sensor_data)
        self.create_subscription(Image, "/sim/top_view", self.on_top, qos_profile_sensor_data)
        self.create_subscription(String, "/follower/state", self.on_state, 10)

    def on_debug(self, msg):
        self.debug = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_top(self, msg):
        self.top = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_state(self, msg):
        if not self.states or self.states[-1] != msg.data:
            self.states.append(msg.data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--at", type=float, default=12.0)
    args = ap.parse_args()
    rclpy.init()
    node = Capture()
    start = node.get_clock().now()
    while rclpy.ok() and (node.get_clock().now() - start).nanoseconds * 1e-9 < args.at:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.debug is None or node.top is None:
        print("no images received")
    else:
        h = node.debug.shape[0]
        top = cv2.resize(node.top, (int(node.top.shape[1] * h / node.top.shape[0]), h))
        out = Path(__file__).resolve().parent / "img" / "ros_captura.png"
        img = np.hstack([node.debug, top])
        cv2.imwrite(str(out), cv2.resize(img, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA))
        print(f"saved {out}")
    print("states:", " -> ".join(node.states))
    try:
        node.destroy_node()
    except KeyboardInterrupt:  # Ctrl+C under ros2 launch: terminal and launch both send SIGINT
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
