"""Planner: turns pixel detections into one world target.

Subscribes:  /detections (geometry_msgs/PoseArray, pixel coords)
Publishes:   /target (geometry_msgs/PointStamped, world coords on the work plane)

Pixel to world uses a homography from 4 reference points (pixel_points and
world_points, flattened as [u1, v1, u2, v2, ...]). Without them it falls back
to a simple scale (meters_per_pixel) around the image origin.
Policy: the detection closest to robot_origin, smoothed over time.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseArray
from rclpy.node import Node

from .algo import ExpFilter, nearest_first
from .vision import pixel_to_plane, plane_homography


class Planner(Node):
    def __init__(self):
        super().__init__("planner")
        self.declare_parameter("pixel_points", [0.0])
        self.declare_parameter("world_points", [0.0])
        self.declare_parameter("meters_per_pixel", 0.001)
        self.declare_parameter("robot_origin", [0.0, 0.0])
        self.declare_parameter("world_frame", "base_link")
        self.declare_parameter("smoothing_alpha", 0.4)

        self.H = self._load_homography()
        self.filter = ExpFilter(float(self.get_parameter("smoothing_alpha").value))
        self.sub = self.create_subscription(PoseArray, "/detections", self.on_detections, 10)
        self.pub = self.create_publisher(PointStamped, "/target", 10)

    def _load_homography(self):
        px = list(self.get_parameter("pixel_points").value)
        wd = list(self.get_parameter("world_points").value)
        if len(px) >= 8 and len(px) == len(wd):
            self.get_logger().info("using homography from parameters")
            return plane_homography(np.reshape(px, (-1, 2)), np.reshape(wd, (-1, 2)))
        self.get_logger().info("no homography, using meters_per_pixel scale")
        return None

    def to_world(self, u: float, v: float) -> np.ndarray:
        if self.H is not None:
            return pixel_to_plane(self.H, u, v)
        s = float(self.get_parameter("meters_per_pixel").value)
        return np.array([u * s, v * s])

    def on_detections(self, msg: PoseArray):
        if not msg.poses:
            return
        world = [self.to_world(p.position.x, p.position.y) for p in msg.poses]
        origin = list(self.get_parameter("robot_origin").value)
        best = world[nearest_first(world, origin)[0]]
        x, y = self.filter.update(best)

        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = str(self.get_parameter("world_frame").value)
        out.point.x, out.point.y, out.point.z = float(x), float(y), 0.0
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Planner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
