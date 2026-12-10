"""Planner: turns pixel detections into one world target.

Subscribes:  /detections (geometry_msgs/PoseArray, pixel coords)
Publishes:   /target (geometry_msgs/PointStamped, world coords on the work plane)
             /target_marker (visualization_msgs/Marker, a sphere to see the target in RViz)

Pixel to world uses a homography from 4 reference points (pixel_points and
world_points, flattened as [u1, v1, u2, v2, ...]). Without them it falls back
to a simple scale (meters_per_pixel) around the image origin.
Policy: the detection closest to robot_origin, smoothed over time.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseArray
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from visualization_msgs.msg import Marker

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
        self.marker_pub = self.create_publisher(Marker, "/target_marker", 10)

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
        self.marker_pub.publish(self.make_marker(out))

    @staticmethod
    def make_marker(point: PointStamped) -> Marker:
        """Sphere at the target. In RViz: Add > By topic > /target_marker, Fixed Frame = world_frame."""
        m = Marker()
        m.header = point.header
        m.ns, m.id = "target", 0                  # same ns + id replaces the previous marker
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position = point.point
        m.pose.orientation.w = 1.0                # valid quaternion, never all zeros
        m.scale.x = m.scale.y = m.scale.z = 0.05  # meters
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.3, 0.0, 1.0   # a = 0 is invisible
        return m


def main():
    rclpy.init()
    node = Planner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C or SIGTERM
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # Ctrl+C under ros2 launch: terminal and launch both send SIGINT
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
