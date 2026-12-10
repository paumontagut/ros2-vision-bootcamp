"""TF2 in one file: static broadcaster, listener with lookup, and transforming points and poses.

Run:   python3 tf_example.py
It publishes base_link -> camera_link -> camera_optical_frame (static) and every
second transforms a point seen 1 m in front of the camera into base_link.

Rules:
  * lookup_transform(target, source, time): "give me source expressed in target".
  * Time() (zero) means "latest available". Use the message stamp when objects move.
  * Always catch TransformException: at startup the tree is not complete yet.
  * Transform the whole stamped message (header included), not loose numbers.
"""

import math

import rclpy
import tf2_geometry_msgs  # noqa: F401  registers PointStamped / PoseStamped conversions
from geometry_msgs.msg import PointStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener


def euler_to_quaternion(roll: float, pitch: float, yaw: float):
    """(x, y, z, w) from roll, pitch, yaw in radians (rotations about fixed X, Y, Z)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def make_tf(parent, child, xyz, rpy, stamp) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id, t.child_frame_id = parent, child
    # float(): message fields typed float64 reject ints (AssertionError: must be of type 'float')
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)
    q = t.transform.rotation
    q.x, q.y, q.z, q.w = euler_to_quaternion(*rpy)
    return t


class TfExample(Node):
    def __init__(self):
        super().__init__("tf_example")
        stamp = self.get_clock().now().to_msg()
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform([
            make_tf("base_link", "camera_link", (0.1, 0.0, 0.5), (0.0, 0.3, 0.0), stamp),   # tilted 0.3 rad down
            make_tf("camera_link", "camera_optical_frame", (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2), stamp),
        ])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        p = PointStamped()
        p.header.frame_id = "camera_optical_frame"
        p.header.stamp = Time().to_msg()         # zero stamp = use the latest transform
        p.point.z = 1.0                          # 1 m in front of the lens
        try:
            t = self.buffer.lookup_transform("base_link", "camera_optical_frame", Time(),
                                             timeout=Duration(seconds=0.1))
            q = self.buffer.transform(p, "base_link")
        except TransformException as e:
            self.get_logger().warn(f"TF not ready: {e}")
            return
        tr = t.transform.translation
        self.get_logger().info(f"camera at ({tr.x:.2f}, {tr.y:.2f}, {tr.z:.2f}) in base_link, "
                               f"point 1 m ahead -> ({q.point.x:.3f}, {q.point.y:.3f}, {q.point.z:.3f})")


def main():
    rclpy.init()
    node = TfExample()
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
