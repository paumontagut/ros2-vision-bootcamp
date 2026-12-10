"""RGBD locator: color + depth + CameraInfo (synchronized) to 3D points of colored objects.

Subscribes:  /camera/image_raw        (sensor_msgs/Image, bgr8)
             /camera/depth/image_raw  (sensor_msgs/Image, 16UC1 mm or 32FC1 m, aligned to color)
             /camera/camera_info      (sensor_msgs/CameraInfo)
Publishes:   /objects/points          (geometry_msgs/PoseArray, one pose per object, camera optical frame)
             /objects/nearest         (geometry_msgs/PointStamped, closest object, camera optical frame)
             /objects/nearest_base    (geometry_msgs/PointStamped, same point in target_frame, if TF exists)

The three topics are matched by stamp with message_filters. Depth must be
aligned to the color image, otherwise the same (u, v) is not the same point.
"""

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  registers PointStamped for tf_buffer.transform
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from .vision import detect_colors, intrinsics_from_camera_info, median_depth, pixel_to_3d


class RgbdLocator(Node):
    def __init__(self):
        super().__init__("rgbd_locator")
        self.declare_parameter("colors", ["red", "green", "blue"])
        self.declare_parameter("min_area", 300.0)
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("slop", 0.05)          # max stamp difference in seconds

        self.bridge = CvBridge()
        qos = qos_profile_sensor_data                  # also receives from reliable publishers
        subs = [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos),
                Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos),
                Subscriber(self, CameraInfo, "/camera/camera_info", qos_profile=qos)]
        self.sync = ApproximateTimeSynchronizer(subs, queue_size=10, slop=float(self.get_parameter("slop").value))
        self.sync.registerCallback(self.on_rgbd)

        self.points_pub = self.create_publisher(PoseArray, "/objects/points", 10)
        self.nearest_pub = self.create_publisher(PointStamped, "/objects/nearest", 10)
        self.base_pub = self.create_publisher(PointStamped, "/objects/nearest_base", 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_rgbd(self, color_msg: Image, depth_msg: Image, info_msg: CameraInfo):
        frame = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")
        scale = 0.001 if depth.dtype == np.uint16 else 1.0          # 16UC1 is mm, 32FC1 is m
        valid = (1, 20000) if depth.dtype == np.uint16 else (0.01, 20.0)
        fx, fy, cx, cy = intrinsics_from_camera_info(info_msg.k)

        dets = detect_colors(frame, list(self.get_parameter("colors").value),
                             float(self.get_parameter("min_area").value))
        out = PoseArray(header=color_msg.header)
        points = []
        for d in dets:
            z = median_depth(depth, d.bbox, valid)
            if z is None:                       # no valid depth on this object
                continue
            p = pixel_to_3d(d.cx, d.cy, z * scale, fx, fy, cx, cy)
            points.append(p)
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p)
            pose.orientation.w = 1.0
            out.poses.append(pose)
        self.points_pub.publish(out)
        if not points:
            return

        nearest = min(points, key=lambda p: np.linalg.norm(p))
        pt = PointStamped(header=color_msg.header)
        pt.point.x, pt.point.y, pt.point.z = (float(v) for v in nearest)
        self.nearest_pub.publish(pt)
        target = str(self.get_parameter("target_frame").value)
        try:
            self.base_pub.publish(self.tf_buffer.transform(pt, target, timeout=Duration(seconds=0.05)))
        except TransformException as e:
            self.get_logger().warn(f"no TF to {target}: {e}", throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = RgbdLocator()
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
