"""pieces_locator: colored pieces on a table, located in base_link and sorted in pick order.

Subscribes:  /camera/image_raw     (sensor_msgs/Image, bgr8)
             /camera/camera_info   (sensor_msgs/CameraInfo)
             TF base_link <- camera_optical_frame (pinhole method, and nothing else)
Publishes:   /pieces/poses         (geometry_msgs/PoseArray, base_link, pick order)
             /pieces/markers       (visualization_msgs/MarkerArray, spheres + order numbers)
             /pieces/debug_image   (sensor_msgs/Image, contours, order, x y in cm)

Parameters (config/params.yaml): colors, min_area, method (homography | pinhole),
height_correction, piece_height, order (nearest | greedy | color | greedy_2opt),
color_priority, start, marks_world, recalibrate, base_frame.

All the logic lives in logic.py (no ROS), shared with the offline script and the tests.
"""

import math

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .logic import (ORDER_CRITERIA, Config, HomographyLocator, PinholeLocator, camera_center_from_marks,
                    detect_marks, draw_debug, quat_to_matrix, run_pipeline)

RGB = {"red": (0.9, 0.15, 0.15), "green": (0.2, 0.7, 0.2), "blue": (0.15, 0.4, 0.9),
       "yellow": (0.95, 0.85, 0.1), "orange": (1.0, 0.55, 0.1)}


class PiecesLocator(Node):
    def __init__(self):
        super().__init__("pieces_locator")
        self.declare_parameter("colors", ["red", "green", "blue", "yellow", "orange"])
        self.declare_parameter("min_area", 150.0)
        self.declare_parameter("method", "homography")
        self.declare_parameter("height_correction", True)
        self.declare_parameter("piece_height", 0.04)
        self.declare_parameter("order", "greedy")
        self.declare_parameter("color_priority", ["red", "green", "blue", "yellow", "orange"])
        self.declare_parameter("start", [0.0, 0.0])
        self.declare_parameter("marks_world", [0.75, 0.45, 0.75, -0.45, 0.05, -0.45, 0.05, 0.45])
        self.declare_parameter("recalibrate", True)
        self.declare_parameter("base_frame", "base_link")

        self.method = str(self.get_parameter("method").value)
        if self.method not in ("homography", "pinhole"):
            raise ValueError(f"method must be homography or pinhole, not '{self.method}'")
        order = str(self.get_parameter("order").value)
        if order not in ORDER_CRITERIA:
            raise ValueError(f"order must be one of {ORDER_CRITERIA}, not '{order}'")
        self.cfg = Config(
            colors=tuple(self.get_parameter("colors").value),
            min_area=float(self.get_parameter("min_area").value),
            piece_height=float(self.get_parameter("piece_height").value),
            height_correction=bool(self.get_parameter("height_correction").value),
            order=order,
            color_priority=tuple(self.get_parameter("color_priority").value),
            start=tuple(float(v) for v in self.get_parameter("start").value),
        )
        self.marks_world = np.reshape([float(v) for v in self.get_parameter("marks_world").value], (4, 2))
        self.base_frame = str(self.get_parameter("base_frame").value)

        self.bridge = CvBridge()
        self.K = None
        self.homography = None
        self.marks = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseArray, "/pieces/poses", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/pieces/markers", 10)
        self.debug_pub = self.create_publisher(Image, "/pieces/debug_image", 10)
        self.get_logger().info(f"method={self.method} order={order} "
                               f"height_correction={self.cfg.height_correction}")

    # ------------------------------------------------------------- locators

    def on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, float).reshape(3, 3)

    def homography_locator(self, bgr):
        """Homography from the 4 marks. Recomputed every frame if recalibrate (cheap, under 1 ms)."""
        if self.homography is not None and not self.get_parameter("recalibrate").value:
            return self.homography
        marks = detect_marks(bgr)
        if marks is None:
            if self.homography is None:
                self.get_logger().warn("reference marks not found (need exactly 4)", throttle_duration_sec=2.0)
            return self.homography                     # keep the last good one
        center = None
        if self.cfg.height_correction:
            if self.K is None:
                self.get_logger().warn("no CameraInfo yet: needed for the height correction",
                                       throttle_duration_sec=2.0)
                return None
            center = camera_center_from_marks(marks, self.marks_world, self.K)
        self.marks = marks
        self.homography = HomographyLocator(marks, self.marks_world, center)
        return self.homography

    def pinhole_locator(self, frame_id: str):
        if self.K is None:
            self.get_logger().warn("waiting for CameraInfo", throttle_duration_sec=2.0)
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, frame_id, Time(),
                                                 timeout=Duration(seconds=0.1))
        except TransformException as e:
            self.get_logger().warn(f"no TF {self.base_frame} <- {frame_id}: {e}", throttle_duration_sec=2.0)
            return None
        q, p = tf.transform.rotation, tf.transform.translation
        return PinholeLocator(self.K, quat_to_matrix(q.x, q.y, q.z, q.w), [p.x, p.y, p.z])

    # ------------------------------------------------------------- main callback

    def on_image(self, msg: Image):
        bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        if self.method == "homography":
            loc = self.homography_locator(bgr)
        else:
            loc = self.pinhole_locator(msg.header.frame_id)
        if loc is None:
            return
        try:
            result = run_pipeline(bgr, loc, self.cfg)
        except ValueError as e:                        # a ray that never hits the table
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            return

        poses = PoseArray()
        poses.header.stamp, poses.header.frame_id = msg.header.stamp, self.base_frame
        for p in result.pieces:
            pose = Pose()
            pose.position.x, pose.position.y = float(p.xy[0]), float(p.xy[1])
            pose.position.z = float(self.cfg.piece_height / 2)        # center of the piece
            pose.orientation.z, pose.orientation.w = math.sin(p.yaw / 2), math.cos(p.yaw / 2)
            poses.poses.append(pose)
        self.pose_pub.publish(poses)
        self.marker_pub.publish(self.make_markers(result, poses.header))

        marks = self.marks if self.method == "homography" else None
        dbg = draw_debug(bgr, result, marks, self.method + (" + corr. altura" if self.cfg.height_correction else ""))
        out = self.bridge.cv2_to_imgmsg(dbg, "bgr8")
        out.header = msg.header
        self.debug_pub.publish(out)

    def make_markers(self, result, header) -> MarkerArray:
        """Sphere per piece (its color) and the pick order number above it."""
        arr = MarkerArray()
        clear = Marker()
        clear.header, clear.action = header, Marker.DELETEALL   # remove pieces already picked
        arr.markers.append(clear)
        for k, p in enumerate(result.pieces, start=1):
            for kind in ("sphere", "text"):
                m = Marker()
                m.header, m.ns, m.id = header, f"pieces_{kind}", k
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y = float(p.xy[0]), float(p.xy[1])
                m.pose.orientation.w = 1.0
                if kind == "sphere":
                    m.type = Marker.SPHERE
                    m.pose.position.z = float(self.cfg.piece_height)
                    m.scale.x = m.scale.y = m.scale.z = 0.04
                    m.color.r, m.color.g, m.color.b = RGB.get(p.color, (0.6, 0.6, 0.6))
                else:
                    m.type = Marker.TEXT_VIEW_FACING
                    m.pose.position.z = float(self.cfg.piece_height) + 0.06
                    m.scale.z = 0.05                    # text height in meters
                    m.text = str(k)
                    m.color.r = m.color.g = m.color.b = 1.0
                m.color.a = 1.0
                arr.markers.append(m)
        return arr


def main():
    rclpy.init()
    node = PiecesLocator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # Ctrl+C under ros2 launch: terminal and launch both send SIGINT
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
