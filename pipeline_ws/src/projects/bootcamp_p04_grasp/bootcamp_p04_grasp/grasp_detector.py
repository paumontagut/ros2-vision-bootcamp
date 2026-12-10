"""Grasp detector: color + aligned depth + CameraInfo (synchronized) to grasp poses of boxes.

Subscribes:  /camera/image_raw         (sensor_msgs/Image, bgr8)
             /camera/depth/image_raw   (sensor_msgs/Image, 16UC1 mm or 32FC1 m, aligned to color)
             /camera/camera_info       (sensor_msgs/CameraInfo)
             TF target_frame <- camera optical frame
Publishes:   /grasp/poses              (geometry_msgs/PoseArray in target_frame, only graspable boxes,
                                        position = top face center, orientation = grasp yaw)
             /grasp/markers            (visualization_msgs/MarkerArray, arrows and labels for RViz)
             /grasp/debug_image        (sensor_msgs/Image, bgr8, axes and fingers drawn)

All the vision and geometry is in logic.py (no ROS), shared with the offline script and the tests.
"""

import math

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .logic import GraspParams, detect_grasps, draw_grasps, transform_from_quaternion


class GraspDetector(Node):
    def __init__(self):
        super().__init__("grasp_detector")
        d = GraspParams()
        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("slop", 0.05)                    # max stamp difference (s)
        self.declare_parameter("colors", list(d.colors))
        self.declare_parameter("min_area_px", d.min_area_px)
        self.declare_parameter("depth_jump_m", d.depth_jump_m)
        self.declare_parameter("erode_px", d.erode_px)
        self.declare_parameter("statistic", d.statistic)
        self.declare_parameter("refine_with_plane", d.refine_with_plane)
        self.declare_parameter("gripper_max_m", d.gripper_max_m)
        self.declare_parameter("clearance_m", d.clearance_m)

        self.bridge = CvBridge()
        qos = qos_profile_sensor_data
        subs = [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos),
                Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos),
                Subscriber(self, CameraInfo, "/camera/camera_info", qos_profile=qos)]
        self.sync = ApproximateTimeSynchronizer(subs, queue_size=10, slop=float(self.get_parameter("slop").value))
        self.sync.registerCallback(self.on_rgbd)

        self.pose_pub = self.create_publisher(PoseArray, "/grasp/poses", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/grasp/markers", 10)
        self.debug_pub = self.create_publisher(Image, "/grasp/debug_image", qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def params(self) -> GraspParams:
        """Read the parameters on every frame, so `ros2 param set` works live."""
        g = self.get_parameter
        return GraspParams(colors=tuple(g("colors").value), min_area_px=int(g("min_area_px").value),
                           depth_jump_m=float(g("depth_jump_m").value), erode_px=int(g("erode_px").value),
                           statistic=str(g("statistic").value),
                           refine_with_plane=bool(g("refine_with_plane").value),
                           gripper_max_m=float(g("gripper_max_m").value),
                           clearance_m=float(g("clearance_m").value))

    def on_rgbd(self, color_msg: Image, depth_msg: Image, info_msg: CameraInfo):
        target = str(self.get_parameter("target_frame").value)
        try:   # the camera is static on the robot: the latest transform is fine
            tf = self.tf_buffer.lookup_transform(target, color_msg.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f"no TF {target} <- {color_msg.header.frame_id}: {e}", throttle_duration_sec=2.0)
            return
        tr, rot = tf.transform.translation, tf.transform.rotation
        T = transform_from_quaternion((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))
        K = np.array(info_msg.k, float).reshape(3, 3)
        bgr = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")   # uint16 mm or float32 m

        grasps, masks = detect_grasps(bgr, depth, K, T, self.params())

        poses = PoseArray()
        poses.header.stamp, poses.header.frame_id = color_msg.header.stamp, target
        markers = MarkerArray()
        clear = Marker()
        clear.header = poses.header
        clear.action = Marker.DELETEALL                       # boxes can disappear between frames
        markers.markers.append(clear)
        for i, g in enumerate(grasps):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in g.position)
            q = g.quaternion()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
            if g.graspable:
                poses.poses.append(pose)
            markers.markers += self.grasp_markers(i, g, pose, poses.header)
        self.pose_pub.publish(poses)
        self.marker_pub.publish(markers)

        dbg = self.bridge.cv2_to_imgmsg(draw_grasps(bgr, grasps, K, T, masks), "bgr8")
        dbg.header = color_msg.header
        self.debug_pub.publish(dbg)
        self.get_logger().info(f"{len(grasps)} boxes, {len(poses.poses)} graspable", throttle_duration_sec=5.0)

    @staticmethod
    def grasp_markers(i, g, pose, header) -> list:
        """Arrow along the grasp yaw, finger bar across it and a text label."""
        ok = (0.1, 0.8, 0.1) if g.graspable else (0.9, 0.1, 0.1)
        arrow = Marker(header=header, ns="grasp_yaw", id=i, type=Marker.ARROW, action=Marker.ADD, pose=pose)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = g.length / 2 + 0.03, 0.008, 0.012
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.9, 0.1, 0.1, 1.0
        fingers = Marker(header=header, ns="grasp_opening", id=i, type=Marker.CUBE, action=Marker.ADD, pose=pose)
        fingers.scale.x, fingers.scale.y, fingers.scale.z = 0.01, g.opening, 0.01   # y = closing axis
        fingers.color.r, fingers.color.g, fingers.color.b = ok
        fingers.color.a = 0.8
        text = Marker(header=header, ns="grasp_label", id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        text.pose.position.x, text.pose.position.y = pose.position.x, pose.position.y
        text.pose.position.z = pose.position.z + 0.05
        text.pose.orientation.w = 1.0
        text.scale.z = 0.025
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = f"{i} {g.label} {math.degrees(g.yaw):+.0f} deg {g.opening * 1000:.0f} mm"
        return [arrow, fingers, text]


def main():
    rclpy.init()
    node = GraspDetector()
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
