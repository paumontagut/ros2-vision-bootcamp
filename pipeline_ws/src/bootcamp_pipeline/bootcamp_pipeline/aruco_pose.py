"""ArUco markers to 3D poses: detection, PnP, TF and transform to the robot frame.

Subscribes:  /camera/image_raw    (sensor_msgs/Image)
             /camera/camera_info  (sensor_msgs/CameraInfo, K and distortion; the last one is kept)
Publishes:   /aruco/pose          (geometry_msgs/PoseStamped, first marker, camera optical frame)
             /aruco/pose_base     (geometry_msgs/PoseStamped, same pose in target_frame, if TF exists)
             /aruco/debug_image   (sensor_msgs/Image, markers and axes drawn)
             TF  <camera frame> -> aruco_<id>  for every marker seen

Parameters:  marker_size (m, black square side), dictionary (e.g. DICT_4X4_50), target_frame
Camera optical frame (REP 103): z forward, x right, y down. base_link: x forward, y left, z up.
Never convert between them by hand: publish the camera TF and let tf2 do it.
"""

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  registers PoseStamped for tf_buffer.transform
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .vision import detect_aruco, marker_pose, rvec_to_quaternion


class ArucoPose(Node):
    def __init__(self):
        super().__init__("aruco_pose")
        self.declare_parameter("marker_size", 0.1)
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("target_frame", "base_link")

        self.bridge = CvBridge()
        self.K = None
        self.dist = None
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.pose_pub = self.create_publisher(PoseStamped, "/aruco/pose", 10)
        self.base_pub = self.create_publisher(PoseStamped, "/aruco/pose_base", 10)
        self.debug_pub = self.create_publisher(Image, "/aruco/debug_image", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, float).reshape(3, 3)
        self.dist = np.array(msg.d, float)

    def on_image(self, msg: Image):
        if self.K is None:
            self.get_logger().warn("waiting for camera_info", throttle_duration_sec=2.0)
            return
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        dictionary = getattr(cv2.aruco, str(self.get_parameter("dictionary").value))
        corners, ids = detect_aruco(gray, dictionary)
        debug = frame.copy()
        size = float(self.get_parameter("marker_size").value)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(debug, corners, ids)
            for i, (c, marker_id) in enumerate(zip(corners, ids.ravel())):
                ok, rvec, tvec = marker_pose(c, size, self.K, self.dist)
                if not ok:
                    continue
                cv2.drawFrameAxes(debug, self.K, self.dist, rvec, tvec, size / 2)
                pose = self.to_pose(msg.header, rvec, tvec)
                self.broadcast(pose, f"aruco_{marker_id}")
                if i == 0:
                    self.pose_pub.publish(pose)
                    self.publish_in_target_frame(pose)

        out = self.bridge.cv2_to_imgmsg(debug, "bgr8")
        out.header = msg.header
        self.debug_pub.publish(out)

    @staticmethod
    def to_pose(header, rvec, tvec) -> PoseStamped:
        pose = PoseStamped()
        pose.header = header                       # stamp and frame of the image, not now()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in tvec)
        q = rvec_to_quaternion(rvec)
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        return pose

    def broadcast(self, pose: PoseStamped, child: str):
        t = TransformStamped()
        t.header = pose.header
        t.child_frame_id = child
        t.transform.translation.x = pose.pose.position.x
        t.transform.translation.y = pose.pose.position.y
        t.transform.translation.z = pose.pose.position.z
        t.transform.rotation = pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)

    def publish_in_target_frame(self, pose: PoseStamped):
        target = str(self.get_parameter("target_frame").value)
        try:
            self.base_pub.publish(self.tf_buffer.transform(pose, target, timeout=Duration(seconds=0.05)))
        except TransformException as e:     # tree not ready yet: log and try with the next image
            self.get_logger().warn(f"no TF {pose.header.frame_id} -> {target}: {e}", throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = ArucoPose()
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
