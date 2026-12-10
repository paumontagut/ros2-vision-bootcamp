"""Color detector: Image in, detections out, plus a debug image.

Subscribes:  /camera/image_raw (sensor_msgs/Image)
Publishes:   /detections (geometry_msgs/PoseArray, pixel coords in position.x/y, area in position.z)
             /blobs (bootcamp_interfaces/BlobArray, same data with label and angle: custom message example)
             /detector/debug_image (sensor_msgs/Image)

Parameters (changeable live with `ros2 param set /detector <name> <value>`):
    colors (string list), min_area (double), use_sensor_qos (bool)
"""

import rclpy
from bootcamp_interfaces.msg import Blob, BlobArray
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image

from .vision import detect_colors, draw_detections


class Detector(Node):
    def __init__(self):
        super().__init__("detector")
        self.declare_parameter("colors", ["red", "green", "blue"])
        self.declare_parameter("min_area", 300.0)
        self.declare_parameter("use_sensor_qos", True)
        qos = qos_profile_sensor_data if self.get_parameter("use_sensor_qos").value else 10

        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, "/camera/image_raw", self.on_image, qos)
        self.pub = self.create_publisher(PoseArray, "/detections", 10)
        self.blob_pub = self.create_publisher(BlobArray, "/blobs", 10)
        self.debug_pub = self.create_publisher(Image, "/detector/debug_image", 10)

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        colors = list(self.get_parameter("colors").value)
        min_area = float(self.get_parameter("min_area").value)
        dets = detect_colors(frame, colors, min_area)

        out = PoseArray()
        out.header = msg.header
        for d in dets:
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(d.cx), float(d.cy), float(d.area)
            p.orientation.w = 1.0
            out.poses.append(p)
        self.pub.publish(out)

        blobs = BlobArray(header=msg.header)
        blobs.blobs = [Blob(label=d.label, cx=float(d.cx), cy=float(d.cy), area=float(d.area), angle=float(d.angle))
                       for d in dets]
        self.blob_pub.publish(blobs)

        debug = self.bridge.cv2_to_imgmsg(draw_detections(frame, dets), encoding="bgr8")
        debug.header = msg.header
        self.debug_pub.publish(debug)
        self.get_logger().info(f"{len(dets)} detections", throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = Detector()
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
