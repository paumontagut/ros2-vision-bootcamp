"""Publishes images from a file, a folder, a webcam or a synthetic scene.

Useful to test the rest of the pipeline without the real camera.

    ros2 run bootcamp_pipeline image_publisher --ros-args -p source:=/path/img.png
    ros2 run bootcamp_pipeline image_publisher --ros-args -p source:=0          # webcam
    ros2 run bootcamp_pipeline image_publisher                                 # synthetic scene
"""

import glob
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


def synthetic_scene(t: int) -> np.ndarray:
    """A moving red square and a fixed blue circle, for testing."""
    img = np.full((480, 640, 3), 40, np.uint8)
    x = 100 + (t * 5) % 400
    cv2.rectangle(img, (x, 200), (x + 60, 260), (0, 0, 255), -1)
    cv2.circle(img, (500, 120), 35, (255, 0, 0), -1)
    return img


class ImagePublisher(Node):
    def __init__(self):
        super().__init__("image_publisher")
        self.declare_parameter("source", "")          # file, folder, webcam index or "" for synthetic
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.bridge = CvBridge()
        self.t = 0
        self.cap = None
        self.files = []

        source = str(self.get_parameter("source").value)
        if source.isdigit():
            self.cap = cv2.VideoCapture(int(source))
        elif os.path.isdir(source):
            self.files = sorted(glob.glob(os.path.join(source, "*.png")) + glob.glob(os.path.join(source, "*.jpg")))
        elif source:
            self.files = [source]
        self.get_logger().info(f"source={source or 'synthetic'} files={len(self.files)}")
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self.tick)

    def next_frame(self):
        if self.cap is not None:
            ok, frame = self.cap.read()
            return frame if ok else None
        if self.files:
            return cv2.imread(self.files[self.t % len(self.files)])
        return synthetic_scene(self.t)

    def tick(self):
        frame = self.next_frame()
        self.t += 1
        if frame is None:
            self.get_logger().warn("no frame", throttle_duration_sec=2.0)
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter("frame_id").value)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImagePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
