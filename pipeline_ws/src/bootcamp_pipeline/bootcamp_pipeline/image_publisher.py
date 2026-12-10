"""Fake camera: publishes images from a file, a folder, a webcam or a synthetic scene.

Useful to test the rest of the pipeline without the real camera.

Publishes:  /camera/image_raw        (sensor_msgs/Image, bgr8)
            /camera/camera_info      (sensor_msgs/CameraInfo, ideal pinhole, no distortion)
            /camera/depth/image_raw  (sensor_msgs/Image, 16UC1 in mm, aligned to color) if publish_depth

    ros2 run bootcamp_pipeline image_publisher --ros-args -p source:=/path/img.png
    ros2 run bootcamp_pipeline image_publisher --ros-args -p source:=0           # webcam
    ros2 run bootcamp_pipeline image_publisher                                  # colors scene
    ros2 run bootcamp_pipeline image_publisher --ros-args -p scene:=aruco       # moving ArUco marker
"""

import glob
import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import CameraInfo, Image

from .vision import aruco_marker_image


def colors_scene(t: int) -> np.ndarray:
    """A moving red square and a fixed blue circle on a dark background."""
    img = np.full((480, 640, 3), 40, np.uint8)
    x = 100 + (t * 5) % 400
    cv2.rectangle(img, (x, 200), (x + 60, 260), (0, 0, 255), -1)
    cv2.circle(img, (500, 120), 35, (255, 0, 0), -1)
    return img


def aruco_scene(t: int, marker_id: int = 7, side_px: int = 120) -> np.ndarray:
    """ArUco marker (with its white quiet zone) moving left and right."""
    img = np.full((480, 640, 3), 90, np.uint8)
    x = 120 + int(150 * np.sin(t * 0.05)) + 140
    y = 180
    pad = side_px // 6
    cv2.rectangle(img, (x - pad, y - pad), (x + side_px + pad, y + side_px + pad), (255, 255, 255), -1)
    img[y:y + side_px, x:x + side_px] = cv2.cvtColor(aruco_marker_image(marker_id, side_px), cv2.COLOR_GRAY2BGR)
    return img


class ImagePublisher(Node):
    def __init__(self):
        super().__init__("image_publisher")
        self.declare_parameter("source", "")          # file, folder, webcam index or "" for synthetic
        self.declare_parameter("scene", "colors")     # synthetic scene: colors or aruco
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("fx", 600.0)           # focal length in pixels for CameraInfo
        self.declare_parameter("publish_depth", False)
        self.declare_parameter("depth_background_mm", 1500)
        self.declare_parameter("depth_object_mm", 800)

        self.pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", 10)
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
        self.get_logger().info(f"source={source or 'synthetic ' + str(self.get_parameter('scene').value)} "
                               f"files={len(self.files)}")
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self.tick)

    def next_frame(self):
        if self.cap is not None:
            ok, frame = self.cap.read()
            return frame if ok else None
        if self.files:
            return cv2.imread(self.files[self.t % len(self.files)])
        if self.get_parameter("scene").value == "aruco":
            return aruco_scene(self.t)
        return colors_scene(self.t)

    def camera_info(self, w: int, h: int) -> CameraInfo:
        f = float(self.get_parameter("fx").value)
        info = CameraInfo()
        info.width, info.height = w, h
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [f, 0.0, w / 2, 0.0, f, h / 2, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [f, 0.0, w / 2, 0.0, 0.0, f, h / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def fake_depth(self, frame: np.ndarray) -> np.ndarray:
        """Background at one distance, anything saturated (the colored objects) closer."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        depth = np.full(frame.shape[:2], int(self.get_parameter("depth_background_mm").value), np.uint16)
        depth[hsv[:, :, 1] > 100] = int(self.get_parameter("depth_object_mm").value)
        return depth

    def tick(self):
        frame = self.next_frame()
        self.t += 1
        if frame is None:
            self.get_logger().warn("no frame", throttle_duration_sec=2.0)
            return
        stamp = self.get_clock().now().to_msg()
        frame_id = str(self.get_parameter("frame_id").value)

        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        info = self.camera_info(frame.shape[1], frame.shape[0])
        msgs = [msg, info]
        if self.get_parameter("publish_depth").value:
            msgs.append(self.bridge.cv2_to_imgmsg(self.fake_depth(frame), encoding="16UC1"))
        for m in msgs:                         # same stamp on all: synchronizers rely on it
            m.header.stamp = stamp
            m.header.frame_id = frame_id
        self.pub.publish(msg)
        self.info_pub.publish(info)
        if len(msgs) == 3:
            self.depth_pub.publish(msgs[2])


def main():
    rclpy.init()
    node = ImagePublisher()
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
