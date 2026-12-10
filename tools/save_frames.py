"""ROS 2 node that saves images from a topic to disk, to tune vision offline.

Run:   python3 save_frames.py --ros-args -p topic:=/camera/image_raw -p every_n:=10 -p out_dir:=frames
Then:  python3 hsv_tuner.py frames/frame_00000.png
"""

import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image


class SaveFrames(Node):
    def __init__(self):
        super().__init__("save_frames")
        self.declare_parameter("topic", "/camera/image_raw")
        self.declare_parameter("every_n", 10)
        self.declare_parameter("out_dir", "frames")
        self.declare_parameter("max_frames", 200)
        self.out = str(self.get_parameter("out_dir").value)
        os.makedirs(self.out, exist_ok=True)
        self.bridge = CvBridge()
        self.n = self.saved = 0
        topic = str(self.get_parameter("topic").value)
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f"saving every {self.get_parameter('every_n').value} frames of {topic} to {self.out}/")

    def on_image(self, msg: Image):
        self.n += 1
        if self.n % int(self.get_parameter("every_n").value) or self.saved >= int(self.get_parameter("max_frames").value):
            return
        enc = "passthrough" if msg.encoding in ("16UC1", "32FC1", "mono16") else "bgr8"
        img = self.bridge.imgmsg_to_cv2(msg, enc)
        path = os.path.join(self.out, f"frame_{self.saved:05d}.png")   # png keeps 16 bit depth
        cv2.imwrite(path, img)
        self.saved += 1
        self.get_logger().info(f"saved {path}", throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = SaveFrames()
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
