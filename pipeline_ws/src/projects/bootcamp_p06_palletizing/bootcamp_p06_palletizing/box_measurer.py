"""Box measurer: top-down RGBD image -> length, width and height of every box.

Subscribes:  /camera/image_raw          (sensor_msgs/Image, bgr8)
             /camera/depth/image_raw    (sensor_msgs/Image, 16UC1 mm, aligned to color)
             /camera/camera_info        (sensor_msgs/CameraInfo)
Publishes:   /boxes/measured            (bootcamp_p06_interfaces/BoxMeasurementArray, camera optical frame)
             /boxes/markers             (visualization_msgs/MarkerArray, measured boxes for RViz)
             /box_measurer/debug_image  (sensor_msgs/Image, measured rectangles and sizes in mm)

The three image topics are synchronized with an ApproximateTimeSynchronizer.
All the math is in logic.measure_boxes (no ROS), tested offline.
"""

import math

import message_filters
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from bootcamp_p06_interfaces.msg import BoxMeasurement, BoxMeasurementArray

from .logic import draw_measurements, measure_boxes


class BoxMeasurer(Node):
    def __init__(self):
        super().__init__("box_measurer")
        self.declare_parameter("camera_height", 2.0)     # m, camera to floor. <= 0: estimate from depth
        self.declare_parameter("min_height", 0.03)       # m, lower objects are ignored (floor noise)
        self.declare_parameter("min_area_px", 150)
        self.declare_parameter("top_tolerance", 0.008)   # m, depth band that counts as the top face
        self.declare_parameter("bias_px", 0.0)           # px, calibrated size bias to subtract
        self.declare_parameter("method", "corrected")    # silhouette, top_floor or corrected

        self.bridge = CvBridge()
        subs = [message_filters.Subscriber(self, Image, "/camera/image_raw", qos_profile=qos_profile_sensor_data),
                message_filters.Subscriber(self, Image, "/camera/depth/image_raw",
                                           qos_profile=qos_profile_sensor_data),
                message_filters.Subscriber(self, CameraInfo, "/camera/camera_info",
                                           qos_profile=qos_profile_sensor_data)]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=10, slop=0.05)
        self.sync.registerCallback(self.on_frame)
        self.pub = self.create_publisher(BoxMeasurementArray, "/boxes/measured", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/boxes/markers", 10)
        self.debug_pub = self.create_publisher(Image, "/box_measurer/debug_image", 10)
        self.last_count = -1

    def on_frame(self, color: Image, depth: Image, info: CameraInfo):
        bgr = self.bridge.imgmsg_to_cv2(color, "bgr8")
        depth_mm = self.bridge.imgmsg_to_cv2(depth, "passthrough")
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        p = self.get_parameter
        boxes = measure_boxes(bgr, depth_mm, fx, fy, cx, cy,
                              floor_depth=float(p("camera_height").value),
                              method=str(p("method").value),
                              min_height=float(p("min_height").value),
                              min_area_px=int(p("min_area_px").value),
                              top_tolerance=float(p("top_tolerance").value),
                              bias_px=float(p("bias_px").value))
        if len(boxes) != self.last_count:
            self.get_logger().info(f"measuring {len(boxes)} boxes")
            self.last_count = len(boxes)

        out = BoxMeasurementArray()
        out.header = color.header                       # same stamp and frame as the image
        for b in boxes:
            m = BoxMeasurement()
            m.id = b.id
            m.pose.position.x, m.pose.position.y, m.pose.position.z = b.center_opt
            m.pose.orientation.z, m.pose.orientation.w = math.sin(b.yaw_opt / 2), math.cos(b.yaw_opt / 2)
            m.length, m.width, m.height = b.length, b.width, b.height
            out.boxes.append(m)
        self.pub.publish(out)
        self.marker_pub.publish(self.make_markers(out))
        dbg = self.bridge.cv2_to_imgmsg(draw_measurements(bgr, boxes), "bgr8")
        dbg.header = color.header
        self.debug_pub.publish(dbg)

    @staticmethod
    def make_markers(arr: BoxMeasurementArray) -> MarkerArray:
        """A translucent cube per measured box (in the optical frame, z points down to the floor)."""
        ma = MarkerArray()
        clear = Marker()
        clear.header, clear.action = arr.header, Marker.DELETEALL
        ma.markers.append(clear)
        for b in arr.boxes:
            m = Marker()
            m.header, m.ns, m.id = arr.header, "measured_boxes", int(b.id)
            m.type, m.action = Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y = b.pose.position.x, b.pose.position.y
            m.pose.position.z = b.pose.position.z + b.height / 2      # top face + half height (z down)
            m.pose.orientation = b.pose.orientation
            m.scale.x, m.scale.y, m.scale.z = b.length, b.width, max(b.height, 0.01)
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.5
            ma.markers.append(m)
        return ma


def main():
    rclpy.init()
    node = BoxMeasurer()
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
