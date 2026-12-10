"""Map builder: ceiling image -> nav_msgs/OccupancyGrid, plus the goal box position.

Subscribes:  /sim/top_view        (sensor_msgs/Image, bgr8, the "ceiling camera")
             /odom                (nav_msgs/Odometry, to erase the robot from the image)
Publishes:   /map                 (nav_msgs/OccupancyGrid, frame odom, 0 free / 100 occupied, transient local)
             /goal_pose           (geometry_msgs/PoseStamped, center of the green box, frame odom)
             /map_builder/debug   (sensor_msgs/Image, obstacle mask in red over the image)

In a real robot the image would come from a fixed camera on the ceiling (rectified to
the floor with a homography) or the grid would come from SLAM (slam_toolbox, map_server).
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from .logic import ImageSpec, build_map


def latched_qos() -> QoSProfile:
    """Like map_server: late subscribers (RViz) get the last map."""
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MapBuilder(Node):
    def __init__(self):
        super().__init__("map_builder")
        self.declare_parameter("extent", [-0.5, 4.5, -2.5, 2.5])   # must match sim_world top_view_extent
        self.declare_parameter("px_per_m", 120.0)
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("robot_erase_radius", 0.24)
        self.declare_parameter("goal_color", "green")
        self.declare_parameter("frame_id", "odom")

        self.bridge = CvBridge()
        self.robot_xy = None
        self.image_spec = ImageSpec(tuple(float(v) for v in self.get_parameter("extent").value),
                                    float(self.get_parameter("px_per_m").value))
        self.create_subscription(Image, "/sim/top_view", self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched_qos())
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", latched_qos())
        self.debug_pub = self.create_publisher(Image, "/map_builder/debug", 10)
        self.count = 0

    def on_odom(self, msg: Odometry):
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_image(self, msg: Image):
        bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        expected = (int(round((self.image_spec.extent[3] - self.image_spec.extent[2]) * self.image_spec.px_per_m)),
                    int(round((self.image_spec.extent[1] - self.image_spec.extent[0]) * self.image_spec.px_per_m)))
        if bgr.shape[:2] != expected:
            self.get_logger().warn(f"image {bgr.shape[:2]} but extent says {expected}: check top_view_extent",
                                   throttle_duration_sec=5.0)
            return
        m = build_map(bgr, self.image_spec, float(self.get_parameter("resolution").value), self.robot_xy,
                      float(self.get_parameter("robot_erase_radius").value),
                      str(self.get_parameter("goal_color").value))
        frame = str(self.get_parameter("frame_id").value)

        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = msg.header.stamp, frame
        grid.info.map_load_time = msg.header.stamp
        grid.info.resolution = float(m.spec.resolution)
        grid.info.width, grid.info.height = m.spec.cols, m.spec.rows
        grid.info.origin.position.x, grid.info.origin.position.y = m.spec.origin_x, m.spec.origin_y
        grid.info.origin.orientation.w = 1.0
        grid.data = (m.grid.astype(np.int8) * 100).ravel().tolist()     # row major, row 0 = origin row
        self.map_pub.publish(grid)

        if m.goal_xy is not None:
            goal = PoseStamped()
            goal.header = grid.header
            goal.pose.position.x, goal.pose.position.y = float(m.goal_xy[0]), float(m.goal_xy[1])
            goal.pose.orientation.w = 1.0
            self.goal_pub.publish(goal)

        if self.debug_pub.get_subscription_count() > 0:
            dbg = bgr.copy()
            dbg[m.mask > 0] = (0.5 * dbg[m.mask > 0] + (0, 0, 127)).astype(np.uint8)
            cv2.putText(dbg, f"mapa {m.spec.cols}x{m.spec.rows}, celda {m.spec.resolution:.2f} m", (8, dbg.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 160), 1)
            out = self.bridge.cv2_to_imgmsg(dbg, "bgr8")
            out.header = msg.header
            self.debug_pub.publish(out)
        self.count += 1
        if self.count == 1:
            self.get_logger().info(f"first map {m.spec.cols}x{m.spec.rows}, goal at {m.goal_xy}")


def main():
    rclpy.init()
    node = MapBuilder()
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
