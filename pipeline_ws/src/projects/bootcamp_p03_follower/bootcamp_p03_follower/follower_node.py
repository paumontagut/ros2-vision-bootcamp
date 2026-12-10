"""Visual follower: keep a colored target centered and at a fixed distance.

Subscribes:  /camera/image_raw        (sensor_msgs/Image, bgr8)
             /camera/depth/image_raw  (sensor_msgs/Image, 16UC1 mm, only with distance_mode depth)
             /camera/camera_info      (sensor_msgs/CameraInfo, intrinsics)
             /odom                    (nav_msgs/Odometry, to track the target in odom with Kalman)
Publishes:   /cmd_vel                 (geometry_msgs/Twist)
             /follower/state          (std_msgs/String: SEARCH, TRACK, PREDICT, HOLD, STOP)
             /follower/target         (geometry_msgs/PointStamped, Kalman estimate of the target in odom)
             /follower/debug_image    (sensor_msgs/Image, box, errors and state drawn)

    ros2 launch bootcamp_p03_follower follower.launch.py
    ros2 launch bootcamp_p03_follower follower.launch.py controller:=p distance_mode:=size

Design: the image callback only perceives (detection + distance) and updates the
filter. A timer at control_hz decides and publishes /cmd_vel, so the watchdog
fires even when no image arrives.
"""

import math

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, Twist
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .logic import PREDICT, CameraModel, FollowerConfig, FollowerCore, TargetSpec, draw_debug, perceive


class Follower(Node):
    def __init__(self):
        super().__init__("follower")
        defaults = FollowerConfig()
        for name in ("goal_distance", "kp_lin", "ki_lin", "kp_ang", "ki_ang", "max_lin", "max_ang",
                     "dead_lin", "dead_ang", "turn_first", "lost_timeout", "predict_horizon", "stop_time", "search_speed",
                     "kalman_q", "kalman_r"):
            self.declare_parameter(name, float(getattr(defaults, name)))
        self.declare_parameter("controller", defaults.controller)       # p | pi | p_dz_sat
        self.declare_parameter("confirm_frames", defaults.confirm_frames)
        self.declare_parameter("use_kalman", defaults.use_kalman)
        self.declare_parameter("distance_mode", "depth")                 # size | depth
        self.declare_parameter("colors", ["red"])
        self.declare_parameter("target_size", [0.35, 0.50, 0.25])        # width, height, length (m)
        self.declare_parameter("min_area", 300.0)
        self.declare_parameter("camera_mount", [0.10, 0.30, 0.05])       # x, z (m), pitch (rad) in base_link
        self.declare_parameter("control_hz", 20.0)

        cfg = FollowerConfig(**{k: self.get_parameter(k).value for k in FollowerConfig.__dataclass_fields__})
        w, h, ln = (float(v) for v in self.get_parameter("target_size").value)
        self.spec = TargetSpec(colors=tuple(self.get_parameter("colors").value), width=w, height=h, length=ln)
        mx, mz, pitch = (float(v) for v in self.get_parameter("camera_mount").value)
        self.cam = CameraModel(mount_x=mx, mount_z=mz, pitch=pitch)
        self.core = FollowerCore(cfg, self.cam, self.spec)
        self.mode = str(self.get_parameter("distance_mode").value)
        self.have_info = False
        self.pose = (0.0, 0.0, 0.0)
        self.last_state = None

        self.bridge = CvBridge()
        qos = qos_profile_sensor_data
        if self.mode == "depth":
            subs = [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos),
                    Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos)]
            self.sync = ApproximateTimeSynchronizer(subs, queue_size=10, slop=0.02)
            self.sync.registerCallback(self.on_images)
        else:
            self.create_subscription(Image, "/camera/image_raw", lambda m: self.on_images(m, None), qos)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/follower/state", 10)
        self.target_pub = self.create_publisher(PointStamped, "/follower/target", 10)
        self.debug_pub = self.create_publisher(Image, "/follower/debug_image", 10)
        self.create_timer(1.0 / float(self.get_parameter("control_hz").value), self.on_timer)
        self.last_cmd = None
        self.get_logger().info(f"following {self.spec.colors} at {cfg.goal_distance} m, "
                               f"controller {cfg.controller}, distance by {self.mode}")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_info(self, msg: CameraInfo):
        if not self.have_info:              # intrinsics do not change: read them once
            self.cam.width, self.cam.height = msg.width, msg.height
            self.cam.fx, self.cam.fy, self.cam.cx, self.cam.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
            self.have_info = True

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_images(self, color_msg: Image, depth_msg: Image | None):
        if not self.have_info:
            return
        bgr = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
        depth = None if depth_msg is None else self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")
        if depth is not None and depth.dtype != np.uint16:          # 32FC1 in meters -> mm
            depth = (np.nan_to_num(depth) * 1000.0).astype(np.uint16)
        t = Time.from_msg(color_msg.header.stamp).nanoseconds * 1e-9
        pu = self.core.predicted_u(t, self.pose)
        obs = perceive(bgr, depth, self.cam, self.spec, self.mode,
                       min_area=float(self.get_parameter("min_area").value), predicted_u=pu)
        self.core.on_frame(obs, t, self.pose)
        if self.debug_pub.get_subscription_count() > 0:
            dbg = draw_debug(bgr, obs, self.last_cmd, self.cam,
                             pu if self.last_cmd is not None and self.last_cmd.state == PREDICT else None,
                             self.core.cfg.goal_distance)
            out = self.bridge.cv2_to_imgmsg(dbg, "bgr8")
            out.header = color_msg.header                         # same stamp as the source image
            self.debug_pub.publish(out)

    def on_timer(self):
        stamp = self.get_clock().now()
        cmd = self.core.command(stamp.nanoseconds * 1e-9, self.pose)
        self.last_cmd = cmd
        twist = Twist()
        twist.linear.x, twist.angular.z = float(cmd.v), float(cmd.w)
        self.cmd_pub.publish(twist)
        self.state_pub.publish(String(data=cmd.state))
        if cmd.predicted is not None:
            p = PointStamped()
            p.header.stamp, p.header.frame_id = stamp.to_msg(), "odom"
            p.point.x, p.point.y, p.point.z = float(cmd.predicted[0]), float(cmd.predicted[1]), self.spec.height / 2
            self.target_pub.publish(p)
        if cmd.state != self.last_state:
            self.get_logger().info(f"state {self.last_state} -> {cmd.state} (losses: {self.core.losses})")
            self.last_state = cmd.state

    def stop(self):
        """Publish zeros: never leave the robot moving. After Ctrl+C the context may be gone."""
        try:
            self.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass


def main():
    rclpy.init()
    node = Follower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        try:
            node.destroy_node()
        except KeyboardInterrupt:  # Ctrl+C under ros2 launch: terminal and launch both send SIGINT
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
