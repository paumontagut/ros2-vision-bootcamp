"""ROS 2 wrapper of sim_core: a robot with a camera in a small world, closed loop with /cmd_vel.

Subscribes:  /cmd_vel                  (geometry_msgs/Twist)  robot velocity, stops after cmd_timeout
Publishes:   /camera/image_raw         (sensor_msgs/Image, bgr8)
             /camera/camera_info       (sensor_msgs/CameraInfo)
             /camera/depth/image_raw   (sensor_msgs/Image, 16UC1 mm, aligned to color)
             /odom                     (nav_msgs/Odometry, perfect odometry = ground truth)
             /sim/top_view             (sensor_msgs/Image, bird's eye view for debugging and figures)
             /sim/ground_truth         (visualization_msgs/MarkerArray, objects in odom, for RViz)
             TF odom -> base_link (dynamic), base_link -> camera_link -> camera_optical_frame (static)
Services:    /sim/reset                (std_srvs/Trigger) reload the world file

    ros2 launch bootcamp_sim sim.launch.py world:=arena
    ros2 run rqt_image_view rqt_image_view /sim/top_view
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"
"""

import math
import os

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .sim_core import COLORS_BGR, render, top_view, world_from_dict


def resolve_world(name: str) -> str:
    """A world is a path to a YAML file or the name of one in share/bootcamp_sim/worlds."""
    if os.path.isfile(name):
        return name
    path = os.path.join(get_package_share_directory("bootcamp_sim"), "worlds", f"{name}.yaml")
    if not os.path.isfile(path):
        raise FileNotFoundError(f"world '{name}' not found (looked for {path})")
    return path


def yaw_quaternion(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class SimWorld(Node):
    def __init__(self):
        super().__init__("sim_world")
        self.declare_parameter("world", "arena")
        self.declare_parameter("camera_hz", 15.0)
        self.declare_parameter("physics_hz", 50.0)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("noise", 0.0)           # gaussian pixel noise (std, 0-255 units)
        self.declare_parameter("publish_depth", True)
        self.declare_parameter("top_view_extent", [-1.0, 4.0, -2.5, 2.5])

        self.bridge = CvBridge()
        self.load_world()
        self.last_cmd = None

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.image_pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.top_pub = self.create_publisher(Image, "/sim/top_view", 10)
        self.gt_pub = self.create_publisher(MarkerArray, "/sim/ground_truth", 10)
        self.create_service(Trigger, "/sim/reset", self.on_reset)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_static_tf()

        # Physics and rendering in different callback groups + MultiThreadedExecutor:
        # a slow render never delays the robot motion or /odom.
        self.dt = 1.0 / float(self.get_parameter("physics_hz").value)
        self.create_timer(self.dt, self.on_physics, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / float(self.get_parameter("camera_hz").value), self.on_camera,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.frame = 0
        self.get_logger().info(f"world '{self.world_path}' with {len(self.world.objects)} objects")

    def load_world(self):
        self.world_path = resolve_world(str(self.get_parameter("world").value))
        with open(self.world_path) as f:
            data = yaml.safe_load(f)
        self.world = world_from_dict(data)
        self.top_cfg = data.get("top_view", {})   # optional: {extent: [xmin, xmax, ymin, ymax], px_per_m: 120}

    # ------------------------------------------------------------- callbacks

    def on_cmd(self, msg: Twist):
        self.world.robot.command(msg.linear.x, msg.angular.z)
        self.last_cmd = self.get_clock().now()

    def on_reset(self, request, response):
        self.load_world()
        self.publish_static_tf()
        response.success, response.message = True, f"reloaded {self.world_path}"
        return response

    def on_physics(self):
        now = self.get_clock().now()
        timeout = float(self.get_parameter("cmd_timeout").value)
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds * 1e-9 > timeout:
            self.world.robot.command(0.0, 0.0)     # watchdog: no command, no motion
        self.world.step(self.dt)
        self.publish_odom(now.to_msg())

    def on_camera(self):
        stamp = self.get_clock().now().to_msg()
        img, depth = render(self.world, noise=float(self.get_parameter("noise").value))
        msg = self.bridge.cv2_to_imgmsg(img, "bgr8")
        msg.header.stamp, msg.header.frame_id = stamp, "camera_optical_frame"
        info = self.camera_info()
        info.header = msg.header
        self.image_pub.publish(msg)
        self.info_pub.publish(info)
        if self.get_parameter("publish_depth").value and self.depth_pub.get_subscription_count() > 0:
            dmsg = self.bridge.cv2_to_imgmsg(depth, "16UC1")
            dmsg.header = msg.header
            self.depth_pub.publish(dmsg)
        self.frame += 1
        if self.frame % 3 == 0:                  # debug outputs at a third of the camera rate
            if self.top_pub.get_subscription_count() > 0:
                ext = self.top_cfg.get("extent", self.get_parameter("top_view_extent").value)
                ext = tuple(float(v) for v in ext)
                ppm = int(self.top_cfg.get("px_per_m", 120))
                tmsg = self.bridge.cv2_to_imgmsg(top_view(self.world, extent=ext, px_per_m=ppm), "bgr8")
                tmsg.header.stamp, tmsg.header.frame_id = stamp, "odom"
                self.top_pub.publish(tmsg)
            self.gt_pub.publish(self.ground_truth(stamp))

    # ------------------------------------------------------------- messages

    def camera_info(self) -> CameraInfo:
        cam = self.world.camera
        info = CameraInfo()
        info.width, info.height = cam.width, cam.height
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [cam.fx, 0.0, cam.cx, 0.0, cam.fy, cam.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [cam.fx, 0.0, cam.cx, 0.0, 0.0, cam.fy, cam.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def publish_odom(self, stamp):
        r = self.world.robot
        q = yaw_quaternion(r.yaw)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", "base_link"
        t.transform.translation.x, t.transform.translation.y = float(r.x), float(r.y)
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.tf.sendTransform(t)
        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = float(r.x), float(r.y)
        o = odom.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(r.v), float(r.w)
        self.odom_pub.publish(odom)

    def publish_static_tf(self):
        cam = self.world.camera
        stamp = self.get_clock().now().to_msg()
        a = TransformStamped()
        a.header.stamp, a.header.frame_id, a.child_frame_id = stamp, "base_link", "camera_link"
        a.transform.translation.x, a.transform.translation.y, a.transform.translation.z = (
            float(cam.mount_x), float(cam.mount_y), float(cam.mount_z))
        a.transform.rotation.y, a.transform.rotation.w = math.sin(cam.pitch / 2), math.cos(cam.pitch / 2)
        b = TransformStamped()
        b.header.stamp, b.header.frame_id, b.child_frame_id = stamp, "camera_link", "camera_optical_frame"
        b.transform.rotation.x, b.transform.rotation.y, b.transform.rotation.z, b.transform.rotation.w = (
            -0.5, 0.5, -0.5, 0.5)                # roll -90, yaw -90: link (x fwd) to optical (z fwd)
        self.static_tf.sendTransform([a, b])

    def ground_truth(self, stamp) -> MarkerArray:
        arr = MarkerArray()
        for i, o in enumerate(self.world.objects):
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, "odom"
            m.ns, m.id, m.action = "sim_objects", i, Marker.ADD
            m.pose.position.x, m.pose.position.y = float(o.x), float(o.y)
            qx, qy, qz, qw = yaw_quaternion(o.yaw)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
            if o.kind == "box":
                m.type = Marker.CUBE
                m.pose.position.z = float(o.size[2] / 2)
                m.scale.x, m.scale.y, m.scale.z = (float(s) for s in o.size)
                b, g, r = COLORS_BGR.get(o.color, (128, 128, 128))
            else:
                m.type = Marker.CUBE
                m.pose.position.z = float(o.z_center)
                m.scale.x, m.scale.y, m.scale.z = 0.01, float(o.size[0] * 1.4), float(o.size[0] * 1.4)
                b, g, r = 230, 230, 230
            m.color.r, m.color.g, m.color.b, m.color.a = r / 255, g / 255, b / 255, 1.0
            arr.markers.append(m)
        return arr


def main():
    rclpy.init()
    node = SimWorld()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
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
