"""Docking node: find the ArUco marker of the charging station and stop 0.40 m in front of it, facing it.

Subscribes:  /camera/image_raw     (sensor_msgs/Image)
             /camera/camera_info   (sensor_msgs/CameraInfo)
Uses TF:     odom <- camera_optical_frame at the image stamp (marker to odom)
             odom <- base_link, latest (robot pose for the controller)
Publishes:   /cmd_vel              (geometry_msgs/Twist)
             /docking/state        (std_msgs/String: SEARCH, APPROACH, ALIGN, DONE, FAILED)
             /docking/debug_image  (sensor_msgs/Image, markers, axes and state drawn)
             /docking/goal         (geometry_msgs/PoseStamped, standoff goal in odom)
             TF odom -> dock_marker (filtered marker pose)

All the decisions live in logic.py (no ROS). This file only moves data in and out.
"""

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from bootcamp_pipeline.control import Watchdog, quaternion_to_yaw, yaw_to_quaternion

from .logic import (DockingLogic, DockingParams, Pose2D, T_from_quaternion, detect_markers, draw_debug,
                    gate_command, marker_in_odom, select_target)


class Docking(Node):
    def __init__(self):
        super().__init__("docking")
        self.declare_parameter("target_id", 7)
        self.declare_parameter("marker_size", 0.16)
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("standoff", 0.40)
        self.declare_parameter("control_hz", 20.0)
        self.declare_parameter("image_timeout", 0.5)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("max_lin", 0.25)
        self.declare_parameter("max_ang", 0.8)
        self.declare_parameter("search_speed", 0.4)

        gp = self.get_parameter
        self.params = DockingParams(
            target_id=int(gp("target_id").value), marker_size=float(gp("marker_size").value),
            standoff=float(gp("standoff").value), max_lin=float(gp("max_lin").value),
            max_ang=float(gp("max_ang").value), search_speed=float(gp("search_speed").value))
        self.logic = DockingLogic(self.params)
        self.dictionary = getattr(cv2.aruco, str(gp("dictionary").value))
        self.odom_frame = str(gp("odom_frame").value)
        self.base_frame = str(gp("base_frame").value)

        self.bridge = CvBridge()
        self.K = None
        self.dist = None
        self.camera_frame = None
        self.mount_known = False
        self.pending = None                 # (stamp, MarkerDetection) waiting for TF at that stamp
        self.out = None
        self.image_watchdog = Watchdog(float(gp("image_timeout").value))
        self.last_state = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/docking/state", 10)
        self.debug_pub = self.create_publisher(Image, "/docking/debug_image", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/docking/goal", 10)
        self.create_timer(1.0 / float(gp("control_hz").value), self.on_timer)
        self.get_logger().info(f"docking to marker id {self.params.target_id}, standoff {self.params.standoff} m")

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------- inputs

    def on_info(self, msg: CameraInfo):
        self.K = np.array(msg.k, float).reshape(3, 3)
        self.dist = np.array(msg.d, float)
        self.camera_frame = msg.header.frame_id
        self.params.half_fov = math.atan2(msg.width / 2.0, self.K[0, 0])

    def on_image(self, msg: Image):
        if self.K is None:
            self.get_logger().warn("waiting for camera_info", throttle_duration_sec=2.0)
            return
        self.image_watchdog.feed(self.now_s())
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        dets = detect_markers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), self.K, self.dist,
                              self.params.marker_size, self.dictionary)
        target, ignored = select_target(dets, self.params.target_id, self.params.min_side_px)
        if target is not None:
            self.pending = (msg.header.stamp, msg.header.frame_id, target)
        state = self.logic.state
        info = self.out.info if self.out is not None else ""
        debug = draw_debug(frame, target, ignored, self.K, self.dist, self.params.marker_size, state, info)
        out = self.bridge.cv2_to_imgmsg(debug, "bgr8")
        out.header = msg.header                  # same stamp and frame as the image it comes from
        self.debug_pub.publish(out)

    def resolve_pending(self):
        """Marker to odom with TF at the image stamp. The robot may be turning: 'latest' would be wrong."""
        if self.pending is None:
            return None
        stamp, frame, target = self.pending
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, frame, Time.from_msg(stamp))
        except TransformException:
            age = self.now_s() - Time.from_msg(stamp).nanoseconds * 1e-9
            if age > 0.3:                        # TF never arrived for that stamp: drop it
                self.pending = None
            return None                          # not yet: try again next tick
        self.pending = None
        tr, q = tf.transform.translation, tf.transform.rotation
        T = T_from_quaternion((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
        return marker_in_odom(T, target.rvec, target.tvec, target.side_px)

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException as e:
            self.get_logger().warn(f"no TF {self.odom_frame} -> {self.base_frame}: {e}", throttle_duration_sec=2.0)
            return None
        if not self.mount_known and self.camera_frame:
            try:     # camera x offset on the robot, used to predict when the marker should be visible
                cam = self.tf_buffer.lookup_transform(self.base_frame, self.camera_frame, Time())
                self.params.mount_x = cam.transform.translation.x
                self.mount_known = True
            except TransformException:
                pass
        q = tf.transform.rotation
        return Pose2D(tf.transform.translation.x, tf.transform.translation.y,
                      quaternion_to_yaw(q.x, q.y, q.z, q.w))

    # ------------------------------------------------------------- control loop

    def on_timer(self):
        meas = self.resolve_pending()
        robot = self.robot_pose()
        fresh = robot is not None and not self.image_watchdog.expired(self.now_s())
        if fresh:
            self.out = self.logic.step(self.now_s(), robot, meas)
            self.publish_goal_and_marker()
        else:
            self.get_logger().warn("no images or no TF: stopping", throttle_duration_sec=2.0)
        cmd = Twist()
        if self.out is not None:                  # watchdog: zero velocity when inputs are stale
            cmd.linear.x, cmd.angular.z = gate_command(self.out.v, self.out.w, fresh)
        self.cmd_pub.publish(cmd)
        state = self.logic.state
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            reason = self.logic.events[-1][3] if self.logic.events else "start"
            self.get_logger().info(f"state {self.last_state} -> {state} ({reason})")
            self.last_state = state

    def publish_goal_and_marker(self):
        stamp = self.get_clock().now().to_msg()
        if self.out.goal is not None:
            g = PoseStamped()
            g.header.stamp, g.header.frame_id = stamp, self.odom_frame
            g.pose.position.x, g.pose.position.y = self.out.goal.x, self.out.goal.y
            o = g.pose.orientation
            o.x, o.y, o.z, o.w = yaw_to_quaternion(self.out.goal.yaw)
            self.goal_pub.publish(g)
        m = self.out.marker
        if m is not None:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.odom_frame, "dock_marker"
            t.transform.translation.x, t.transform.translation.y = m.x, m.y
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = yaw_to_quaternion(m.yaw)
            self.tf_broadcaster.sendTransform(t)

    def stop(self):
        if rclpy.ok():
            self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = Docking()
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
