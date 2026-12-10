"""Grid planner and follower: A* on the inflated /map, shortcut, pure pursuit, replanning.

Subscribes:  /map            (nav_msgs/OccupancyGrid, from map_builder)
             /goal_pose      (geometry_msgs/PoseStamped, the goal box)
             /odom           (nav_msgs/Odometry, robot pose in odom)
Publishes:   /plan           (nav_msgs/Path, smoothed waypoints in odom, stamp of the map)
             /cmd_vel        (geometry_msgs/Twist)
             /nav/state      (std_msgs/String: IDLE, FOLLOWING, NO_PATH, ARRIVED)
             /nav/debug      (sensor_msgs/Image: inflated grid, plan, robot, lookahead point)

Design: map callback = plan or replan (only if the remaining path is blocked), timer at
control_hz = pure pursuit. The timer stops the robot if odometry or map are stale.
"""

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from bootcamp_pipeline.control import Watchdog, quaternion_to_yaw

from .logic import GridNavigator, GridSpec, ImageSpec, NavConfig, draw_navigation, grid_image


class GridPlanner(Node):
    def __init__(self):
        super().__init__("grid_planner")
        defaults = NavConfig()
        for name in ("robot_radius", "safety_margin", "lookahead", "max_v", "max_w", "goal_tol"):
            self.declare_parameter(name, float(getattr(defaults, name)))
        self.declare_parameter("connectivity", 8)
        self.declare_parameter("control_hz", 20.0)
        self.declare_parameter("stale_timeout", 1.0)

        p = {n: self.get_parameter(n).value for n in
             ("robot_radius", "safety_margin", "lookahead", "max_v", "max_w", "goal_tol", "connectivity")}
        self.nav = GridNavigator(NavConfig(**p))
        self.bridge = CvBridge()
        self.pose = None
        self.odom_watchdog = Watchdog(float(self.get_parameter("stale_timeout").value))
        self.map_watchdog = Watchdog(float(self.get_parameter("stale_timeout").value) * 2)
        self.start_time = None
        self.last_state = None

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, latched)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.plan_pub = self.create_publisher(Path, "/plan", latched)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/nav/state", 10)
        self.debug_pub = self.create_publisher(Image, "/nav/debug", 10)
        self.create_timer(1.0 / float(self.get_parameter("control_hz").value), self.on_timer)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     quaternion_to_yaw(q.x, q.y, q.z, q.w))
        self.odom_watchdog.feed(self.now())

    def on_goal(self, msg: PoseStamped):
        if self.nav.goal_xy is None:                 # the goal box does not move: keep the first one
            self.nav.set_goal((msg.pose.position.x, msg.pose.position.y))
            self.get_logger().info(f"goal box at ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})")

    def on_map(self, msg: OccupancyGrid):
        self.map_watchdog.feed(self.now())
        if self.pose is None:
            return
        info = msg.info
        spec = GridSpec(info.resolution, info.origin.position.x, info.origin.position.y, info.height, info.width)
        data = np.asarray(msg.data, np.int16).reshape(info.height, info.width)
        grid = ((data >= 50) | (data < 0)).astype(np.uint8)        # unknown (-1) counts as occupied
        t = self.now()
        if self.nav.update_grid(grid, spec, self.pose[:2], t):
            e = self.nav.events[-1]
            if self.start_time is None:
                self.start_time = t
            self.get_logger().info(f"plan ({e.reason}): {len(e.waypoints)} waypoints, "
                                   f"{e.result.cost * spec.resolution:.2f} m, {e.result.expanded} expanded, "
                                   f"{e.result.time_ms:.0f} ms")
            self.publish_plan(msg.header)
        elif self.nav.state == self.nav.NO_PATH and self.nav.events and self.nav.events[-1].t == t:
            self.get_logger().warn("no path to the goal, waiting for a new map", throttle_duration_sec=2.0)
        self.publish_debug(msg.header, spec)

    def publish_plan(self, header):
        path = Path()
        path.header = header
        for x, y in self.nav.waypoints:
            ps = PoseStamped()
            ps.header = header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.plan_pub.publish(path)

    def publish_debug(self, header, spec: GridSpec):
        if self.debug_pub.get_subscription_count() == 0:
            return
        scale = 6
        img = grid_image(self.nav.grid, self.nav.inflated, scale)
        ims = ImageSpec((spec.origin_x, spec.origin_x + spec.cols * spec.resolution,
                         spec.origin_y, spec.origin_y + spec.rows * spec.resolution), scale / spec.resolution)
        img = draw_navigation(img, ims, self.nav.waypoints, self.pose, self.nav.goal_xy, self.nav.pursuit.target,
                              f"{self.nav.state}  replanificaciones {self.nav.replans}")
        out = self.bridge.cv2_to_imgmsg(img, "bgr8")
        out.header = header
        self.debug_pub.publish(out)

    def on_timer(self):
        t = self.now()
        cmd = Twist()
        if self.pose is not None and not self.odom_watchdog.expired(t) and not self.map_watchdog.expired(t):
            v, w = self.nav.command(*self.pose)
            cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)                     # zeros when stale, idle or arrived
        state = self.nav.state
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            extra = ""
            if state == self.nav.ARRIVED and self.start_time is not None:
                extra = f" in {t - self.start_time:.1f} s, replans {self.nav.replans}"
            self.get_logger().info(f"state {self.last_state} -> {state}{extra}")
            self.last_state = state

    def stop(self):
        """Publish zeros: never leave the robot moving. After Ctrl+C the context may be gone."""
        try:
            self.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass


def main():
    rclpy.init()
    node = GridPlanner()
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
