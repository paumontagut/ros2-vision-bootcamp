"""Visual follower: blobs in, velocity commands out, with a state machine and a watchdog.

Subscribes:  /blobs                (bootcamp_interfaces/BlobArray from the detector)
Publishes:   /cmd_vel              (geometry_msgs/Twist)
             /follower/state       (std_msgs/String: SEARCH, CENTER, APPROACH, DONE)
Service:     /follower/set_target  (bootcamp_interfaces/SetTarget, change the color to follow)

    ros2 service call /follower/set_target bootcamp_interfaces/srv/SetTarget "{label: blue}"
    ros2 param set /follower target_area 8000.0

Design: the subscriber only stores the latest detection, a timer at control_hz
decides and publishes. Control runs at a fixed rate even if images are slow,
and the watchdog stops the robot when detections stop arriving.
"""

import rclpy
from bootcamp_interfaces.msg import BlobArray
from bootcamp_interfaces.srv import SetTarget
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String

from .control import FollowerLogic


class Follower(Node):
    def __init__(self):
        super().__init__("follower")
        self.declare_parameter("target_label", "red")
        self.declare_parameter("image_width", 640)
        self.declare_parameter("target_area", 6000.0)   # apparent area (px) at the goal distance
        self.declare_parameter("control_hz", 20.0)
        self.declare_parameter("lost_timeout", 0.5)

        self.logic = self.new_logic()
        self.latest = None           # (cx, area) of the chosen blob or None
        self.latest_time = None
        self.last_state = None

        self.create_subscription(BlobArray, "/blobs", self.on_blobs, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/follower/state", 10)
        self.create_service(SetTarget, "/follower/set_target", self.on_set_target)
        self.create_timer(1.0 / float(self.get_parameter("control_hz").value), self.on_timer)

    def new_logic(self) -> FollowerLogic:
        return FollowerLogic(image_width=int(self.get_parameter("image_width").value),
                             target_area=float(self.get_parameter("target_area").value),
                             lost_timeout=float(self.get_parameter("lost_timeout").value))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_blobs(self, msg: BlobArray):
        label = str(self.get_parameter("target_label").value)
        mine = [b for b in msg.blobs if b.label == label]
        self.latest = None
        if mine:
            best = max(mine, key=lambda b: b.area)      # biggest = closest, usually
            self.latest = (best.cx, best.area)
        self.latest_time = self.now()

    def on_timer(self):
        # A detection older than one control period is not "seen" in this step.
        fresh = self.latest if self.latest_time and self.now() - self.latest_time < 0.25 else None
        self.logic.target_area = float(self.get_parameter("target_area").value)   # live tuning
        state, lin, ang = self.logic.step(fresh, self.now())
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=state))
        if state != self.last_state:
            self.get_logger().info(f"state {self.last_state} -> {state}")
            self.last_state = state

    def on_set_target(self, request, response):
        if request.label not in ("red", "orange", "yellow", "green", "blue"):
            response.success = False
            response.message = f"unknown label {request.label}"
            return response
        self.set_parameters([Parameter("target_label", value=request.label)])
        self.logic = self.new_logic()            # start searching for the new target
        response.success = True
        response.message = f"following {request.label}"
        return response

    def stop(self):
        """Publish all zeros: never leave the robot moving. After Ctrl+C the context may be gone."""
        try:
            self.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass


def main():
    rclpy.init()
    node = Follower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C or SIGTERM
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
