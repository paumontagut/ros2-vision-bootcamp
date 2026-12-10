"""Fake differential robot: integrates /cmd_vel into odometry and broadcasts TF odom -> base_link.

Shows a dynamic TF broadcaster and nav_msgs/Odometry. Lets you close the loop
without a simulator: run it together with the follower or any cmd_vel publisher.

Run:   python3 fake_robot.py
Try:   ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
       ros2 topic echo /odom --once
       ros2 run tf2_ros tf2_echo odom base_link
       rviz2  (Fixed Frame = odom, add TF)
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from tf2_ros import TransformBroadcaster


class FakeRobot(Node):
    def __init__(self):
        super().__init__("fake_robot")
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("cmd_timeout", 0.5)    # stop if no cmd_vel for this long (watchdog)
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.last_cmd = self.get_clock().now()
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(self)
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)
        self.create_timer(self.dt, self.step)

    def on_cmd(self, msg: Twist):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.last_cmd = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        if (now - self.last_cmd).nanoseconds * 1e-9 > float(self.get_parameter("cmd_timeout").value):
            self.v = self.w = 0.0
        # Unicycle model: x forward, yaw counterclockwise (positive angular.z turns left).
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw = (self.yaw + self.w * self.dt + math.pi) % (2 * math.pi) - math.pi
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id, t.child_frame_id = "odom", "base_link"
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)

        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = FakeRobot()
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
