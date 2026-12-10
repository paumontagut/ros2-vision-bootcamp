"""Minimal node: publisher, subscriber, timer, parameters and live parameter changes.

Run:   python3 node_minimal.py
Try:   ros2 topic pub --once /in std_msgs/msg/String "{data: hola}"
       ros2 topic echo /out
       ros2 param set /minimal gain 3.0          (accepted)
       ros2 param set /minimal gain -1.0         (rejected by the callback)
"""

import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String


class Minimal(Node):
    def __init__(self):
        super().__init__("minimal")
        # Descriptor shows up in `ros2 param describe /minimal gain`.
        self.declare_parameter("gain", 1.0, ParameterDescriptor(description="must be >= 0"))
        self.declare_parameter("rate_hz", 2.0)
        self.add_on_set_parameters_callback(self.on_params)   # validate live changes

        self.pub = self.create_publisher(String, "/out", 10)
        self.sub = self.create_subscription(String, "/in", self.on_msg, 10)
        self.timer = self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.on_timer)
        self.last = "nothing yet"

    def on_params(self, params):
        for p in params:
            if p.name == "gain" and p.value < 0:
                return SetParametersResult(successful=False, reason="gain must be >= 0")
        return SetParametersResult(successful=True)

    def on_msg(self, msg: String):
        self.last = msg.data                     # keep callbacks short: store, do the work elsewhere
        self.get_logger().info(f"got '{msg.data}'")

    def on_timer(self):
        gain = self.get_parameter("gain").value  # read every time: live changes apply
        self.pub.publish(String(data=f"{self.last} x{gain}"))


def main():
    rclpy.init()
    node = Minimal()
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
