"""Service server and client (std_srvs/Trigger and std_srvs/SetBool).

Run the server:   python3 service_example.py server
Run the client:   python3 service_example.py client
From terminal:    ros2 service call /capture std_srvs/srv/Trigger
                  ros2 service call /enable std_srvs/srv/SetBool "{data: false}"

A service is a short request with a reply. Never call one and wait for the
result inside a callback with a single threaded executor: it deadlocks. Use
call_async + add_done_callback (below) or see executors_example.py.
"""

import sys

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import SetBool, Trigger


class Server(Node):
    def __init__(self):
        super().__init__("service_server")
        self.enabled = True
        self.count = 0
        self.create_service(Trigger, "/capture", self.on_capture)
        self.create_service(SetBool, "/enable", self.on_enable)

    def on_capture(self, request, response):
        if not self.enabled:
            response.success, response.message = False, "disabled"
            return response
        self.count += 1
        response.success, response.message = True, f"capture {self.count}"
        return response                          # always return the response object

    def on_enable(self, request, response):
        self.enabled = request.data
        response.success, response.message = True, f"enabled={self.enabled}"
        return response


class Client(Node):
    def __init__(self):
        super().__init__("service_client")
        self.cli = self.create_client(Trigger, "/capture")
        self.done = False
        if not self.cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("service /capture not available")
            self.done = True
            return
        future = self.cli.call_async(Trigger.Request())
        future.add_done_callback(self.on_reply)

    def on_reply(self, future):
        res = future.result()
        self.get_logger().info(f"success={res.success} message='{res.message}'")
        self.done = True


def main():
    rclpy.init()
    node = Server() if sys.argv[1:2] == ["server"] else Client()
    try:
        if isinstance(node, Server):
            rclpy.spin(node)
        else:
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.1)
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
