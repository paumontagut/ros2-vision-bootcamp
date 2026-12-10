"""Calling a service from inside a callback without deadlocking.

Run:   python3 service_example.py server     (terminal 1)
       python3 executors_example.py          (terminal 2)

The problem: with the default single threaded executor, a callback that waits
for a service result blocks the only thread, so the reply is never processed.

Two fixes, both shown here:
  1. call_async + add_done_callback: never wait. Works with any executor. Preferred.
  2. MultiThreadedExecutor + callbacks in different callback groups: the timer
     waits on the future while another thread processes the reply.
"""

import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger


class Caller(Node):
    def __init__(self):
        super().__init__("caller")
        self.client_group = MutuallyExclusiveCallbackGroup()
        self.timer_group = MutuallyExclusiveCallbackGroup()
        self.cli = self.create_client(Trigger, "/capture", callback_group=self.client_group)
        self.create_timer(1.0, self.fix_async, callback_group=self.timer_group)
        self.create_timer(1.5, self.fix_blocking_wait, callback_group=self.timer_group)

    def fix_async(self):
        """Option 1: fire and forget, handle the reply in a callback."""
        if not self.cli.service_is_ready():
            self.get_logger().warn("waiting for /capture", throttle_duration_sec=3.0)
            return
        self.cli.call_async(Trigger.Request()).add_done_callback(
            lambda f: self.get_logger().info(f"async reply: {f.result().message}"))

    def fix_blocking_wait(self):
        """Option 2: wait inside the callback. Only OK with MultiThreadedExecutor + separate groups."""
        if not self.cli.service_is_ready():
            return
        future = self.cli.call_async(Trigger.Request())
        start = time.time()
        while not future.done() and time.time() - start < 2.0:
            time.sleep(0.01)                  # another thread is processing the reply meanwhile
        msg = future.result().message if future.done() else "timeout"
        self.get_logger().info(f"blocking reply: {msg}")


def main():
    rclpy.init()
    node = Caller()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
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
