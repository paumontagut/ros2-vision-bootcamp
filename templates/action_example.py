"""Action server and client with feedback, result and cancel (example_interfaces/Fibonacci).

Run the server:   python3 action_example.py server
Run the client:   python3 action_example.py client          (order 8)
                  python3 action_example.py client cancel   (cancels after the first feedback)
From terminal:    ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 5}" --feedback

The same client pattern works for Nav2 (nav2_msgs/action/NavigateToPose on
/navigate_to_pose) or MoveIt: only the action type, name and goal fields change.
"""

import sys
import time

import rclpy
from example_interfaces.action import Fibonacci
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


class Server(Node):
    def __init__(self):
        super().__init__("fibonacci_server")
        # Reentrant group + multithreaded executor: cancel requests are handled while execute runs.
        self.server = ActionServer(self, Fibonacci, "/fibonacci", execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=self.on_cancel,
                                   callback_group=ReentrantCallbackGroup())

    def on_goal(self, goal_request):
        return GoalResponse.ACCEPT if goal_request.order >= 0 else GoalResponse.REJECT

    def on_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        seq = [0, 1]
        feedback = Fibonacci.Feedback()
        for i in range(1, goal_handle.request.order):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info("goal canceled")
                return Fibonacci.Result(sequence=seq)
            seq.append(seq[i] + seq[i - 1])
            feedback.sequence = seq
            goal_handle.publish_feedback(feedback)
            time.sleep(0.3)                       # pretend this is slow work (fine here: own thread)
        goal_handle.succeed()
        return Fibonacci.Result(sequence=seq)


class Client(Node):
    def __init__(self, cancel: bool):
        super().__init__("fibonacci_client")
        self.client = ActionClient(self, Fibonacci, "/fibonacci")
        self.cancel = cancel
        self.goal_handle = None              # not self.handle: that name is reserved by rclpy.Node
        self.done = False

    def send(self, order: int):
        if not self.client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("action server not available")
            self.done = True
            return
        goal = Fibonacci.Goal(order=order)
        self.client.send_goal_async(goal, feedback_callback=self.on_feedback).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().warn("goal rejected")
            self.done = True
            return
        self.goal_handle.get_result_async().add_done_callback(self.on_result)

    def on_feedback(self, fb_msg):
        self.get_logger().info(f"feedback {list(fb_msg.feedback.sequence)}")
        if self.cancel and self.goal_handle is not None:
            self.cancel = False
            self.goal_handle.cancel_goal_async()

    def on_result(self, future):
        # status: 4 SUCCEEDED, 5 CANCELED, 6 ABORTED (action_msgs/msg/GoalStatus)
        res = future.result()
        self.get_logger().info(f"result {list(res.result.sequence)} status {res.status}")
        self.done = True


def main():
    rclpy.init()
    try:
        if sys.argv[1:2] == ["server"]:
            executor = MultiThreadedExecutor()
            executor.add_node(Server())
            executor.spin()
        else:
            node = Client(cancel="cancel" in sys.argv)
            node.send(8)
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C or SIGTERM
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
