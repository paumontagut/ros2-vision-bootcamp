"""Record a running conveyor_tracker: save images and check pick events against the simulator.

Start the launch first, then (same ROS_DOMAIN_ID):
    python3 projects/05_cinta_transportadora/capture_ros.py --seconds 40

Saves img/ros_debug.png (/conveyor/debug_image) and img/ros_top_view.png (/sim/top_view),
and for every /conveyor/pick_events message finds the true crossing time of that
piece from /sim/ground_truth (the marker of the same color closest to the
event's y, whose x crosses the pick line), and prints the error in ms.
"""

import argparse
import json
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "img")
COLORS = {"red": (210, 40, 40), "green": (60, 170, 60), "blue": (30, 90, 200), "yellow": (230, 210, 40)}


class Recorder(Node):
    def __init__(self, pick_x: float):
        super().__init__("p05_recorder")
        self.bridge, self.pick_x = CvBridge(), pick_x
        self.debug = self.top = None
        self.gt: dict[int, list] = {}           # marker id -> [(t, x, y, color)]
        self.events, self.counts, self.latest = [], None, None
        self.create_subscription(Image, "/conveyor/debug_image", self.on_debug, qos_profile_sensor_data)
        self.create_subscription(Image, "/sim/top_view", self.on_top, qos_profile_sensor_data)
        self.create_subscription(MarkerArray, "/sim/ground_truth", self.on_gt, 10)
        self.create_subscription(String, "/conveyor/pick_events", lambda m: self.events.append(json.loads(m.data)), 10)
        self.create_subscription(String, "/conveyor/counts", self.on_counts, 10)

    def on_debug(self, msg):
        self.debug = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_top(self, msg):
        self.top = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_counts(self, msg):
        self.counts = json.loads(msg.data)

    def on_gt(self, msg):
        for m in msg.markers:
            rgb = (round(m.color.r * 255), round(m.color.g * 255), round(m.color.b * 255))
            color = min(COLORS, key=lambda c: sum((a - b) ** 2 for a, b in zip(COLORS[c], rgb)))
            t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
            self.gt.setdefault(m.id, []).append((t, m.pose.position.x, m.pose.position.y, color))

    def true_crossing(self, ev):
        """Crossing time of the pick line by the GT piece of the same color and y, after the decision."""
        best = None
        for samples in self.gt.values():
            if samples[0][3] != ev["color"] or abs(samples[0][2] - ev["y_cross"]) > 0.03:
                continue
            for (t0, x0, *_), (t1, x1, *_) in zip(samples[:-1], samples[1:]):
                if x0 < self.pick_x <= x1 and x1 - x0 < 0.5 and t1 > ev["t_decision"]:
                    tc = t0 + (self.pick_x - x0) / (x1 - x0) * (t1 - t0)
                    if best is None or abs(tc - ev["t_cross"]) < abs(best - ev["t_cross"]):
                        best = tc
                    break
        return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--pick-x", type=float, default=1.25)
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args.pick_x)
    end = node.get_clock().now().nanoseconds * 1e-9 + args.seconds
    while rclpy.ok() and node.get_clock().now().nanoseconds * 1e-9 < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.debug is not None:
        cv2.imwrite(os.path.join(IMG, "ros_debug.png"), node.debug, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    if node.top is not None:
        h, w = node.top.shape[:2]          # default extent (-1, 4, -2.5, 2.5) at 120 px/m: crop the belt
        crop = node.top[int(1.7 * 120):int(3.3 * 120), 0:int(2.6 * 120)]
        cv2.imwrite(os.path.join(IMG, "ros_top_view.png"), crop)
    errs = []
    for ev in node.events:
        tc = node.true_crossing(ev)
        if tc is not None:
            errs.append((ev["t_cross"] - tc) * 1000.0)
            print(f"event id {ev['id']:3d} {ev['color']:6s} eta {ev['eta']:5.2f} s  error {errs[-1]:+7.1f} ms")
    print(f"pick events {len(node.events)}, checked against GT {len(errs)}")
    if errs:
        mean = sum(errs) / len(errs)
        print(f"crossing time error: mean {mean:+.1f} ms, max |err| {max(abs(e) for e in errs):.1f} ms")
    print(f"last counts {node.counts}")
    try:
        node.destroy_node()
    except KeyboardInterrupt:  # Ctrl+C under ros2 launch: terminal and launch both send SIGINT
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
