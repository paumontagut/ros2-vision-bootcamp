"""Conveyor tracker: overhead image in, tracks, pick events, counts and a debug image out.

Subscribes:  /camera/image_raw     (sensor_msgs/Image, sensor QoS)
             /camera/camera_info   (sensor_msgs/CameraInfo) intrinsics, read once
             TF odom -> camera_optical_frame (camera pose, read once: the camera is fixed)
Publishes:   /conveyor/tracks       (geometry_msgs/PoseArray, frame odom, piece tops, stamp of the image)
             /conveyor/pick_events  (std_msgs/String, JSON {id, color, t_cross, y_cross, t_decision, eta, speed})
             /conveyor/counts       (std_msgs/String, JSON {"red": n, ..., "total": n, "speed": m/s})
             /conveyor/debug_image  (sensor_msgs/Image)

All times come from the image stamp (capture time), never from now(): the
image is always some tens of ms old when the callback runs, and a prediction
made with now() would be late by exactly that delay.
"""

import json

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .logic import ConveyorPipeline, PipelineConfig, PlaneProjector, draw_debug, quaternion_to_matrix


class ConveyorTracker(Node):
    def __init__(self):
        super().__init__("conveyor_tracker")
        self.declare_parameter("colors", ["red", "green", "blue", "yellow"])
        self.declare_parameter("world_frame", "odom")
        self.declare_parameter("belt_y", [-0.25, 0.25])
        self.declare_parameter("plane_height", 0.06)       # height of the piece tops (m)
        self.declare_parameter("tracker", "kalman")         # kalman or centroid
        self.declare_parameter("max_dist", 0.05)
        self.declare_parameter("max_missed", 8)
        self.declare_parameter("min_hits", 3)
        self.declare_parameter("speed_window", 3.0)
        self.declare_parameter("count_line_x", 0.0)
        self.declare_parameter("count_hysteresis", 0.02)
        self.declare_parameter("pick_line_x", 1.25)
        self.declare_parameter("commit_x", 0.55)
        self.declare_parameter("top_face", True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = PipelineConfig(
            colors=tuple(g("colors")), belt_y=tuple(float(v) for v in g("belt_y")), top_face=bool(g("top_face")),
            tracker=str(g("tracker")), max_dist=float(g("max_dist")), max_missed=int(g("max_missed")),
            min_hits=int(g("min_hits")), speed_window=float(g("speed_window")),
            count_line_x=float(g("count_line_x")), count_hysteresis=float(g("count_hysteresis")),
            pick_line_x=float(g("pick_line_x")), commit_x=float(g("commit_x")))
        self.world_frame = str(g("world_frame"))
        self.plane_height = float(g("plane_height"))
        self.pipeline = ConveyorPipeline(self.cfg)
        self.K = None

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.tracks_pub = self.create_publisher(PoseArray, "/conveyor/tracks", 10)
        self.events_pub = self.create_publisher(String, "/conveyor/pick_events", 10)
        self.counts_pub = self.create_publisher(String, "/conveyor/counts", 10)
        self.debug_pub = self.create_publisher(Image, "/conveyor/debug_image", 10)
        self.get_logger().info(f"tracker={self.cfg.tracker} pick line x={self.cfg.pick_line_x} m")

    def on_info(self, msg: CameraInfo):
        if self.K is None:
            self.K = np.array(msg.k, float).reshape(3, 3)
            self.size = (msg.width, msg.height)

    def build_projector(self, frame_id: str) -> bool:
        """Camera pose from TF + K -> homography from pixels to the plane of the piece tops."""
        try:
            tf = self.tf_buffer.lookup_transform(self.world_frame, frame_id, Time(), timeout=Duration(seconds=0.0))
        except TransformException as e:
            self.get_logger().warn(f"waiting for TF {self.world_frame} -> {frame_id}: {e}", throttle_duration_sec=2.0)
            return False
        q, t = tf.transform.rotation, tf.transform.translation
        R = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        self.pipeline.projector = PlaneProjector(self.K, R, np.array([t.x, t.y, t.z]), self.plane_height, *self.size)
        self.get_logger().info(f"camera at z={t.z:.3f} m, projecting on plane z={self.plane_height} m")
        return True

    def on_image(self, msg: Image):
        if self.K is None:
            return
        if self.pipeline.projector is None and not self.build_projector(msg.header.frame_id):
            return
        stamp = Time.from_msg(msg.header.stamp)
        t = stamp.nanoseconds * 1e-9                     # capture time, the clock of every prediction
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        res = self.pipeline.process(frame, t)
        latency_ms = (self.get_clock().now() - stamp).nanoseconds * 1e-6

        tracks = PoseArray()
        tracks.header.stamp, tracks.header.frame_id = msg.header.stamp, self.world_frame
        for tr in res.tracks:
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(tr.x), float(tr.y), self.plane_height
            p.orientation.w = 1.0
            tracks.poses.append(p)
        self.tracks_pub.publish(tracks)

        for ev in res.events:
            self.events_pub.publish(String(data=json.dumps(ev.as_dict())))
            self.get_logger().info(f"pick event {ev.as_dict()}")
        counts = {c: res.counts.get(c, 0) for c in self.cfg.colors}
        counts["total"] = sum(res.counts.values())
        counts["speed"] = round(res.belt_v[0], 4) if res.belt_v else None
        self.counts_pub.publish(String(data=json.dumps(counts)))

        debug = self.bridge.cv2_to_imgmsg(draw_debug(frame, res, self.pipeline.projector, self.cfg, latency_ms),
                                          encoding="bgr8")
        debug.header = msg.header
        self.debug_pub.publish(debug)
        self.get_logger().info(f"{len(res.tracks)} tracks, counts {counts}, latency {latency_ms:.0f} ms",
                               throttle_duration_sec=3.0)


def main():
    rclpy.init()
    node = ConveyorTracker()
    try:
        rclpy.spin(node)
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
