"""Pallet planner: measured boxes -> where to put each one on the pallet, and in which order.

Subscribes:  /boxes/measured        (bootcamp_p06_interfaces/BoxMeasurementArray)
Publishes:   /pallet/plan           (geometry_msgs/PoseArray, box centers in the pallet frame, arm order)
             /pallet/markers        (visualization_msgs/MarkerArray, pallet, boxes, order numbers, arm)
             /pallet/plan_image     (sensor_msgs/Image, top view of the plan)
             TF odom -> pallet      (static, from the pallet_pose parameter)
Services:    /plan_pallet           (bootcamp_p06_interfaces/PlanPallet)

With auto_plan the node plans by itself when the number of measured boxes changes,
so you see a plan without calling the service. The planning is logic.plan_pallet.
"""

import math

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from bootcamp_p06_interfaces.msg import BoxMeasurementArray
from bootcamp_p06_interfaces.srv import PlanPallet

from .logic import STRATEGIES, arm_sequence, box_color, draw_plan, plan_pallet


class PalletPlanner(Node):
    def __init__(self):
        super().__init__("pallet_planner")
        self.declare_parameter("pallet_size", [1.2, 0.8])            # m, x (long side) and y
        self.declare_parameter("pallet_pose", [1.6, -1.95, math.pi])  # x, y, yaw of the pallet corner in odom
        self.declare_parameter("arm_xy", [0.6, -0.45])               # arm base in the pallet frame
        self.declare_parameter("strategy", "random_search")
        self.declare_parameter("allow_rotation", True)
        self.declare_parameter("margin", 0.01)                       # m between boxes
        self.declare_parameter("size_safety", 0.003)                 # m added to measured sides (error)
        self.declare_parameter("iterations", 200)                    # tries of random_search
        self.declare_parameter("seed", 0)
        self.declare_parameter("auto_plan", True)
        self.declare_parameter("frame_id", "pallet")

        self.bridge = CvBridge()
        self.last_boxes = None          # latest BoxMeasurementArray
        self.plan = None                # (PlanResult, sequence, labels, heights)
        self.plan_stamp = None          # stamp of the measurement the plan comes from
        self.create_subscription(BoxMeasurementArray, "/boxes/measured", self.on_boxes, 10)
        self.create_service(PlanPallet, "/plan_pallet", self.on_plan_request)
        self.plan_pub = self.create_publisher(PoseArray, "/pallet/plan", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/pallet/markers", 10)
        self.image_pub = self.create_publisher(Image, "/pallet/plan_image", 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_pallet_tf()
        self.create_timer(1.0, self.publish_plan)    # RViz may start later: keep republishing

    # ------------------------------------------------------------ inputs

    def on_boxes(self, msg: BoxMeasurementArray):
        changed = self.last_boxes is None or len(msg.boxes) != len(self.last_boxes.boxes)
        self.last_boxes = msg
        if changed and bool(self.get_parameter("auto_plan").value) and msg.boxes:
            self.run_plan(self.measured_sizes(msg), [b.height for b in msg.boxes],
                          [f"B{b.id + 1:02d}" for b in msg.boxes], stamp=msg.header.stamp)

    def measured_sizes(self, msg: BoxMeasurementArray) -> list:
        """Measured footprints plus a safety allowance for the measurement error."""
        s = float(self.get_parameter("size_safety").value)
        return [(b.length + s, b.width + s) for b in msg.boxes]

    def on_plan_request(self, req: PlanPallet.Request, res: PlanPallet.Response):
        if len(req.lengths) != len(req.widths):
            res.success, res.message = False, "lengths and widths must have the same size"
            return res
        if req.lengths:
            sizes, heights = list(zip(req.lengths, req.widths)), [0.2] * len(req.lengths)
            labels = [f"#{i}" for i in range(len(sizes))]
            stamp = self.get_clock().now().to_msg()
        elif self.last_boxes is not None and self.last_boxes.boxes:
            boxes = self.last_boxes.boxes
            sizes, heights = self.measured_sizes(self.last_boxes), [b.height for b in boxes]
            labels = [f"B{b.id + 1:02d}" for b in boxes]
            stamp = self.last_boxes.header.stamp
        else:
            res.success, res.message = False, "no boxes in the request and none measured yet"
            return res
        strategy = req.strategy or str(self.get_parameter("strategy").value)
        if strategy not in STRATEGIES:
            res.success, res.message = False, f"unknown strategy '{strategy}', use one of {list(STRATEGIES)}"
            return res
        margin = req.margin if req.margin >= 0 else float(self.get_parameter("margin").value)
        result, sequence = self.run_plan(sizes, heights, labels, strategy, req.allow_rotation, margin,
                                         stamp)

        res.placements = self.plan_poses()
        ids = [int(b.id) for b in self.last_boxes.boxes] if not req.lengths else list(range(len(sizes)))
        res.box_ids = [ids[p.index] for p in sequence]
        res.placed_lengths = [p.length for p in sequence]
        res.placed_widths = [p.width for p in sequence]
        res.unplaced_ids = [ids[i] for i in result.unplaced]
        res.occupancy = result.occupancy
        res.success = True
        res.message = (f"{strategy}: {len(sequence)} placed, {len(result.unplaced)} do not fit, "
                       f"occupancy {result.occupancy * 100:.1f} %, {result.elapsed_ms:.0f} ms")
        return res

    # ------------------------------------------------------------ planning

    def run_plan(self, sizes, heights, labels, strategy=None, allow_rotation=None, margin=None, stamp=None):
        p = self.get_parameter
        strategy = strategy or str(p("strategy").value)
        allow_rotation = bool(p("allow_rotation").value) if allow_rotation is None else allow_rotation
        margin = float(p("margin").value) if margin is None else margin
        result = plan_pallet(sizes, tuple(p("pallet_size").value), strategy, allow_rotation, margin,
                             int(p("iterations").value), int(p("seed").value))
        sequence = arm_sequence(result.placements, tuple(p("arm_xy").value))
        self.plan = (result, sequence, labels, heights)
        self.plan_stamp = stamp
        self.get_logger().info(f"plan {strategy}: {len(sequence)} placed, {len(result.unplaced)} do not fit, "
                               f"occupancy {result.occupancy * 100:.1f} %, {result.elapsed_ms:.0f} ms")
        self.publish_plan()
        return result, sequence

    # ------------------------------------------------------------ outputs

    def header(self) -> Header:
        """Header in the pallet frame with the stamp of the measurement the plan comes from."""
        h = Header()
        h.stamp = self.plan_stamp if self.plan_stamp is not None else self.get_clock().now().to_msg()
        h.frame_id = str(self.get_parameter("frame_id").value)
        return h

    def plan_poses(self) -> PoseArray:
        arr = PoseArray()
        arr.header = self.header()
        if self.plan is None:
            return arr
        result, sequence, _, heights = self.plan
        for pl in sequence:
            pose = Pose()
            pose.position.x, pose.position.y = pl.center
            pose.position.z = float(heights[pl.index])            # top of the box: where the gripper releases
            yaw = math.pi / 2 if pl.rotated else 0.0
            pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            arr.poses.append(pose)
        return arr

    def publish_plan(self):
        if self.plan is None:
            return
        result, sequence, labels, heights = self.plan
        self.plan_pub.publish(self.plan_poses())
        self.marker_pub.publish(self.make_markers(sequence, labels, heights))
        img, _ = draw_plan(result.placements, tuple(self.get_parameter("pallet_size").value), 500, sequence,
                           tuple(self.get_parameter("arm_xy").value), labels=labels,
                           unplaced_count=len(result.unplaced))
        msg = self.bridge.cv2_to_imgmsg(img, "bgr8")
        msg.header = self.header()
        self.image_pub.publish(msg)

    def make_markers(self, sequence, labels, heights) -> MarkerArray:
        """Pallet board, one cube per box with its color, its order number on top and the arm base."""
        h = self.header()
        L, W = self.get_parameter("pallet_size").value
        ma = MarkerArray()
        clear = Marker()
        clear.header, clear.action = h, Marker.DELETEALL
        ma.markers.append(clear)

        board = Marker()
        board.header, board.ns, board.id, board.type = h, "pallet", 0, Marker.CUBE
        board.pose.position.x, board.pose.position.y, board.pose.position.z = L / 2, W / 2, -0.072
        board.pose.orientation.w = 1.0
        board.scale.x, board.scale.y, board.scale.z = float(L), float(W), 0.144   # EUR pallet height
        board.color.r, board.color.g, board.color.b, board.color.a = 0.84, 0.7, 0.5, 1.0
        ma.markers.append(board)

        for k, pl in enumerate(sequence):
            hb = float(heights[pl.index])
            b, g, r = box_color(pl.index)
            cube = Marker()
            cube.header, cube.ns, cube.id, cube.type = h, "boxes", k, Marker.CUBE
            cube.pose.position.x, cube.pose.position.y = pl.center
            cube.pose.position.z = hb / 2
            cube.pose.orientation.w = 1.0
            cube.scale.x, cube.scale.y, cube.scale.z = pl.length, pl.width, max(hb, 0.01)
            cube.color.r, cube.color.g, cube.color.b, cube.color.a = r / 255, g / 255, b / 255, 0.9
            ma.markers.append(cube)
            text = Marker()
            text.header, text.ns, text.id, text.type = h, "order", k, Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y = pl.center
            text.pose.position.z = hb + 0.08
            text.pose.orientation.w = 1.0
            text.scale.z = 0.08
            text.text = f"{k + 1}: {labels[pl.index]}"
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            ma.markers.append(text)

        ax, ay = self.get_parameter("arm_xy").value
        arm = Marker()
        arm.header, arm.ns, arm.id, arm.type = h, "arm", 0, Marker.CYLINDER
        arm.pose.position.x, arm.pose.position.y, arm.pose.position.z = float(ax), float(ay), 0.25
        arm.pose.orientation.w = 1.0
        arm.scale.x = arm.scale.y = 0.16
        arm.scale.z = 0.5
        arm.color.r = arm.color.g = arm.color.b = 0.3
        arm.color.a = 1.0
        ma.markers.append(arm)
        return ma

    def publish_pallet_tf(self):
        x, y, yaw = self.get_parameter("pallet_pose").value
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "odom", str(self.get_parameter("frame_id").value)
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.static_tf.sendTransform(t)


def main():
    rclpy.init()
    node = PalletPlanner()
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
