"""Docking to an ArUco marker: pure logic, no ROS.

Used by the ROS node (docking.py), by projects/02_docking_aruco/solve_offline.py
and by the tests. Everything works on NumPy arrays and small dataclasses.

Pipeline:
  image -> detect markers -> keep only target_id -> PnP (marker in optical frame)
  -> T_odom_optical (TF in ROS, the same chain by hand offline) -> marker in odom
  -> EMA filter with outlier gate -> standoff goal (0.40 m on the marker normal)
  -> state machine SEARCH -> APPROACH -> ALIGN -> DONE -> (v, w)

Frames (REP 103): odom and base_link are x forward, y left, z up. The optical
frame is z forward, x right, y down. The marker frame given by PnP has x to the
right and y up (as seen by someone facing it) and z out of the marker face,
towards the viewer. So the marker normal in odom is the third column of R_odom_marker.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

try:  # inside a sourced ROS workspace the snippets ship as part of bootcamp_pipeline
    from bootcamp_pipeline.algo import ExpFilter
    from bootcamp_pipeline.control import clamp, go_to_point, wrap_angle
    from bootcamp_pipeline.vision import detect_aruco, marker_pose
except ImportError:  # offline: repo snippets/ folder on sys.path (see solve_offline.py)
    from algo_utils import ExpFilter
    from control_utils import clamp, go_to_point, wrap_angle
    from vision_utils import detect_aruco, marker_pose

# Rotation of the optical frame expressed in camera_link (columns = optical axes in link).
# optical z (forward) = link x, optical x (right) = -link y, optical y (down) = -link z.
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


# ----------------------------------------------------------------- poses and transforms


@dataclass
class Pose2D:
    """A pose on the floor: x, y in meters, yaw in radians."""

    x: float
    y: float
    yaw: float

    def xy(self) -> np.ndarray:
        return np.array([self.x, self.y])


def make_T(R: np.ndarray, t) -> np.ndarray:
    """4x4 homogeneous transform from a 3x3 rotation and a translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, float).ravel()
    return T


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(pitch: float) -> np.ndarray:
    c, s = math.cos(pitch), math.sin(pitch)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def T_from_pose2d(p: Pose2D) -> np.ndarray:
    """T_odom_base from the robot pose on the floor."""
    return make_T(rot_z(p.yaw), [p.x, p.y, 0.0])


def T_base_optical(mount_x: float, mount_y: float, mount_z: float, pitch: float) -> np.ndarray:
    """T_base_optical = T_base_link (camera mount, pitch down > 0) @ T_link_optical."""
    T_base_link = make_T(rot_y(pitch), [mount_x, mount_y, mount_z])
    return T_base_link @ make_T(R_LINK_OPTICAL, [0.0, 0.0, 0.0])


def T_from_quaternion(t, q) -> np.ndarray:
    """4x4 transform from a translation (x, y, z) and a quaternion (x, y, z, w), e.g. a TF message."""
    x, y, z, w = q
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return make_T(R, t)


def T_optical_marker(rvec, tvec) -> np.ndarray:
    """Marker pose in the optical frame from solvePnP's rvec and tvec."""
    R, _ = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))
    return make_T(R, tvec)


@dataclass
class MarkerObs:
    """One marker pose in odom (projected on the floor) plus quality info."""

    x: float
    y: float
    yaw: float          # direction the marker faces (its normal), radians
    tilt: float         # |normal z|, 0 for a vertical marker
    range_m: float      # camera to marker distance (m)
    side_px: float      # apparent side length in pixels

    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)


def marker_in_odom(T_odom_opt: np.ndarray, rvec, tvec, side_px: float = 0.0) -> MarkerObs:
    """Chain T_odom_optical @ T_optical_marker and keep the horizontal part.

    The normal of a wall marker is horizontal, so its yaw is atan2(n_y, n_x).
    """
    T = T_odom_opt @ T_optical_marker(rvec, tvec)
    n = T[:3, 2]
    return MarkerObs(x=float(T[0, 3]), y=float(T[1, 3]), yaw=math.atan2(n[1], n[0]),
                     tilt=float(abs(n[2])), range_m=float(np.linalg.norm(tvec)), side_px=side_px)


# ----------------------------------------------------------------- detection


@dataclass
class MarkerDetection:
    marker_id: int
    corners: np.ndarray     # (4, 2) pixels, TL TR BR BL
    rvec: np.ndarray
    tvec: np.ndarray
    side_px: float


def detect_markers(gray: np.ndarray, K, dist, marker_size: float,
                   dictionary=cv2.aruco.DICT_4X4_50) -> list[MarkerDetection]:
    """All markers in the image with their PnP pose in the optical frame."""
    corners, ids = detect_aruco(gray, dictionary)
    out = []
    if ids is None:
        return out
    for c, marker_id in zip(corners, ids.ravel()):
        ok, rvec, tvec = marker_pose(c, marker_size, K, dist)
        if not ok:
            continue
        c = np.asarray(c, float).reshape(4, 2)
        side = float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)))
        out.append(MarkerDetection(int(marker_id), c, rvec, tvec, side))
    return out


def select_target(dets: list[MarkerDetection], target_id: int,
                  min_side_px: float) -> tuple[MarkerDetection | None, list[MarkerDetection]]:
    """(target, ignored). Wrong ids and markers too small for a reliable pose are ignored."""
    target, ignored = None, []
    for d in dets:
        if d.marker_id == target_id and d.side_px >= min_side_px and target is None:
            target = d
        else:
            ignored.append(d)
    return target, ignored


STATE_COLORS = {"SEARCH": (0, 165, 255), "APPROACH": (255, 140, 0), "ALIGN": (200, 0, 200),
                "DONE": (0, 170, 0), "FAILED": (0, 0, 220)}


def _label(img: np.ndarray, text: str, x: float, y: float, color, scale: float = 0.55):
    """Text on a white box, kept inside the image."""
    (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
    x = int(min(max(x, 2), img.shape[1] - tw - 4))
    y = int(min(max(y, th + 40), img.shape[0] - 4))
    cv2.rectangle(img, (x - 2, y - th - 4), (x + tw + 2, y + 4), (255, 255, 255), -1)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2)


def draw_debug(bgr: np.ndarray, target: MarkerDetection | None, ignored: list[MarkerDetection],
               K, dist, marker_size: float, state: str, info: str = "") -> np.ndarray:
    """Debug view: target in green with its axes, ignored markers in gray, state banner on top."""
    img = bgr.copy()
    dist = np.zeros(5) if dist is None or len(dist) == 0 else np.asarray(dist, float)
    for d in ignored:
        pts = d.corners.astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (150, 150, 150), 2)
        x, y = d.corners[0]
        _label(img, f"id {d.marker_id} ignorado", x, y - 10, (90, 90, 90), 0.5)
    if target is not None:
        pts = target.corners.astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (0, 200, 0), 3)
        cv2.drawFrameAxes(img, np.asarray(K, float).reshape(3, 3), dist, target.rvec, target.tvec, marker_size / 2)
        x, y = target.corners[0]
        _label(img, f"id {target.marker_id} estacion {np.linalg.norm(target.tvec):.2f} m", x, y - 10, (0, 140, 0))
    cv2.rectangle(img, (0, 0), (img.shape[1], 34), (30, 30, 30), -1)
    cv2.putText(img, state, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.75, STATE_COLORS.get(state, (255, 255, 255)), 2)
    cv2.putText(img, info, (150, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 235), 1)
    return img


# ----------------------------------------------------------------- filtering


class MarkerFilter:
    """EMA of the marker pose in odom with an outlier gate.

    The marker does not move in odom, so filtering there (not in the camera frame,
    which moves with the robot) is correct. Yaw is averaged as (cos, sin) so that
    +179 and -179 degrees average to 180 and not to 0. A measurement farther than
    `gate` meters from the estimate is rejected. After `reset_after` rejections in
    a row the filter restarts from the new value (the marker really moved).
    """

    def __init__(self, alpha: float = 0.3, gate: float = 0.30, gate_rel: float = 0.15, reset_after: int = 5):
        self.alpha, self.gate, self.gate_rel, self.reset_after = alpha, gate, gate_rel, reset_after
        self.reset()

    def reset(self):
        self.ema = ExpFilter(self.alpha)
        self.count = 0
        self.rejected_in_row = 0

    def update(self, m: MarkerObs) -> bool:
        """True if the measurement was accepted."""
        z = np.array([m.x, m.y, math.cos(m.yaw), math.sin(m.yaw)])
        if self.ema.value is not None and np.hypot(*(z[:2] - self.ema.value[:2])) > max(self.gate, self.gate_rel * m.range_m):
            self.rejected_in_row += 1
            if self.rejected_in_row < self.reset_after:
                return False
            self.reset()
        self.rejected_in_row = 0
        self.ema.update(z)
        self.count += 1
        return True

    def pose(self) -> Pose2D | None:
        v = self.ema.value
        return None if v is None else Pose2D(float(v[0]), float(v[1]), math.atan2(v[3], v[2]))


# ----------------------------------------------------------------- geometry of the goal


def standoff_goal(marker: Pose2D, standoff: float) -> Pose2D:
    """Where base_link must stop: `standoff` meters out along the marker normal, facing the marker."""
    return Pose2D(marker.x + standoff * math.cos(marker.yaw),
                  marker.y + standoff * math.sin(marker.yaw),
                  wrap_angle(marker.yaw + math.pi))


def to_robot_frame(robot: Pose2D, x: float, y: float) -> tuple[float, float]:
    """A point in odom expressed in base_link (x forward, y left)."""
    dx, dy = x - robot.x, y - robot.y
    c, s = math.cos(robot.yaw), math.sin(robot.yaw)
    return c * dx + s * dy, -s * dx + c * dy


def docking_errors(robot: Pose2D, marker: Pose2D, standoff: float) -> dict:
    """Final errors against a reference marker pose (ground truth in the simulator).

    distance: distance from base_link to the marker plane along its normal (target = standoff)
    along: distance - standoff (positive = stopped too far)
    lateral: sideways offset from the normal line (positive = to the marker's right as seen from the robot)
    yaw: robot heading minus the heading that faces the marker (radians)
    """
    n = np.array([math.cos(marker.yaw), math.sin(marker.yaw)])
    t = np.array([-n[1], n[0]])
    e = robot.xy() - marker.xy()
    dist = float(e @ n)
    return {"distance": dist, "along": dist - standoff, "lateral": float(e @ t),
            "position": float(np.hypot(dist - standoff, e @ t)),
            "yaw": wrap_angle(robot.yaw - (marker.yaw + math.pi))}


def expected_visible(robot: Pose2D, marker: Pose2D, mount_x: float, half_fov: float,
                     marker_half: float = 0.08, margin: float = math.radians(3), min_range: float = 0.25,
                     max_range: float = 4.0, max_view_angle: float = math.radians(45)) -> bool:
    """Should the camera see the whole marker now? Tells "lost" apart from "just out of view".

    marker_half: half the marker side (m). The whole square must be inside the field of view.
    """
    cx = robot.x + mount_x * math.cos(robot.yaw)
    cy = robot.y + mount_x * math.sin(robot.yaw)
    dx, dy = marker.x - cx, marker.y - cy
    rng = math.hypot(dx, dy)
    if not (min_range < rng < max_range):
        return False
    bearing = wrap_angle(math.atan2(dy, dx) - robot.yaw)
    view = abs(wrap_angle(math.atan2(-dy, -dx) - marker.yaw))   # 0 = camera right in front of the marker
    return abs(bearing) + math.atan2(marker_half, rng) < half_fov - margin and view < max_view_angle


def gate_command(v: float, w: float, inputs_fresh: bool) -> tuple[float, float]:
    """cmd_vel watchdog: no fresh images or TF means stop, never keep the last command."""
    return (v, w) if inputs_fresh else (0.0, 0.0)


def direct_command(robot: Pose2D, marker: Pose2D, stop_distance: float,
                   max_lin: float = 0.25, max_ang: float = 0.8) -> tuple[float, float, bool]:
    """The naive strategy (for comparison): drive at the marker and stop at stop_distance."""
    xr, yr = to_robot_frame(robot, marker.x, marker.y)
    d = math.hypot(xr, yr)
    if d <= stop_distance:
        return 0.0, 0.0, True
    lin, ang, _ = go_to_point(xr, yr, k_lin=0.8, k_ang=1.5, max_lin=max_lin, max_ang=max_ang, tol=0.0)
    return lin, ang, False


# ----------------------------------------------------------------- state machine


@dataclass
class DockingParams:
    target_id: int = 7
    marker_size: float = 0.16       # black square side (m)
    standoff: float = 0.40          # base_link to marker plane at the end (m)
    min_side_px: float = 12.0       # smaller markers give a poor pose: ignored
    max_tilt: float = 0.5           # |normal z| above this: not a wall marker, pose flipped
    ema_alpha: float = 0.3
    gate: float = 0.30
    confirm_frames: int = 3         # good measurements needed within confirm_window to leave SEARCH
    confirm_window: float = 0.6     # s (counting frames, not control ticks: rate independent)
    search_speed: float = 0.4       # rad/s
    search_timeout: float = 40.0    # s without finding it: FAILED
    approach_timeout: float = 60.0
    align_timeout: float = 15.0
    lost_timeout: float = 1.5       # s not seen while it should be visible: back to SEARCH
    memory_timeout: float = 15.0    # s not seen at all: back to SEARCH (odometry drifts)
    latch_radius: float = 0.15      # freeze the goal this close to it (no chasing pose noise)
    pos_tol: float = 0.010          # m, APPROACH done
    yaw_tol: float = math.radians(1.0)
    settle_time: float = 0.4        # s still after ALIGN before the final check
    replan_tol: float = 0.02        # m, final check: farther than this from the fresh goal -> APPROACH
    max_replans: int = 2
    k_lin: float = 0.8
    k_ang: float = 1.5
    k_align: float = 1.5
    max_lin: float = 0.25
    max_ang: float = 0.8
    min_align_w: float = 0.05
    mount_x: float = 0.10           # camera position on the robot, for expected_visible()
    half_fov: float = math.radians(32.6)


@dataclass
class StepOutput:
    state: str
    v: float
    w: float
    goal: Pose2D | None = None
    marker: Pose2D | None = None
    info: str = ""


@dataclass
class DockingLogic:
    """SEARCH -> APPROACH -> ALIGN -> DONE, with timeouts and back to SEARCH when the marker is lost.

    step(t, robot_pose, measurement_or_None) -> StepOutput. Call it at a fixed rate
    (20 Hz) with the robot pose in odom and the latest marker measurement in odom
    (None if no new image brought the target).
    """

    p: DockingParams = field(default_factory=DockingParams)

    SEARCH, APPROACH, ALIGN, DONE, FAILED = "SEARCH", "APPROACH", "ALIGN", "DONE", "FAILED"

    def __post_init__(self):
        self.filter = MarkerFilter(self.p.ema_alpha, self.p.gate)
        self.good_times: list[float] = []
        self.state = self.SEARCH
        self.t_state = None
        self.last_seen = None
        self.goal = None
        self.latched = False
        self.replans = 0
        self.search_dir = 1.0
        self.settle_start = None
        self.visible_since = None       # since when the marker should be in the image
        self.events: list[tuple[float, str, str, str]] = []     # (t, from, to, reason)

    # -------------------------------------------------------------- helpers

    def _go(self, t: float, new: str, reason: str):
        self.events.append((t, self.state, new, reason))
        self.state, self.t_state = new, t
        self.settle_start = None
        self.visible_since = None
        if new == self.SEARCH:
            self.filter.reset()
            self.good_times = []
            self.goal, self.latched = None, False

    def _lost(self, t: float, robot: Pose2D) -> str:
        """Reason to give up the current estimate, or ''.

        Not seeing the marker is only suspicious while it should be in the image. In
        APPROACH it can leave the field of view on purpose (driving to the side of it).
        """
        if self.last_seen is None:
            return "nunca visto"
        unseen = t - self.last_seen
        if unseen > self.p.memory_timeout:
            return f"sin verlo {unseen:.1f} s"
        m = self.filter.pose()
        if m is None or not expected_visible(robot, m, self.p.mount_x, self.p.half_fov, self.p.marker_size / 2):
            self.visible_since = None
            return ""
        if self.visible_since is None:
            self.visible_since = t
        if min(unseen, t - self.visible_since) > self.p.lost_timeout:
            return f"deberia verse, sin verlo {min(unseen, t - self.visible_since):.1f} s"
        return ""

    # -------------------------------------------------------------- main step

    def step(self, t: float, robot: Pose2D, meas: MarkerObs | None) -> StepOutput:
        p = self.p
        if self.t_state is None:
            self.t_state = t
        good = meas is not None and meas.tilt < p.max_tilt and self.filter.update(meas)
        if good:
            self.last_seen = t
            self.good_times.append(t)
        self.good_times = [g for g in self.good_times if t - g <= p.confirm_window]
        confirmed = len(self.good_times) >= p.confirm_frames
        marker = self.filter.pose()

        if self.state in (self.APPROACH, self.ALIGN):
            reason = self._lost(t, robot)
            if reason:
                if marker is not None:        # turn towards where it was last seen
                    xr, yr = to_robot_frame(robot, marker.x, marker.y)
                    self.search_dir = 1.0 if yr >= 0 else -1.0
                self._go(t, self.SEARCH, "perdido: " + reason)
                marker = None
        elapsed = t - self.t_state

        if self.state == self.SEARCH:
            if confirmed and marker is not None:
                self._go(t, self.APPROACH, f"objetivo confirmado {p.confirm_frames} frames")
                elapsed = 0.0
            elif elapsed > p.search_timeout:
                self._go(t, self.FAILED, "timeout de busqueda")
            else:
                return StepOutput(self.state, 0.0, self.search_dir * p.search_speed, None, marker, "girando")

        if self.state == self.APPROACH:
            if elapsed > p.approach_timeout:
                self._go(t, self.SEARCH, "timeout de aproximacion")
                return StepOutput(self.state, 0.0, 0.0)
            if not self.latched:
                self.goal = standoff_goal(marker, p.standoff)
            xr, yr = to_robot_frame(robot, self.goal.x, self.goal.y)
            if math.hypot(xr, yr) < p.latch_radius:
                self.latched = True
            v, w, arrived = go_to_point(xr, yr, k_lin=p.k_lin, k_ang=p.k_ang,
                                        max_lin=p.max_lin, max_ang=p.max_ang, tol=p.pos_tol)
            if not arrived:
                return StepOutput(self.state, v, w, self.goal, marker, f"objetivo a {math.hypot(xr, yr):.2f} m")
            self._go(t, self.ALIGN, "punto de standoff alcanzado")
            elapsed = 0.0

        if self.state == self.ALIGN:
            if elapsed > p.align_timeout:
                self._go(t, self.SEARCH, "timeout de alineado")
                return StepOutput(self.state, 0.0, 0.0)
            err = wrap_angle(self.goal.yaw - robot.yaw)
            if abs(err) > p.yaw_tol and self.settle_start is None:
                w = clamp(p.k_align * err, -p.max_ang, p.max_ang)
                w = math.copysign(max(abs(w), p.min_align_w), err)
                return StepOutput(self.state, 0.0, w, self.goal, marker, f"error de yaw {math.degrees(err):.1f} grados")
            if self.settle_start is None:
                self.settle_start = t
            if t - self.settle_start < p.settle_time:
                return StepOutput(self.state, 0.0, 0.0, self.goal, marker, "estabilizando")
            # final check with the best view we will get: close and head-on
            fresh = standoff_goal(marker, p.standoff)
            off = math.hypot(fresh.x - robot.x, fresh.y - robot.y)
            yaw_off = abs(wrap_angle(fresh.yaw - robot.yaw))
            if (off > p.replan_tol or yaw_off > 3 * p.yaw_tol) and self.replans < p.max_replans:
                self.replans += 1
                self._go(t, self.APPROACH, f"comprobacion final a {off * 100:.1f} cm, replanificar")
                self.goal, self.latched = fresh, True
                return StepOutput(self.state, 0.0, 0.0, self.goal, marker, "replanificar")
            self._go(t, self.DONE, f"atracado, comprobacion {off * 100:.1f} cm")

        info = {"DONE": "atracado", "FAILED": "fallido"}.get(self.state, self.state.lower())
        return StepOutput(self.state, 0.0, 0.0, self.goal, marker, info)
