"""Visual follower logic without ROS: detect a colored target, estimate its distance, follow it.

Three pieces, each usable alone:
  * CameraModel: pinhole camera mounted on the robot with a small pitch. Converts
    pixels to a "level" camera frame (x forward, y left, z up, origin at the camera)
    and back.
  * perceive(): color mask, choose the target blob, estimate its distance by
    apparent size (height or area, pinhole model) and by the depth image.
  * FollowerCore: state machine SEARCH / TRACK / PREDICT / HOLD / STOP with
    N-frame confirmation, watchdog, constant velocity Kalman filter in the odom
    frame and three controllers (P, PI, P with dead zone and saturation).

The ROS node, the offline script and the tests all import this module. The
generic helpers (PID, Watchdog, KalmanCV2D, color_mask...) come from
bootcamp_pipeline, which is the installed copy of snippets/control_utils.py and
snippets/vision_utils.py.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np
from bootcamp_pipeline.control import PID, ConfirmCounter, KalmanCV2D, Watchdog, clamp, deadzone
from bootcamp_pipeline.vision import Detection, color_mask, find_blobs, median_depth

SEARCH, TRACK, PREDICT, HOLD, STOP = "SEARCH", "TRACK", "PREDICT", "HOLD", "STOP"

# optical (z forward, x right, y down) -> camera_link (x forward, y left, z up)
R_OPT_TO_LINK = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


# --------------------------------------------------------------- camera geometry


@dataclass
class CameraModel:
    """Pinhole intrinsics plus where the camera sits on the robot (base_link)."""

    width: int = 640
    height: int = 480
    fx: float = 500.0
    fy: float = 500.0
    cx: float = 320.0
    cy: float = 240.0
    mount_x: float = 0.10
    mount_z: float = 0.30
    pitch: float = 0.05      # rad, positive looks down

    def _r_level_link(self) -> np.ndarray:
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])

    def pixel_to_level(self, u: float, v: float, z_opt: float) -> np.ndarray:
        """3D point (level camera frame) of pixel (u, v) at optical depth z_opt (m)."""
        p_opt = np.array([(u - self.cx) / self.fx * z_opt, (v - self.cy) / self.fy * z_opt, z_opt])
        return self._r_level_link() @ (R_OPT_TO_LINK @ p_opt)

    def level_to_pixel(self, p_level) -> tuple[float, float] | None:
        """Pixel of a level-frame point, or None if it is behind the camera."""
        p_opt = R_OPT_TO_LINK.T @ (self._r_level_link().T @ np.asarray(p_level, float))
        if p_opt[2] <= 1e-6:
            return None
        return self.fx * p_opt[0] / p_opt[2] + self.cx, self.fy * p_opt[1] / p_opt[2] + self.cy


@dataclass
class TargetSpec:
    """What we follow: color and real size (m). length is along its walking direction."""

    colors: tuple = ("red",)
    width: float = 0.35
    height: float = 0.50
    length: float = 0.25


# --------------------------------------------------------------- perception


@dataclass
class Observation:
    """One detection of the target with every distance estimate (m, camera to target center)."""

    det: Detection
    u_err: float                 # px, blob center minus image center (+ = target on the right)
    d_height: float              # pinhole model with the box height in pixels
    d_area: float                # pinhole model with the blob area
    d_depth: float | None        # median of the depth image inside the box
    bearing: float               # rad, + = target on the left (REP 103)
    p_level: np.ndarray = field(repr=False)   # target center in the level camera frame for the chosen mode
    mode: str = "depth"

    @property
    def distance(self) -> float:
        return float(math.hypot(self.p_level[0], self.p_level[1]))


def distance_from_height(h_px: float, real_height: float, fy: float) -> float:
    """Optical depth (m) of an object of known height that spans h_px pixels: Z = fy * H / h."""
    return fy * real_height / max(h_px, 1.0)


def distance_from_area(area_px: float, real_w: float, real_h: float, fx: float, fy: float) -> float:
    """Optical depth (m) from the blob area, assuming the face W x H looks at the camera."""
    return math.sqrt(fx * fy * real_w * real_h / max(area_px, 1.0))


def choose_blob(blobs: list[Detection], predicted_u: float | None = None,
                gate_px: float = 150.0, policy: str = "nearest") -> Detection | None:
    """Pick the target among candidate blobs.

    policy "largest": the biggest blob (fine if nothing else has the color).
    policy "nearest": the blob closest to where we expect the target (predicted_u),
    within gate_px. Without a prediction it falls back to the largest.
    """
    if not blobs:
        return None
    if policy == "largest" or predicted_u is None:
        return blobs[0]                        # find_blobs sorts largest first
    best = min(blobs, key=lambda d: abs(d.cx - predicted_u))
    return best if abs(best.cx - predicted_u) <= gate_px else None


def is_partial(bbox, image_width: int, min_aspect: float = 0.45, border: int = 2) -> bool:
    """True if the blob looks cut: too narrow for its height, or touching the left/right border.

    The target is taller than it is wide from any side (0.25 to 0.35 m wide, 0.50 m
    tall), so width / height stays above 0.5. Something covering part of it, or the
    image edge, makes the blob narrower and moves its center: a bad measurement.
    """
    x, _, w, h = bbox
    return w / max(h, 1) < min_aspect or x <= border or x + w >= image_width - border


def perceive(bgr: np.ndarray, depth_mm: np.ndarray | None, cam: CameraModel, spec: TargetSpec,
             mode: str = "depth", min_area: float = 300.0, policy: str = "nearest",
             predicted_u: float | None = None, gate_px: float = 150.0,
             reject_partial: bool = True) -> Observation | None:
    """Detect the target and estimate its distance. mode: "size" (height) or "depth".

    Returns None if there is no blob of the color, if the blob is outside the gate
    around the prediction, or (reject_partial) if it looks partially hidden.
    """
    mask = None
    for color in spec.colors:
        m = color_mask(bgr, color)
        mask = m if mask is None else mask | m
    det = choose_blob(find_blobs(mask, min_area, label=spec.colors[0]), predicted_u, gate_px, policy)
    if det is None or (reject_partial and is_partial(det.bbox, cam.width)):
        return None
    x, y, w, h = det.bbox
    z_h = distance_from_height(h, spec.height, cam.fy)
    z_a = distance_from_area(det.area, spec.width, spec.height, cam.fx, cam.fy)
    z_d = None
    if depth_mm is not None:
        z = median_depth(depth_mm, det.bbox)
        z_d = None if z is None else z / 1000.0
    # The visible face is half a length in front of the center: add it along the ray.
    def center(z_opt: float) -> np.ndarray:
        p = cam.pixel_to_level(det.cx, det.cy, z_opt)
        r = math.hypot(p[0], p[1])
        p[:2] *= (r + spec.length / 2) / r
        return p

    use_depth = mode == "depth" and z_d is not None
    p_h, p_a = center(z_h), center(z_a)
    p_d = center(z_d) if z_d is not None else None
    p = p_d if use_depth else p_h
    return Observation(det=det, u_err=det.cx - cam.cx,
                       d_height=float(math.hypot(*p_h[:2])), d_area=float(math.hypot(*p_a[:2])),
                       d_depth=None if p_d is None else float(math.hypot(*p_d[:2])),
                       bearing=float(math.atan2(p[1], p[0])), p_level=p,
                       mode="depth" if use_depth else "size")


# --------------------------------------------------------------- frames


def camera_in_odom(pose: tuple[float, float, float], cam: CameraModel) -> tuple[float, float]:
    """Camera (x, y) in odom for a robot pose (x, y, yaw)."""
    x, y, yaw = pose
    return x + cam.mount_x * math.cos(yaw), y + cam.mount_x * math.sin(yaw)


def level_to_odom(p_level, pose, cam: CameraModel) -> np.ndarray:
    """(x, y) in odom of a point given in the level camera frame."""
    cx, cy = camera_in_odom(pose, cam)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([cx + c * p_level[0] - s * p_level[1], cy + s * p_level[0] + c * p_level[1]])


def odom_to_level(p_odom, pose, cam: CameraModel, z: float = 0.0) -> np.ndarray:
    """Point (x, y) in odom to the level camera frame, at height z above the floor."""
    cx, cy = camera_in_odom(pose, cam)
    dx, dy = p_odom[0] - cx, p_odom[1] - cy
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, z - cam.mount_z])


# --------------------------------------------------------------- follower


@dataclass
class FollowerConfig:
    """Gains and limits. Lateral error is normalized: ex = u_err / (width / 2), in [-1, 1]."""

    goal_distance: float = 1.0      # m, camera to target center
    controller: str = "pi"          # p | pi | p_dz_sat
    kp_lin: float = 0.8             # (m/s) per m of distance error
    ki_lin: float = 0.3
    kp_ang: float = 1.5             # (rad/s) per unit of normalized lateral error
    ki_ang: float = 0.4
    max_lin: float = 0.45           # m/s, used by pi and p_dz_sat
    max_ang: float = 1.2            # rad/s
    dead_lin: float = 0.05          # m, only p_dz_sat
    dead_ang: float = 0.05          # normalized, only p_dz_sat (16 px with 640 px)
    turn_first: float = 0.5         # p_dz_sat: |ex| above this, do not drive forward
    confirm_frames: int = 3
    lost_timeout: float = 0.5       # s without detection before STOP (without Kalman)
    use_kalman: bool = True
    predict_horizon: float = 1.5    # s of prediction allowed before STOP (with Kalman)
    kalman_q: float = 0.5           # acceleration noise ((m/s^2)^2)
    kalman_r: float = 0.003         # measurement noise (m^2)
    stop_time: float = 1.0          # s standing still after a loss, then SEARCH
    search_speed: float = 0.5       # rad/s


@dataclass
class Command:
    v: float
    w: float
    state: str
    u_err: float | None             # px used by the controller (measured or predicted)
    d_err: float | None             # m used by the controller
    predicted: np.ndarray | None    # Kalman target estimate in odom


class FollowerCore:
    """Call on_frame() for every camera frame and command() at the control rate."""

    def __init__(self, cfg: FollowerConfig, cam: CameraModel, spec: TargetSpec):
        self.cfg, self.cam, self.spec = cfg, cam, spec
        self.confirm = ConfirmCounter(cfg.confirm_frames)
        self.watchdog = Watchdog(cfg.predict_horizon if cfg.use_kalman else cfg.lost_timeout)
        self.kf = KalmanCV2D(q=cfg.kalman_q, r=cfg.kalman_r)
        self.kf_t = None
        self.state = SEARCH
        self.obs: Observation | None = None
        self.last_side = -1.0               # +1 target last seen on the right; default turn left
        self.stop_until = 0.0
        self.losses = 0
        self.last_cmd = (0.0, 0.0)
        self.t_prev = None
        self._make_pids()

    def _make_pids(self):
        c = self.cfg
        if c.controller == "p":
            self.pid_lin, self.pid_ang = PID(c.kp_lin), PID(c.kp_ang)
        elif c.controller == "pi":
            self.pid_lin = PID(c.kp_lin, c.ki_lin, out_limit=c.max_lin, i_limit=c.max_lin / max(c.ki_lin, 1e-6))
            self.pid_ang = PID(c.kp_ang, c.ki_ang, out_limit=c.max_ang, i_limit=c.max_ang / max(c.ki_ang, 1e-6))
        elif c.controller == "p_dz_sat":
            self.pid_lin, self.pid_ang = PID(c.kp_lin, out_limit=c.max_lin), PID(c.kp_ang, out_limit=c.max_ang)
        else:
            raise ValueError(f"unknown controller {c.controller}")

    # ----------------------------------------------------------- estimation

    def predicted_odom(self, t: float) -> np.ndarray | None:
        """Kalman target position extrapolated to time t (does not change the filter)."""
        if self.kf.x is None:
            return None
        return self.kf.x[:2] + self.kf.x[2:] * (t - self.kf_t)

    def predicted_u(self, t: float, pose) -> float | None:
        """Where the target should appear in the image now (px), for gating."""
        p = self.predicted_odom(t)
        if p is None or self.state in (SEARCH, STOP):
            return None
        px = self.cam.level_to_pixel(odom_to_level(p, pose, self.cam, self.spec.height / 2))
        return None if px is None else px[0]

    def on_frame(self, obs: Observation | None, t: float, pose) -> None:
        """Update the filter and the state with the result of one camera frame."""
        if self.kf_t is not None:
            self.kf.predict(t - self.kf_t)
        self.kf_t = t
        if obs is not None:
            self.kf.update(level_to_odom(obs.p_level, pose, self.cam))
            self.watchdog.feed(t)
            self.last_side = 1.0 if obs.u_err > 0 else -1.0
        self.obs = obs
        confirmed = self.confirm.update(obs is not None)
        if self.state in (SEARCH, STOP):
            if confirmed:
                self.state = TRACK
                self.pid_lin.reset()
                self.pid_ang.reset()
        elif obs is not None:
            self.state = TRACK
        else:
            self.state = PREDICT if self.cfg.use_kalman else HOLD

    # ----------------------------------------------------------- control

    def _control(self, u_err: float, d_err: float, dt: float, freeze_i: bool = False) -> tuple[float, float]:
        """(v, w) from the errors. freeze_i: do not integrate (the errors are only predicted)."""
        c = self.cfg
        saved = (self.pid_lin.integral, self.pid_ang.integral)
        ex = u_err / (self.cam.width / 2)
        if c.controller == "p_dz_sat":
            ex, d_err = deadzone(ex, c.dead_ang), deadzone(d_err, c.dead_lin)
        # target on the right (ex > 0) means turning right: negative angular.z (REP 103)
        w = -self.pid_ang.update(ex, dt)
        v = self.pid_lin.update(d_err, dt)
        if freeze_i:
            self.pid_lin.integral, self.pid_ang.integral = saved
        if c.controller == "p_dz_sat" and abs(ex) > c.turn_first:
            v = 0.0
        if c.controller != "p":
            v, w = clamp(v, -c.max_lin, c.max_lin), clamp(w, -c.max_ang, c.max_ang)
        return v, w

    def command(self, t: float, pose) -> Command:
        """Velocity command for time t and robot pose (x, y, yaw) in odom."""
        c = self.cfg
        dt = 1.0 / 15.0 if self.t_prev is None else max(t - self.t_prev, 1e-3)
        self.t_prev = t
        if self.state in (TRACK, PREDICT, HOLD) and self.watchdog.expired(t):
            self.state, self.stop_until = STOP, t + c.stop_time
            self.losses += 1
        if self.state == STOP and t >= self.stop_until:
            self.state = SEARCH
        pred = self.predicted_odom(t)
        u_err = d_err = None
        if self.state == TRACK and self.obs is not None:
            u_err, d_err = self.obs.u_err, self.obs.distance - c.goal_distance
            v, w = self._control(u_err, d_err, dt)
        elif self.state == PREDICT and pred is not None:
            p = odom_to_level(pred, pose, self.cam, self.spec.height / 2)
            px = self.cam.level_to_pixel(p)
            # behind the camera: aim with the bearing at the image edge
            u_err = px[0] - self.cam.cx if px is not None else -math.copysign(self.cam.cx, p[1])
            d_err = math.hypot(p[0], p[1]) - c.goal_distance
            v, w = self._control(u_err, d_err, dt, freeze_i=True)
        elif self.state == HOLD:
            v, w = self.last_cmd                 # keep the last command until the watchdog fires
        elif self.state == SEARCH:
            v, w = 0.0, -self.last_side * c.search_speed   # turn toward where it was last seen
        else:
            v, w = 0.0, 0.0
        if self.state in (STOP, SEARCH):
            self.pid_lin.reset()
            self.pid_ang.reset()
        self.last_cmd = (v, w)
        return Command(v, w, self.state, u_err, d_err, pred)


# --------------------------------------------------------------- debug image

STATE_COLORS = {SEARCH: (0, 200, 255), TRACK: (0, 200, 0), PREDICT: (255, 160, 0),
                HOLD: (200, 0, 200), STOP: (0, 0, 255)}


def draw_debug(bgr: np.ndarray, obs: Observation | None, cmd: Command | None, cam: CameraModel,
               pred_u: float | None = None, goal: float = 1.0) -> np.ndarray:
    """Image with the target box, the lateral error, the distance and the state drawn."""
    img = bgr.copy()
    h, w = img.shape[:2]
    cv2.line(img, (int(cam.cx), 0), (int(cam.cx), h), (255, 255, 255), 1)
    if obs is not None:
        x, y, bw, bh = obs.det.bbox
        cv2.rectangle(img, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
        cy = int(obs.det.cy)
        cv2.arrowedLine(img, (int(cam.cx), cy), (int(obs.det.cx), cy), (0, 255, 255), 2, tipLength=0.15)
        cv2.putText(img, f"{obs.distance:.2f} m ({obs.mode})", (x, max(y - 8, 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    if pred_u is not None and cmd is not None and cmd.state == PREDICT:
        cv2.drawMarker(img, (int(pred_u), int(cam.cy)), (255, 160, 0), cv2.MARKER_TILTED_CROSS, 26, 3)
        cv2.putText(img, "Kalman", (int(pred_u) + 12, int(cam.cy) - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (255, 160, 0), 2)
    cv2.rectangle(img, (0, 0), (w, 58), (30, 30, 30), -1)
    if cmd is not None:
        color = STATE_COLORS.get(cmd.state, (255, 255, 255))
        cv2.putText(img, cmd.state, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
        ex = "-" if cmd.u_err is None else f"{cmd.u_err:+.0f} px"
        ed = "-" if cmd.d_err is None else f"{cmd.d_err:+.2f} m"
        cv2.putText(img, f"lateral {ex}   error dist {ed} (objetivo {goal:.1f} m)", (140, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        cv2.putText(img, f"v {cmd.v:+.2f} m/s   w {cmd.w:+.2f} rad/s", (140, 48),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return img
