"""Control and decision helpers for the step between perception and action (no ROS).

Everything here is plain Python/NumPy so it can be unit tested and then called
from a node callback or timer. Times are in seconds, distances in meters or
pixels (said in each docstring), angles in radians.
"""

from __future__ import annotations

import math

import numpy as np

# --------------------------------------------------------------- basics


def clamp(x: float, low: float, high: float) -> float:
    """Limit x to [low, high]."""
    return max(low, min(high, x))


def deadzone(x: float, width: float) -> float:
    """0 if |x| < width, x otherwise. Stops jitter around the setpoint."""
    return 0.0 if abs(x) < width else x


def wrap_angle(a: float) -> float:
    """Angle wrapped to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) quaternion for a rotation about Z only."""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rotation about Z) of a quaternion."""
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# --------------------------------------------------------------- PID


class PID:
    """PID with output saturation and anti-windup (integral is clamped).

    P reacts to the current error, I removes steady offset, D damps fast changes.
    In a test a well saturated P (or a soft PI) is usually enough.
    """

    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 out_limit: float = math.inf, i_limit: float = math.inf):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit, self.i_limit = out_limit, i_limit
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        """Command for this error. dt in seconds (> 0)."""
        self.integral = clamp(self.integral + error * dt, -self.i_limit, self.i_limit)
        deriv = 0.0 if self.prev_error is None or dt <= 0 else (error - self.prev_error) / dt
        self.prev_error = error
        u = self.kp * error + self.ki * self.integral + self.kd * deriv
        return clamp(u, -self.out_limit, self.out_limit)


# --------------------------------------------------------------- decision helpers


class Hysteresis:
    """On/off decision with different thresholds to switch on and off (no flicker).

    Example: object is "close" when distance < 0.30 and stops being close only
    when distance > 0.40. Use on < off for "less than" signals.
    """

    def __init__(self, on: float, off: float, below: bool = True):
        self.on, self.off, self.below = on, off, below
        self.state = False

    def update(self, x: float) -> bool:
        if self.below:
            self.state = x < self.on if not self.state else not (x > self.off)
        else:
            self.state = x > self.on if not self.state else not (x < self.off)
        return self.state


class ConfirmCounter:
    """True only after n consecutive positive frames. One miss resets it."""

    def __init__(self, n: int = 4):
        self.n = n
        self.count = 0

    def update(self, detected: bool) -> bool:
        self.count = self.count + 1 if detected else 0
        return self.count >= self.n


class Watchdog:
    """Says when a signal stopped arriving. Call feed(t) on each message, expired(t) in a timer."""

    def __init__(self, timeout: float = 0.5):
        self.timeout = timeout
        self.last = None

    def feed(self, t: float):
        self.last = t

    def expired(self, t: float) -> bool:
        return self.last is None or t - self.last > self.timeout


# --------------------------------------------------------------- visual servoing


def servo_command(cx: float, area: float, image_width: int, target_area: float,
                  k_ang: float = 1.0, k_lin: float = 0.3, max_ang: float = 0.6,
                  max_lin: float = 0.15, dead: float = 0.07) -> tuple[float, float]:
    """(linear.x, angular.z) to center an object and approach it by apparent size.

    Horizontal error is normalized to [-1, 1] (positive = object to the right).
    Object to the right means turning right, which is a negative angular.z in a
    ROS base frame (z up). Check the sign on the real robot with a short test.
    """
    half = image_width / 2
    ex = deadzone((cx - half) / half, dead)
    ang = clamp(-k_ang * ex, -max_ang, max_ang)
    size_err = deadzone((target_area - area) / target_area, 0.1)
    lin = clamp(k_lin * size_err, -max_lin, max_lin)
    if abs(ex) > 0.5:  # far off center: turn first, do not drive blind
        lin = 0.0
    return lin, ang


def go_to_point(x: float, y: float, k_lin: float = 0.5, k_ang: float = 1.5,
                max_lin: float = 0.2, max_ang: float = 1.0, tol: float = 0.05) -> tuple[float, float, bool]:
    """(linear.x, angular.z, arrived) to reach (x, y) given in the robot frame (x forward, y left)."""
    dist = math.hypot(x, y)
    if dist <= tol:
        return 0.0, 0.0, True
    angle = math.atan2(y, x)
    ang = clamp(k_ang * angle, -max_ang, max_ang)
    lin = clamp(k_lin * dist, 0.0, max_lin) if abs(angle) < 0.5 else 0.0
    return lin, ang, False


class FollowerLogic:
    """State machine SEARCH -> CENTER -> APPROACH -> DONE with confirmation and timeout.

    step() takes the current detection (cx, area) or None and the time, and returns
    (state, linear, angular). It never stays stuck: losing the object for longer
    than lost_timeout goes back to SEARCH from any state.
    """

    SEARCH, CENTER, APPROACH, DONE = "SEARCH", "CENTER", "APPROACH", "DONE"

    def __init__(self, image_width: int, target_area: float, confirm_frames: int = 3,
                 center_tol: float = 0.07, lost_timeout: float = 0.5, search_speed: float = 0.3):
        self.w = image_width
        self.target_area = target_area
        self.confirm = ConfirmCounter(confirm_frames)
        self.center_tol = center_tol
        self.watchdog = Watchdog(lost_timeout)
        self.search_speed = search_speed
        self.state = self.SEARCH

    def step(self, detection, t: float) -> tuple[str, float, float]:
        seen = detection is not None
        confirmed = self.confirm.update(seen)
        if seen:
            self.watchdog.feed(t)
        if self.state != self.SEARCH and self.watchdog.expired(t):
            self.state = self.SEARCH
        if self.state == self.SEARCH:
            if confirmed:
                self.state = self.CENTER
            else:
                return self.state, 0.0, self.search_speed
        if not seen:  # inside the timeout: hold still and wait
            return self.state, 0.0, 0.0
        cx, area = detection
        ex = (cx - self.w / 2) / (self.w / 2)
        if self.state == self.CENTER and abs(ex) < self.center_tol:
            self.state = self.APPROACH
        if self.state == self.APPROACH and area >= 0.9 * self.target_area:
            self.state = self.DONE
        if self.state == self.DONE:
            return self.state, 0.0, 0.0
        lin, ang = servo_command(cx, area, self.w, self.target_area, dead=self.center_tol)
        if self.state == self.CENTER:
            lin = 0.0
        return self.state, lin, ang


# --------------------------------------------------------------- Kalman


class KalmanCV2D:
    """Constant velocity Kalman filter for a 2D point. State [x, y, vx, vy].

    predict(dt) moves the estimate forward, update(z) corrects it with a
    measurement. Use predict() alone when the detection is missing for a frame.
    """

    def __init__(self, q: float = 1.0, r: float = 4.0):
        self.x = None
        self.P = np.eye(4) * 100.0
        self.q, self.R = q, np.eye(2) * r
        self.H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], float)

    def predict(self, dt: float) -> np.ndarray:
        if self.x is None:
            return None
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * self.q
        return self.x[:2].copy()

    def update(self, z) -> np.ndarray:
        z = np.asarray(z, float)
        if self.x is None:
            self.x = np.array([z[0], z[1], 0.0, 0.0])
            return self.x[:2].copy()
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ self.H) @ self.P
        return self.x[:2].copy()
