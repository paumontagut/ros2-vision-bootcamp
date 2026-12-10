"""Conveyor tracking logic without ROS: detect, track, estimate belt speed, count, predict picks.

A fixed camera looks down at a conveyor belt. Pieces move along world +x.
Every frame (with its capture time t, taken from the image stamp):

    detect_pieces()        color blobs -> positions in meters on the plane of the piece tops
    tracker.update()       stable ids (Kalman + Hungarian, or the simple CentroidTracker)
    BeltSpeedEstimator     one least squares fit of x(t) over all tracks -> belt velocity
    LineCounter            each id counted once when it crosses a line, with hysteresis
    predict_crossing()     when and where each piece will cross the pick line of the arm

ConveyorPipeline ties them together. The ROS node, the offline script and the
tests all import this module, so the logic exists in one place only.

The generic helpers (color masks, blobs, homography, CentroidTracker, Hungarian
assignment, Kalman filter) come from bootcamp_pipeline, the installed copy of
snippets/ (same code, so it works inside ROS and offline).
"""

from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass, field

import cv2
import numpy as np
from bootcamp_pipeline.algo import CentroidTracker, optimal_assignment
from bootcamp_pipeline.control import KalmanCV2D
from bootcamp_pipeline.vision import color_mask, find_blobs, pixel_to_plane, plane_homography

COLOR_BGR = {"red": (40, 40, 210), "green": (60, 170, 60), "blue": (200, 90, 30),
             "yellow": (40, 210, 230), "orange": (30, 130, 240)}

# --------------------------------------------------------------- geometry


def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """3x3 rotation matrix of a unit quaternion (x, y, z, w), the order used by ROS."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def ray_plane_point(u: float, v: float, K: np.ndarray, R_w_opt: np.ndarray, t_w_opt: np.ndarray,
                    z_plane: float) -> np.ndarray:
    """World point (x, y, z_plane) seen at pixel (u, v), intersecting its ray with the plane z = z_plane.

    R_w_opt, t_w_opt: pose of the optical frame in the world (what TF gives for world -> optical).
    """
    d_opt = np.linalg.solve(np.asarray(K, float), np.array([u, v, 1.0]))   # ray in the optical frame
    d_w = np.asarray(R_w_opt, float) @ d_opt
    if abs(d_w[2]) < 1e-9:
        raise ValueError("the ray is parallel to the plane")
    s = (z_plane - t_w_opt[2]) / d_w[2]
    if s <= 0:
        raise ValueError("the plane is behind the camera")
    return np.asarray(t_w_opt, float) + s * d_w


class PlaneProjector:
    """Pixel <-> meters on a horizontal plane (z = z_plane) through a homography.

    The homography is built from the 4 image corners intersected with the plane,
    using the intrinsics K and the camera pose. With a real camera you would get
    the same H from 4 measured points on the belt (plane_homography with a ruler).
    """

    def __init__(self, K, R_w_opt, t_w_opt, z_plane: float, width: int, height: int):
        self.width, self.height, self.z_plane = int(width), int(height), float(z_plane)
        px = np.array([[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]], float)
        world = np.array([ray_plane_point(u, v, K, R_w_opt, t_w_opt, z_plane)[:2] for u, v in px])
        self.H = plane_homography(px, world)            # pixel -> plane (meters)
        self.H_inv = np.linalg.inv(self.H)               # plane -> pixel
        self._band_cache: dict = {}

    def to_plane(self, u: float, v: float) -> np.ndarray:
        """(x, y) in meters of a pixel."""
        return np.asarray(pixel_to_plane(self.H, u, v), float)

    def to_pixel(self, x: float, y: float) -> tuple[float, float]:
        """Pixel (u, v) of a plane point in meters."""
        p = cv2.perspectiveTransform(np.array([[[x, y]]], np.float64), self.H_inv)[0, 0]
        return float(p[0]), float(p[1])

    def band_mask(self, y_min: float, y_max: float) -> np.ndarray:
        """uint8 mask (255 inside) of the pixels whose plane point has y_min < y < y_max (cached)."""
        key = (round(y_min, 4), round(y_max, 4))
        if key not in self._band_cache:
            u, v = np.meshgrid(np.arange(self.width, dtype=np.float64), np.arange(self.height, dtype=np.float64))
            pts = np.stack([u, v], axis=-1).reshape(-1, 1, 2)
            xy = cv2.perspectiveTransform(pts, self.H).reshape(self.height, self.width, 2)
            inside = (xy[..., 1] > y_min) & (xy[..., 1] < y_max)
            self._band_cache[key] = inside.astype(np.uint8) * 255
        return self._band_cache[key]


# --------------------------------------------------------------- detection


@dataclass
class Piece:
    """One detection on the belt: position in meters, color, and where it was in the image."""

    x: float
    y: float
    color: str
    u: float
    v: float
    area_px: float


def top_faces(bgr_roi: np.ndarray, mask_roi: np.ndarray, frac: float = 0.88) -> np.ndarray:
    """Mask of the top faces inside one color blob (uint8, 255 = top face).

    Seen from above, a box shows its top face and one side face (the one that
    faces the optical axis). With a light from above the sides are darker.
    Keeping only the pixels close to the blob's brightest value removes them.
    That does two things: the centroid is the center of the top face (not
    shifted toward the image center), and two touching pieces of the same
    color, merged into one blob by the side face between them, split again.
    """
    value = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)[..., 2].astype(np.float32)
    inside = mask_roi > 0
    if not inside.any():
        return np.zeros_like(mask_roi)
    thr = frac * np.percentile(value[inside], 95)
    top = (inside & (value >= thr)).astype(np.uint8) * 255
    return cv2.morphologyEx(top, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def detect_pieces(bgr: np.ndarray, projector: PlaneProjector, colors=("red", "green", "blue", "yellow"),
                  belt_y=(-0.25, 0.25), roi_margin: float = 0.02, min_area_px: float = 300.0,
                  border_px: int = 3, top_face: bool = True) -> list[Piece]:
    """Color pieces on the belt, in meters on the plane of the piece tops.

    belt_y: belt band in world y. Everything outside (shrunk by roi_margin) is
    masked out first, so the yellow belt edges and the floor never become blobs.
    Blobs touching the image border are dropped: half a piece gives a wrong centroid.
    top_face: use the top face of each blob (see top_faces), else the whole blob.
    """
    roi = projector.band_mask(belt_y[0] + roi_margin, belt_y[1] - roi_margin)
    masked = cv2.bitwise_and(bgr, bgr, mask=roi)
    h, w = bgr.shape[:2]
    out = []
    for color in colors:
        mask = color_mask(masked, color)
        for d in find_blobs(mask, min_area_px, label=color):
            x0, y0, bw, bh = d.bbox
            if x0 <= border_px or y0 <= border_px or x0 + bw >= w - border_px or y0 + bh >= h - border_px:
                continue
            parts = [(d.cx, d.cy, d.area)]
            if top_face:
                top = top_faces(bgr[y0:y0 + bh, x0:x0 + bw], mask[y0:y0 + bh, x0:x0 + bw])
                faces = find_blobs(top, 0.4 * min_area_px)
                if faces:
                    parts = [(x0 + f.cx, y0 + f.cy, f.area) for f in faces]
            for u, v, area in parts:
                x, y = projector.to_plane(u, v)
                out.append(Piece(float(x), float(y), color, float(u), float(v), float(area)))
    return out


# --------------------------------------------------------------- tracking


@dataclass
class Track:
    """A piece followed over time. x, y, vx, vy are the tracker's current estimate (m, m/s)."""

    id: int
    color: str
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    hits: int = 1
    missed: int = 0
    history: list = field(default_factory=list)      # (t, measured x, measured y)

    def confirmed(self, min_hits: int) -> bool:
        return self.hits >= min_hits


class KalmanHungarianTracker:
    """Tracks with one constant velocity Kalman filter each, matched by the Hungarian algorithm.

    Each frame: predict every track to the time t of the new image, build the
    cost matrix (distance between predicted positions and detections, huge if
    the colors differ), solve it with optimal_assignment, and reject pairs
    farther than max_dist (gating). Because the match uses where the piece
    SHOULD be now and not where it was, a jump of several frames does not swap ids.
    """

    BIG = 1e6

    def __init__(self, max_dist: float = 0.05, max_missed: int = 8, q: float = 0.05,
                 r: float = 0.003 ** 2, color_gate: bool = True):
        self.max_dist, self.max_missed = max_dist, max_missed
        self.q, self.r, self.color_gate = q, r, color_gate
        self.tracks: dict[int, Track] = {}
        self.filters: dict[int, KalmanCV2D] = {}
        self.last_t: float | None = None
        self._next = 0

    def _new_track(self, p: Piece, t: float, v_prior) -> None:
        kf = KalmanCV2D(q=self.q, r=self.r)
        kf.update([p.x, p.y])
        if v_prior is not None:      # a new piece moves with the belt: start with that speed
            kf.x[2:] = v_prior
            kf.P = np.diag([self.r, self.r, 0.02 ** 2, 0.02 ** 2])
        else:
            kf.P = np.diag([self.r, self.r, 0.5 ** 2, 0.5 ** 2])
        vx, vy = (float(v_prior[0]), float(v_prior[1])) if v_prior is not None else (0.0, 0.0)
        self.tracks[self._next] = Track(self._next, p.color, p.x, p.y, vx, vy, history=[(t, p.x, p.y)])
        self.filters[self._next] = kf
        self._next += 1

    def update(self, pieces: list[Piece], t: float, v_prior=None) -> list[Track]:
        dt = 0.0 if self.last_t is None else max(t - self.last_t, 0.0)
        self.last_t = t
        ids = list(self.tracks)
        pred = np.array([self.filters[i].predict(dt) if dt > 0 else self.filters[i].x[:2] for i in ids])
        pairs = []
        if ids and pieces:
            det = np.array([[p.x, p.y] for p in pieces])
            cost = np.linalg.norm(pred[:, None, :] - det[None, :, :], axis=2)
            if self.color_gate:
                same = np.array([[self.tracks[i].color == p.color for p in pieces] for i in ids])
                cost = np.where(same, cost, self.BIG)
            pairs = [(r, c) for r, c in optimal_assignment(cost) if cost[r, c] <= self.max_dist]
        used_t, used_d = {r for r, _ in pairs}, {c for _, c in pairs}
        for r, c in pairs:
            tid, p = ids[r], pieces[c]
            kf, tr = self.filters[tid], self.tracks[tid]
            kf.update([p.x, p.y])
            tr.x, tr.y, tr.vx, tr.vy = (float(v) for v in kf.x)
            tr.hits, tr.missed = tr.hits + 1, 0
            tr.history.append((t, p.x, p.y))
        for r, tid in enumerate(ids):
            if r not in used_t:                       # not seen: keep the prediction
                tr = self.tracks[tid]
                tr.x, tr.y = float(pred[r][0]), float(pred[r][1])
                tr.missed += 1
        for c, p in enumerate(pieces):
            if c not in used_d:
                self._new_track(p, t, v_prior)
        for tid in [i for i, tr in self.tracks.items() if tr.missed > self.max_missed]:
            del self.tracks[tid], self.filters[tid]
        return list(self.tracks.values())


class CentroidBaselineTracker:
    """The simple method: snippets' CentroidTracker (nearest last position, no time, no prediction).

    Wrapped so it returns the same Track objects as the Kalman tracker. The
    velocity is a finite difference of the last two measurements (display only).
    """

    def __init__(self, max_dist: float = 0.05, max_missed: int = 8):
        self.ct = CentroidTracker(max_dist=max_dist, max_missed=max_missed)
        self.tracks: dict[int, Track] = {}

    def update(self, pieces: list[Piece], t: float, v_prior=None) -> list[Track]:
        out = self.ct.update([(p.x, p.y) for p in pieces])
        for tid, pt in out.items():
            if self.ct.missed[tid] != 0:
                continue
            p = next(q for q in pieces if abs(q.x - pt[0]) < 1e-12 and abs(q.y - pt[1]) < 1e-12)
            tr = self.tracks.get(tid)
            if tr is None:
                self.tracks[tid] = Track(tid, p.color, p.x, p.y, history=[(t, p.x, p.y)])
                continue
            t0, x0, y0 = tr.history[-1]
            if t > t0:
                tr.vx, tr.vy = (p.x - x0) / (t - t0), (p.y - y0) / (t - t0)
            tr.x, tr.y, tr.color = p.x, p.y, p.color
            tr.hits, tr.missed = tr.hits + 1, 0
            tr.history.append((t, p.x, p.y))
        for tid in list(self.tracks):
            if tid not in out:
                del self.tracks[tid]
            elif self.ct.missed[tid] > 0:
                self.tracks[tid].missed = self.ct.missed[tid]
        return list(self.tracks.values())


# --------------------------------------------------------------- belt speed


class BeltSpeedEstimator:
    """Belt velocity from all tracks at once: x = a_i + vx * t (one offset per track, one shared speed).

    This is a least squares fit with a different intercept per track. Removing
    each track's mean (t - mean_t, x - mean_x) leaves one slope to estimate:
        vx = sum (t - t_i)(x - x_i) / sum (t - t_i)^2
    Only the last `window` seconds are used, so a speed change is followed.
    """

    def __init__(self, window: float = 3.0, min_points: int = 20):
        self.window, self.min_points = window, min_points
        self.samples: dict[int, list] = defaultdict(list)

    def add(self, track_id: int, t: float, x: float, y: float) -> None:
        self.samples[track_id].append((t, x, y))

    def estimate(self, t_now: float):
        """(vx, vy) in m/s, or None if there is not enough data yet."""
        num_x = num_y = den = 0.0
        n = 0
        for tid in list(self.samples):
            s = [p for p in self.samples[tid] if p[0] >= t_now - self.window]
            self.samples[tid] = s
            if not s:
                del self.samples[tid]
                continue
            if len(s) < 2:
                continue
            a = np.asarray(s, float)
            dt = a[:, 0] - a[:, 0].mean()
            num_x += float(dt @ (a[:, 1] - a[:, 1].mean()))
            num_y += float(dt @ (a[:, 2] - a[:, 2].mean()))
            den += float(dt @ dt)
            n += len(s)
        if n < self.min_points or den <= 1e-9:
            return None
        return num_x / den, num_y / den


# --------------------------------------------------------------- counting and prediction


class LineCounter:
    """Counts each track id once when it crosses x = x_line going forward, with hysteresis.

    An id is armed when seen at x < x_line - h and counted when later seen at
    x > x_line + h. Noise around the line cannot count it twice (the id is
    remembered) and a piece first seen already past the line is not counted.
    """

    def __init__(self, x_line: float, hysteresis: float = 0.02):
        self.x_line, self.h = x_line, hysteresis
        self.armed: set[int] = set()
        self.counted: set[int] = set()
        self.counts: dict[str, int] = defaultdict(int)

    def update(self, track: Track) -> bool:
        """True if this call counted the track."""
        if track.x < self.x_line - self.h:
            self.armed.add(track.id)
        elif track.x > self.x_line + self.h and track.id in self.armed and track.id not in self.counted:
            self.counted.add(track.id)
            self.counts[track.color] += 1
            return True
        return False

    @property
    def total(self) -> int:
        return sum(self.counts.values())


def predict_crossing(x: float, y: float, t: float, vx: float, vy: float, x_line: float):
    """(t_cross, y_cross) when a piece at (x, y) at time t reaches x = x_line, or None.

    t is the capture time of the image (its stamp), not the time we process it.
    """
    if vx <= 1e-4 or x >= x_line:
        return None
    dt = (x_line - x) / vx
    return t + dt, y + vy * dt


@dataclass
class PickEvent:
    """What the arm needs: which piece, where on the line (y) and when (t_cross, same clock as stamps)."""

    id: int
    color: str
    t_cross: float
    y_cross: float
    t_decision: float
    speed: float

    def as_dict(self) -> dict:
        return {"id": self.id, "color": self.color, "t_cross": round(self.t_cross, 4),
                "y_cross": round(self.y_cross, 4), "t_decision": round(self.t_decision, 4),
                "eta": round(self.t_cross - self.t_decision, 4), "speed": round(self.speed, 5)}


# --------------------------------------------------------------- pipeline


@dataclass
class PipelineConfig:
    colors: tuple = ("red", "green", "blue", "yellow")
    belt_y: tuple = (-0.25, 0.25)
    roi_margin: float = 0.02
    min_area_px: float = 300.0
    border_px: int = 3
    top_face: bool = True
    tracker: str = "kalman"            # kalman (Hungarian + Kalman) or centroid (CentroidTracker)
    max_dist: float = 0.05             # gating distance in meters
    max_missed: int = 8
    min_hits: int = 3
    speed_window: float = 3.0
    count_line_x: float = 0.0
    count_hysteresis: float = 0.02
    pick_line_x: float = 1.25
    commit_x: float = 0.55


@dataclass
class FrameResult:
    t: float
    pieces: list
    tracks: list                       # confirmed tracks
    events: list                       # PickEvent decided in this frame
    counts: dict
    belt_v: tuple | None
    predictions: dict                  # track id -> (t_cross, y_cross)
    newly_counted: list
    counted_ids: set = field(default_factory=set)


class ConveyorPipeline:
    """Detection, tracking, speed, counting and pick prediction for one camera stream."""

    def __init__(self, cfg: PipelineConfig, projector: PlaneProjector | None = None):
        self.cfg = cfg
        self.projector = projector
        if cfg.tracker == "kalman":
            self.tracker = KalmanHungarianTracker(cfg.max_dist, cfg.max_missed)
        elif cfg.tracker == "centroid":
            self.tracker = CentroidBaselineTracker(cfg.max_dist, cfg.max_missed)
        else:
            raise ValueError(f"unknown tracker '{cfg.tracker}'")
        self.speed = BeltSpeedEstimator(cfg.speed_window)
        self.counter = LineCounter(cfg.count_line_x, cfg.count_hysteresis)
        self.committed: set[int] = set()

    def process(self, bgr: np.ndarray, t: float) -> FrameResult:
        """Run one frame. t: capture time in seconds (image stamp)."""
        if self.projector is None:
            raise RuntimeError("set the projector (camera intrinsics and pose) first")
        c = self.cfg
        pieces = detect_pieces(bgr, self.projector, c.colors, c.belt_y, c.roi_margin,
                               c.min_area_px, c.border_px, c.top_face)
        v_prior = self.speed.estimate(t)
        tracks = [tr for tr in self.tracker.update(pieces, t, v_prior) if tr.confirmed(c.min_hits)]
        for tr in tracks:
            if tr.missed == 0:
                _, mx, my = tr.history[-1]
                self.speed.add(tr.id, t, mx, my)
        belt_v = self.speed.estimate(t)
        events, preds, newly = [], {}, []
        for tr in tracks:
            if self.counter.update(tr):
                newly.append(tr.id)
            vx, vy = belt_v if belt_v is not None else (tr.vx, tr.vy)
            pc = predict_crossing(tr.x, tr.y, t, vx, vy, c.pick_line_x)
            if pc is None:
                continue
            preds[tr.id] = pc
            if tr.x >= c.commit_x and tr.id not in self.committed and belt_v is not None:
                self.committed.add(tr.id)
                events.append(PickEvent(tr.id, tr.color, pc[0], pc[1], t, float(vx)))
        return FrameResult(t, pieces, tracks, events, dict(self.counter.counts), belt_v, preds, newly,
                           set(self.counter.counted))


# --------------------------------------------------------------- drawing


def id_color(track_id: int) -> tuple[int, int, int]:
    """A stable, well separated BGR color per id (golden angle in hue)."""
    hue = int((track_id * 137.508) % 180)
    hsv = np.uint8([[[hue, 200, 255]]])
    return tuple(int(c) for c in cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0])


# Spanish abbreviations for the debug image (cv2.putText cannot draw accents)
COLOR_ABBR = {"red": "Ro", "green": "Ve", "blue": "Az", "yellow": "Am", "orange": "Na"}


def draw_debug(bgr: np.ndarray, res: FrameResult, projector: PlaneProjector, cfg: PipelineConfig,
               latency_ms: float | None = None, label: str = "", trail: int = 15) -> np.ndarray:
    """Image with the count, commit and pick lines, the tracks with id and ETA, counts and speed."""
    img = bgr.copy()
    h, w = img.shape[:2]
    y0, y1 = cfg.belt_y

    def vline(x, color, text, thick=2):
        a, b = projector.to_pixel(x, y1), projector.to_pixel(x, y0)
        if 0 <= a[0] < w:
            cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), color, thick)
            cv2.putText(img, text, (int(a[0]) + 4, int(a[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1,
                        cv2.LINE_AA)
            return True
        return False

    vline(cfg.count_line_x, (255, 255, 255), "conteo")
    vline(cfg.commit_x, (0, 165, 255), "compromiso", 1)
    if not vline(cfg.pick_line_x, (60, 60, 255), "RECOGIDA", 3):
        ya = int(projector.to_pixel(0.0, 0.0)[1])
        cv2.arrowedLine(img, (w - 70, ya), (w - 8, ya), (60, 60, 255), 3, tipLength=0.35)
        cv2.putText(img, f"recogida x={cfg.pick_line_x:.2f} m", (w - 175, ya - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (60, 60, 255), 1, cv2.LINE_AA)
    for tr in res.tracks:
        u, v = projector.to_pixel(tr.x, tr.y)
        col = id_color(tr.id)
        cv2.circle(img, (int(u), int(v)), 7, col, -1)
        cv2.circle(img, (int(u), int(v)), 7, (0, 0, 0), 1)
        if len(tr.history) > 1:
            pts = np.array([projector.to_pixel(x, y) for _, x, y in tr.history[-trail:]], np.int32)
            cv2.polylines(img, [pts], False, col, 2)
        text = f"#{tr.id}"
        if tr.id in res.predictions:
            text += f" {res.predictions[tr.id][0] - res.t:.1f}s"
        if tr.id in res.counted_ids:
            text += " ok"
        cv2.putText(img, text, (int(u) - 18, int(v) - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, text, (int(u) - 18, int(v) - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
    panel = [f"t = {res.t:6.2f} s" + (f"   {label}" if label else "")]
    panel.append("v cinta = " + (f"{res.belt_v[0] * 100:5.1f} cm/s" if res.belt_v else "--"))
    panel.append("conteo: " + " ".join(f"{COLOR_ABBR.get(k, k[:2])} {res.counts.get(k, 0)}" for k in cfg.colors)
                 + f"  total {sum(res.counts.values())}")
    if latency_ms is not None:
        panel.append(f"latencia {latency_ms:5.0f} ms")
    panel_w = max(cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0][0] for s in panel) + 12
    cv2.rectangle(img, (0, 0), (panel_w, 18 * len(panel) + 8), (30, 30, 30), -1)
    for i, s in enumerate(panel):
        cv2.putText(img, s, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img
