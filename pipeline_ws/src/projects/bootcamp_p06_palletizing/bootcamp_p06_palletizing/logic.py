"""Box measurement from a top-down RGBD camera and 2D pallet planning (no ROS).

Shared by the ROS nodes, the offline script (projects/06_paletizado/solve_offline.py)
and the unit tests, so the logic lives in one place.

Measurement:
    depth image -> objects above the floor -> top face of each box -> minAreaRect
    in metric coordinates on the plane of that face (pinhole at a known depth).

Planning (pallet frame: origin at one corner, x along the long side, y along the short side):
    fifo          arrival order, candidates at the corners of placed boxes
    greedy        biggest first, same candidates (snippets/algo_utils.place_rectangles)
    bottom_left   biggest first, candidates on the grid of all box edges (fills holes)
    random_search many random orders with bottom_left, keep the best one
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

try:  # inside ROS: the installed reference package
    from bootcamp_pipeline.algo import place_rectangles, rects_overlap
    from bootcamp_pipeline.vision import pixel_to_3d
except ImportError:  # offline: snippets/ is on sys.path
    from algo_utils import place_rectangles, rects_overlap
    from vision_utils import pixel_to_3d

EPS = 1e-9
STRATEGIES = ("fifo", "greedy", "bottom_left", "random_search")

# ----------------------------------------------------------------- measurement


@dataclass
class BoxMeasurement:
    """One box seen from above.

    center_px: (u, v) of the top face center. center_opt: (X, Y, Z) of that center
    in the camera optical frame (m). length >= width: sides of the top face (m).
    height: floor depth minus top depth (m). yaw_opt: angle of the long side in the
    optical x-y plane (rad). corners_px: 4 x 2 corners of the measured rectangle.
    """

    center_px: tuple
    center_opt: tuple
    length: float
    width: float
    height: float
    yaw_opt: float
    corners_px: np.ndarray
    mean_bgr: tuple = (128, 128, 128)
    id: int = 0


def estimate_floor_depth(depth_mm: np.ndarray) -> float:
    """Floor depth in meters as the median of valid pixels (the floor covers most of the image)."""
    vals = depth_mm[depth_mm > 0]
    return float(np.median(vals)) / 1000.0 if vals.size else 0.0


def object_mask(depth_mm: np.ndarray, floor_depth: float, min_height: float = 0.03) -> np.ndarray:
    """Pixels at least min_height above the floor (uint8 0/255)."""
    limit = (floor_depth - min_height) * 1000.0
    mask = ((depth_mm > 0) & (depth_mm < limit)).astype(np.uint8) * 255
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def _largest_contour(mask: np.ndarray):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    return max(contours, key=cv2.contourArea) if contours else None


def rect_in_plane(contour_px: np.ndarray, depth: float, fx: float, fy: float, cx: float, cy: float,
                  bias_px: float = 0.0):
    """minAreaRect of a pixel contour after back-projecting it to the plane z = depth (optical frame).

    Returns (center_xy, length, width, yaw) in meters and radians, length >= width.
    Working in meters (not pixels) keeps it right when fx != fy.
    bias_px: systematic size error in pixels (the mask edge is never exactly the real
    edge), measured once with a reference box (calibrate_bias_px) and subtracted here.
    """
    pts = contour_px.reshape(-1, 2).astype(np.float64)
    xy = np.column_stack([(pts[:, 0] - cx) / fx * depth, (pts[:, 1] - cy) / fy * depth])
    (mx, my), (a, b), _ = cv2.minAreaRect(xy.astype(np.float32))
    corners = cv2.boxPoints(((mx, my), (a, b), _)).astype(np.float64)
    e0, e1 = corners[1] - corners[0], corners[2] - corners[1]
    long_edge = e0 if np.linalg.norm(e0) >= np.linalg.norm(e1) else e1
    yaw = math.atan2(long_edge[1], long_edge[0])
    yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2           # a box is symmetric: keep [-90, 90)
    length, width = max(a, b), min(a, b)
    if bias_px:
        pix = depth / fx
        length, width = length - bias_px * pix, width - bias_px * pix
    return (float(mx), float(my)), float(length), float(width), yaw


def measure_boxes(bgr: np.ndarray, depth_mm: np.ndarray, fx: float, fy: float, cx: float, cy: float,
                  floor_depth: float | None = None, method: str = "corrected", min_height: float = 0.03,
                  min_area_px: int = 150, top_tolerance: float = 0.008,
                  bias_px: float = 0.0) -> list[BoxMeasurement]:
    """Measure every box in a top-down RGBD frame.

    method:
      "silhouette"  whole object mask (what a color mask gives: top + visible sides), scale at the floor
      "top_floor"   only the top face, but scale at the floor depth (ignores the box height)
      "corrected"   only the top face, scale at the measured depth of the top face (right one)
    """
    if floor_depth is None or floor_depth <= 0:
        floor_depth = estimate_floor_depth(depth_mm)
    mask = object_mask(depth_mm, floor_depth, min_height)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < min_area_px:
            continue
        x0, y0 = stats[k, cv2.CC_STAT_LEFT], stats[k, cv2.CC_STAT_TOP]
        x1, y1 = x0 + stats[k, cv2.CC_STAT_WIDTH], y0 + stats[k, cv2.CC_STAT_HEIGHT]
        comp = labels[y0:y1, x0:x1] == k                       # work in the bounding box only
        dz = depth_mm[y0:y1, x0:x1].astype(np.float64) / 1000.0
        top = float(np.percentile(dz[comp], 5))                 # nearest part of the object = top face
        top_sel = comp & (np.abs(dz - top) <= top_tolerance)
        top = float(np.median(dz[top_sel]))
        if method == "silhouette":
            region, scale_depth = comp, floor_depth
        elif method == "top_floor":
            region, scale_depth = top_sel, floor_depth
        else:
            region, scale_depth = top_sel, top
        contour = _largest_contour(region.astype(np.uint8) * 255)
        if contour is None or len(contour) < 5:
            continue
        contour = contour + np.array([x0, y0], dtype=contour.dtype)
        (mx, my), length, width, yaw = rect_in_plane(contour, scale_depth, fx, fy, cx, cy, bias_px)
        u, v = mx / scale_depth * fx + cx, my / scale_depth * fy + cy
        center = pixel_to_3d(u, v, top, fx, fy, cx, cy)
        rect = ((u, v), (length / scale_depth * fx, width / scale_depth * fy), math.degrees(yaw))
        color = (128, 128, 128)
        if bgr is not None:
            color = cv2.mean(bgr[y0:y1, x0:x1], mask=top_sel.astype(np.uint8))[:3]
        out.append(BoxMeasurement(center_px=(float(u), float(v)), center_opt=tuple(float(c) for c in center),
                                  length=length, width=width, height=floor_depth - top, yaw_opt=yaw,
                                  corners_px=cv2.boxPoints(rect), mean_bgr=tuple(int(c) for c in color)))
    # stable ids: row by row in the image (rows of ~1/8 of the height), then left to right
    row = max(depth_mm.shape[0] // 8, 1)
    out.sort(key=lambda m: (int(m.center_px[1] // row), m.center_px[0]))
    for i, m in enumerate(out):
        m.id = i
    return out


def calibrate_bias_px(measured: BoxMeasurement, true_length: float, true_width: float, fx: float,
                      floor_depth: float) -> float:
    """Size bias in pixels from one box of known size (measure it with bias_px = 0)."""
    pix = (floor_depth - measured.height) / fx                  # meters per pixel at its top face
    return ((measured.length - true_length) + (measured.width - true_width)) / 2.0 / pix


def parallax_factor(camera_height: float, box_height: float) -> float:
    """How much bigger the top face looks if you scale it as if it lay on the floor: H / (H - h)."""
    return camera_height / (camera_height - box_height)


# ----------------------------------------------------------------- planning


@dataclass
class Placement:
    """A box on the pallet. x, y: corner with the smallest coordinates (m). length along x, width along y."""

    index: int
    x: float
    y: float
    length: float
    width: float
    rotated: bool = False

    @property
    def center(self) -> tuple:
        return self.x + self.length / 2, self.y + self.width / 2

    @property
    def rect(self) -> tuple:
        return self.x, self.y, self.length, self.width


@dataclass
class PlanResult:
    strategy: str
    placements: list = field(default_factory=list)
    unplaced: list = field(default_factory=list)
    occupancy: float = 0.0           # placed area / pallet area, 0-1
    elapsed_ms: float = 0.0
    tries: int = 1


def _candidates(placed: np.ndarray, mode: str) -> np.ndarray:
    """Candidate lower-left corners. placed: (k, 4) rows x, y, w, h."""
    if mode == "corner":
        pts = [(0.0, 0.0)]
        for x, y, w, h in placed:
            pts += [(x + w, y), (x, y + h)]
        return np.unique(np.array(pts), axis=0)
    xs = np.unique(np.concatenate([[0.0], placed[:, 0] + placed[:, 2]]))
    ys = np.unique(np.concatenate([[0.0], placed[:, 1] + placed[:, 3]]))
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel()])


def place_in_order(sizes, order, area_w: float, area_h: float, allow_rotation: bool = True,
                   candidates: str = "corner"):
    """Place boxes one by one in the given order at the lowest, then leftmost, free candidate.

    candidates: "corner" (next to placed boxes, like place_rectangles) or "bottom_left"
    (every combination of box edges, so it can drop a box into a hole further down).
    Returns (placed [(i, x, y, w, h)], unplaced [i]), same format as place_rectangles.
    """
    placed, unplaced = [], []
    rects = np.zeros((0, 4))
    for i in order:
        w0, h0 = sizes[i]
        options = [(w0, h0)] + ([(h0, w0)] if allow_rotation and w0 != h0 else [])
        cand = _candidates(rects, candidates)
        best = None
        for w, h in options:
            ok = (cand[:, 0] + w <= area_w + EPS) & (cand[:, 1] + h <= area_h + EPS)
            if len(rects):
                cx, cy = cand[:, 0:1], cand[:, 1:2]
                hit = ((cx < rects[:, 0] + rects[:, 2] - EPS) & (rects[:, 0] < cx + w - EPS)
                       & (cy < rects[:, 1] + rects[:, 3] - EPS) & (rects[:, 1] < cy + h - EPS))
                ok &= ~hit.any(axis=1)
            idx = np.flatnonzero(ok)
            if idx.size == 0:
                continue
            j = idx[np.lexsort((cand[idx, 0], cand[idx, 1]))[0]]     # lowest y, then lowest x
            key = (cand[j, 1], cand[j, 0])
            if best is None or key < best[0]:
                best = (key, (float(cand[j, 0]), float(cand[j, 1]), w, h))
        if best is None:
            unplaced.append(i)
        else:
            placed.append((i, *best[1]))
            rects = np.vstack([rects, best[1]])
    return placed, unplaced


def _finish(strategy, raw_placed, unplaced, sizes, margin, area_w, area_h, t0, tries=1) -> PlanResult:
    """Undo the margin inflation and compute the occupancy of the real boxes."""
    placements = []
    for i, x, y, w, h in raw_placed:
        L, W = sizes[i]
        rotated = abs(w - (L + margin)) > 1e-9
        length, width = (W, L) if rotated else (L, W)
        placements.append(Placement(int(i), float(x), float(y), float(length), float(width), rotated))
    used = sum(p.length * p.width for p in placements)
    return PlanResult(strategy, placements, [int(i) for i in unplaced], used / (area_w * area_h),
                      (time.perf_counter() - t0) * 1000.0, tries)


def placed_area(raw_placed, sizes) -> float:
    return sum(sizes[p[0]][0] * sizes[p[0]][1] for p in raw_placed)


def plan_pallet(sizes, pallet=(1.2, 0.8), strategy: str = "bottom_left", allow_rotation: bool = True,
                margin: float = 0.01, iterations: int = 200, seed: int = 0) -> PlanResult:
    """Plan where each box goes on the pallet.

    sizes: list of (length, width) in meters. margin: minimum gap between boxes (m),
    implemented by inflating every box and the pallet by the same amount, so boxes may
    touch the pallet border but never each other.
    """
    if strategy not in STRATEGIES:
        raise ValueError(f"unknown strategy '{strategy}', use one of {STRATEGIES}")
    t0 = time.perf_counter()
    sizes = [(float(a), float(b)) for a, b in sizes]
    inflated = [(a + margin, b + margin) for a, b in sizes]
    W, H = pallet[0] + margin, pallet[1] + margin
    by_area = sorted(range(len(sizes)), key=lambda i: sizes[i][0] * sizes[i][1], reverse=True)

    if strategy == "fifo":
        placed, unplaced = place_in_order(inflated, range(len(sizes)), W, H, allow_rotation, "corner")
        return _finish(strategy, placed, unplaced, sizes, margin, *pallet, t0)
    if strategy == "greedy":
        placed, unplaced = place_rectangles(inflated, W, H, allow_rotation)
        return _finish(strategy, placed, unplaced, sizes, margin, *pallet, t0)
    if strategy == "bottom_left":
        placed, unplaced = place_in_order(inflated, by_area, W, H, allow_rotation, "bottom_left")
        return _finish(strategy, placed, unplaced, sizes, margin, *pallet, t0)

    # random_search: start from the biggest-first order, then try random permutations
    rng = np.random.default_rng(seed)
    best = None
    total = sum(a * b for a, b in sizes)
    for k in range(max(iterations, 1)):
        order = by_area if k == 0 else list(rng.permutation(len(sizes)))
        placed, unplaced = place_in_order(inflated, order, W, H, allow_rotation, "bottom_left")
        score = (placed_area(placed, sizes), -len(unplaced))
        if best is None or score > best[0]:
            best = (score, placed, unplaced)
        if total - score[0] < 1e-12:          # everything placed: cannot do better
            break
    return _finish(strategy, best[1], best[2], sizes, margin, *pallet, t0, tries=k + 1)


def upper_bound(sizes, pallet=(1.2, 0.8)) -> float:
    """No plan can cover more than the pallet or more than the boxes: min(1, sum areas / pallet area)."""
    return min(1.0, sum(a * b for a, b in sizes) / (pallet[0] * pallet[1]))


def check_plan(placements, pallet=(1.2, 0.8), margin: float = 0.0, tol: float = 1e-6) -> list[str]:
    """List of problems: boxes outside the pallet or closer than margin to each other. Empty if valid."""
    problems = []
    for p in placements:
        if p.x < -tol or p.y < -tol or p.x + p.length > pallet[0] + tol or p.y + p.width > pallet[1] + tol:
            problems.append(f"box {p.index} outside the pallet")
    for i, a in enumerate(placements):
        for b in placements[i + 1:]:
            if rects_overlap(a.rect, b.rect) or gap(a, b) < margin - tol:
                problems.append(f"boxes {a.index} and {b.index} closer than {margin * 1000:.0f} mm")
    return problems


def gap(a: Placement, b: Placement) -> float:
    """Distance between two axis-aligned boxes (0 if they touch or overlap)."""
    dx = max(b.x - (a.x + a.length), a.x - (b.x + b.length), 0.0)
    dy = max(b.y - (a.y + a.width), a.y - (b.y + b.width), 0.0)
    return math.hypot(dx, dy)


def min_gap(placements) -> float:
    """Smallest distance between two boxes of the plan (m), inf with fewer than two boxes."""
    return min((gap(a, b) for i, a in enumerate(placements) for b in placements[i + 1:]), default=math.inf)


# ----------------------------------------------------------------- arm sequence


def arm_sequence(placements, arm_xy) -> list:
    """Placements sorted so the box farthest from the arm goes first.

    Placing the far boxes first means the arm never has to reach over a box it already
    put down: every later box is closer, so its path is still free.
    """
    ax, ay = arm_xy
    return sorted(placements, key=lambda p: -math.hypot(p.center[0] - ax, p.center[1] - ay))


def _segment_hits_rect(p0, p1, rect, shrink: float = 1e-6) -> bool:
    """Liang-Barsky: does the segment p0 -> p1 cross the inside of rect (x, y, w, h)?"""
    x0, y0 = p0
    dx, dy = p1[0] - x0, p1[1] - y0
    xmin, ymin = rect[0] + shrink, rect[1] + shrink
    xmax, ymax = rect[0] + rect[2] - shrink, rect[1] + rect[3] - shrink
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - xmin), (dx, xmax - x0), (-dy, y0 - ymin), (dy, ymax - y0)):
        if abs(p) < 1e-15:
            if q < 0:
                return False
            continue
        t = q / p
        if p < 0:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 > t1:
            return False
    return True


def approach_conflicts(sequence, arm_xy) -> int:
    """How many placements have an already placed box on the straight line from the arm to their center.

    A 2D proxy of "the arm or the carried box passes over something already on the pallet".
    """
    count = 0
    for k, p in enumerate(sequence):
        if any(_segment_hits_rect(arm_xy, p.center, q.rect) for q in sequence[:k]):
            count += 1
    return count


# ----------------------------------------------------------------- drawing

#: distinct BGR colors per box id (tab20-like)
PALETTE = [(180, 119, 31), (14, 127, 255), (44, 160, 44), (40, 39, 214), (189, 103, 148), (75, 86, 140),
           (194, 119, 227), (127, 127, 127), (34, 189, 188), (207, 190, 23), (232, 199, 174), (120, 187, 255),
           (138, 223, 152), (150, 152, 255), (213, 176, 197), (148, 156, 196)]


def box_color(index: int) -> tuple:
    return PALETTE[index % len(PALETTE)]


def _text_color(bgr) -> tuple:
    b, g, r = bgr
    return (20, 20, 20) if 0.114 * b + 0.587 * g + 0.299 * r > 140 else (250, 250, 250)


def draw_plan(placements, pallet=(1.2, 0.8), px_per_m: int = 500, sequence=None, arm_xy=None,
              view=None, labels=None, unplaced_count: int = 0) -> tuple[np.ndarray, tuple]:
    """Top view of a plan as a BGR image. Returns (image, view) with view = (xmin, xmax, ymin, ymax) in m.

    Each box: filled with its id color, big number = position in the arm sequence (if given),
    small text = box label. The arm is a dark circle. y grows upwards in the image.
    """
    if view is None:
        ymin = min(-0.05, arm_xy[1] - 0.1) if arm_xy is not None else -0.05
        view = (-0.05, pallet[0] + 0.05, ymin, pallet[1] + 0.05)
    xmin, xmax, ymin, ymax = view
    W, H = int(round((xmax - xmin) * px_per_m)), int(round((ymax - ymin) * px_per_m))
    img = np.full((H, W, 3), 250, np.uint8)

    def px(x, y):
        return int(round((x - xmin) * px_per_m)), int(round((ymax - y) * px_per_m))

    cv2.rectangle(img, px(0, pallet[1]), px(pallet[0], 0), (140, 180, 215), -1)            # wood
    for k in range(1, 4):                                                                  # slats
        y = pallet[1] * k / 4
        cv2.line(img, px(0, y), px(pallet[0], y), (115, 155, 190), 1)
    cv2.rectangle(img, px(0, pallet[1]), px(pallet[0], 0), (60, 90, 120), 2)
    order = {id(p): k + 1 for k, p in enumerate(sequence)} if sequence is not None else {}
    font = cv2.FONT_HERSHEY_SIMPLEX
    for p in placements:
        col = box_color(p.index)
        p0, p1 = px(p.x, p.y + p.width), px(p.x + p.length, p.y)
        cv2.rectangle(img, p0, p1, col, -1)
        cv2.rectangle(img, p0, p1, (40, 40, 40), 1)
        c = px(*p.center)
        tc = _text_color(col)
        label = labels[p.index] if labels is not None else f"B{p.index + 1:02d}"
        if id(p) in order:
            s = str(order[id(p)])
            (tw, th), _ = cv2.getTextSize(s, font, 0.9, 2)
            cv2.putText(img, s, (c[0] - tw // 2, c[1] + th // 2 - 6), font, 0.9, tc, 2, cv2.LINE_AA)
            (tw2, _), _ = cv2.getTextSize(label, font, 0.42, 1)
            cv2.putText(img, label, (c[0] - tw2 // 2, c[1] + th // 2 + 14), font, 0.42, tc, 1, cv2.LINE_AA)
        else:
            (tw, th), _ = cv2.getTextSize(label, font, 0.55, 1)
            cv2.putText(img, label, (c[0] - tw // 2, c[1] + th // 2), font, 0.55, tc, 1, cv2.LINE_AA)
    if arm_xy is not None:
        cv2.circle(img, px(*arm_xy), 12, (60, 60, 60), -1)
        cv2.putText(img, "arm", (px(*arm_xy)[0] + 16, px(*arm_xy)[1] + 6), font, 0.5, (60, 60, 60), 1, cv2.LINE_AA)
    if unplaced_count:
        cv2.putText(img, f"{unplaced_count} box(es) do not fit", (8, H - 10), font, 0.5, (30, 30, 200), 1,
                    cv2.LINE_AA)
    return img, view


def draw_measurements(bgr: np.ndarray, boxes: list[BoxMeasurement], truth=None) -> np.ndarray:
    """Copy of the camera image with the measured rectangle, id and size (mm) of each box.

    truth: optional dict id -> (length, width) in meters to also print the error.
    """
    img = bgr.copy()
    font = cv2.FONT_HERSHEY_SIMPLEX
    for m in boxes:
        pts = np.round(m.corners_px).astype(np.int32)
        cv2.polylines(img, [pts], True, (0, 255, 0), 2, cv2.LINE_AA)
        u, v = int(m.center_px[0]), int(m.center_px[1])
        cv2.drawMarker(img, (u, v), (0, 255, 0), cv2.MARKER_CROSS, 12, 2)
        lines = [f"B{m.id + 1:02d}", f"{m.length * 1000:.0f}x{m.width * 1000:.0f}x{m.height * 1000:.0f}"]
        if truth is not None and m.id in truth:
            tl, tw = truth[m.id]
            lines.append(f"err {(m.length - tl) * 1000:+.0f}/{(m.width - tw) * 1000:+.0f}")
        for k, s in enumerate(lines):
            (tw_, th_), _ = cv2.getTextSize(s, font, 0.5, 1)
            org = (u - tw_ // 2, v - 18 + k * 18)
            cv2.rectangle(img, (org[0] - 2, org[1] - th_ - 3), (org[0] + tw_ + 2, org[1] + 4), (255, 255, 255), -1)
            cv2.putText(img, s, org, font, 0.5, (20, 20, 20), 1, cv2.LINE_AA)
    return img
