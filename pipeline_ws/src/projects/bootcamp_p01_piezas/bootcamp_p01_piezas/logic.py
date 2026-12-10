"""Pieces on a table seen from above: detect, convert pixels to meters, choose a pick order.

Pure logic, no ROS. The node `pieces_locator`, the offline script and the tests import it.

Pipeline:
  1. detect_pieces: HSV mask per color, split touching pieces (distance transform +
     watershed), keep the top face (brightest part of the blob), flag pieces cut by
     the image border.
  2. A locator turns a pixel into (x, y) in base_link at a given height h:
       HomographyLocator  4 reference marks on the table plane (+ camera center for h > 0)
       PinholeLocator     intrinsics K + camera pose (TF), ray / plane z = h intersection
  3. order_pieces: nearest first, greedy route, color priority or greedy + 2-opt.

Frames: base_link x forward, y left, z up. The table is the plane z = 0 of base_link.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np
from bootcamp_pipeline.algo import greedy_route, nearest_first
from bootcamp_pipeline.vision import color_mask, plane_homography

ORDER_CRITERIA = ("nearest", "greedy", "color", "greedy_2opt")


# ----------------------------------------------------------------- detection


@dataclass
class Piece:
    """One piece seen in the image.

    u, v: pixel used to locate it (top face centroid, or blob centroid if not refined).
    blob_u, blob_v: centroid of the whole blob (top face + visible side faces).
    partial: True if the blob touches the image border (centroid is not reliable).
    xy: (x, y) in base_link meters, filled by locate().
    yaw: orientation of the long side in base_link, radians in (-pi/2, pi/2].
    """

    color: str
    u: float
    v: float
    blob_u: float
    blob_v: float
    area_px: float
    contour: np.ndarray
    rect: tuple
    partial: bool = False
    xy: np.ndarray | None = None
    yaw: float = 0.0


def order_corners(pts) -> np.ndarray:
    """Sort 4 image points as top-left, top-right, bottom-right, bottom-left."""
    p = np.asarray(pts, np.float64).reshape(4, 2)
    s, d = p.sum(1), p[:, 0] - p[:, 1]
    return np.array([p[np.argmin(s)], p[np.argmax(d)], p[np.argmax(s)], p[np.argmin(d)]])


def detect_marks(bgr: np.ndarray, max_gray: int = 70, min_area: float = 40.0,
                 max_area: float = 4000.0) -> np.ndarray | None:
    """Pixel centers of the 4 dark square reference marks, ordered TL, TR, BR, BL.

    Returns None unless exactly 4 square-ish dark blobs are found (never guess).
    """
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    _, dark = cv2.threshold(gray, max_gray, 255, cv2.THRESH_BINARY_INV)
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    centers = []
    for c in contours:
        area = cv2.contourArea(c)
        if not min_area <= area <= max_area:
            continue
        (_, _), (w, h), _ = cv2.minAreaRect(c)
        if min(w, h) / max(w, h) < 0.7 or area / (w * h) < 0.8:
            continue                                   # not a filled square
        m = cv2.moments(c)
        centers.append((m["m10"] / m["m00"], m["m01"] / m["m00"]))
    if len(centers) != 4:
        return None
    return order_corners(centers)


def split_touching(mask: np.ndarray, peak_ratio: float = 0.7) -> list[np.ndarray]:
    """Split one binary blob into touching pieces using its distance transform.

    The distance transform gives, for each pixel of the blob, the distance to the
    background. Each convex piece has its own "peak" (its center). Two pieces that
    touch through a narrow neck give two separate peaks above peak_ratio * max.
    Every blob pixel then goes to the closest peak (a Voronoi split, which is what
    a watershed on -dist gives for convex pieces).
    Returns a list of masks (just [mask] when there is nothing to split).
    """
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    peaks = (dist >= peak_ratio * dist.max()).astype(np.uint8)
    n, labels = cv2.connectedComponents(peaks)
    if n <= 2:                                         # background + one peak
        return [mask]
    # distance from every pixel to each peak region, then argmin
    d_to_peak = np.stack([cv2.distanceTransform((labels != k).astype(np.uint8), cv2.DIST_L2, 5)
                          for k in range(1, n)])
    owner = np.argmin(d_to_peak, axis=0)
    return [((owner == k) & (mask > 0)).astype(np.uint8) * 255 for k in range(n - 1)]


def top_face_mask(bgr: np.ndarray, mask: np.ndarray, rel: float = 0.85) -> np.ndarray:
    """Keep the brightest connected part of a blob: the top face, lit from above.

    Side faces are darker. If the bright part is too small (piece right under the
    camera, no sides visible, or flat lighting), the whole blob is returned.
    bgr and mask can be full images or the same crop.
    """
    val = bgr.max(axis=2)                              # V of HSV is max(B, G, R)
    inside = val[mask > 0]
    if inside.size == 0:
        return mask
    bright = ((val >= rel * np.percentile(inside, 95)) & (mask > 0)).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(bright)
    if n <= 1:
        return mask
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    top = (lab == k).astype(np.uint8) * 255
    return top if stats[k, cv2.CC_STAT_AREA] >= 0.3 * inside.size else mask


def _centroid(mask: np.ndarray) -> tuple[float, float]:
    m = cv2.moments(mask, binaryImage=True)
    return m["m10"] / m["m00"], m["m01"] / m["m00"]


def detect_pieces(bgr: np.ndarray, colors=("red", "green", "blue", "yellow", "orange"),
                  min_area: float = 150.0, refine_top: bool = True, split: bool = True,
                  border: int = 2) -> list[Piece]:
    """All pieces of the given colors, including partial ones (flagged)."""
    h, w = bgr.shape[:2]
    pieces = []
    for color in colors:
        mask = color_mask(bgr, color)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
        for k in range(1, n):
            if stats[k, cv2.CC_STAT_AREA] < min_area:
                continue
            # work on a small crop around the blob: 10x faster than full-image operations
            x, y, bw, bh = stats[k, :4]
            x0, y0 = max(x - 2, 0), max(y - 2, 0)
            x1, y1 = min(x + bw + 2, w), min(y + bh + 2, h)
            blob = (lab[y0:y1, x0:x1] == k).astype(np.uint8) * 255
            roi = bgr[y0:y1, x0:x1]
            for part in (split_touching(blob) if split else [blob]):
                area = float(cv2.countNonZero(part))
                if area < min_area:
                    continue
                px, py, pw, ph = cv2.boundingRect(part)
                px, py = px + x0, py + y0
                partial = px <= border or py <= border or px + pw >= w - border or py + ph >= h - border
                bu, bv = _centroid(part)
                top = top_face_mask(roi, part) if refine_top else part
                u, v = _centroid(top)
                cnts, _ = cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
                                           offset=(int(x0), int(y0)))
                top_cnts, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
                                               offset=(int(x0), int(y0)))
                rect = cv2.minAreaRect(max(top_cnts, key=cv2.contourArea))
                pieces.append(Piece(color, u + x0, v + y0, bu + x0, bv + y0, area,
                                    max(cnts, key=cv2.contourArea), rect, partial))
    return pieces


# ----------------------------------------------------------------- pixel to meters


class HomographyLocator:
    """Pixel to table coordinates with a homography from 4+ known marks on the table.

    The homography is exact for points ON the plane of the marks (z = plane_z).
    A point at height h (top of a piece) is seen further from the image center than
    it is (parallax). To correct it we need the camera center C: the true point lies
    on the segment from C to the plane hit, at the fraction (C_z - h) / (C_z - plane_z).
    C comes from solvePnP with the same marks and K (camera_center_from_marks).
    """

    def __init__(self, pixel_pts, world_pts, camera_center=None, plane_z: float = 0.0):
        self.H = plane_homography(pixel_pts, world_pts)
        self.camera_center = None if camera_center is None else np.asarray(camera_center, float)
        self.plane_z = plane_z

    def to_base(self, u: float, v: float, h: float = 0.0) -> np.ndarray:
        p = cv2.perspectiveTransform(np.array([[[u, v]]], np.float64), self.H)[0, 0]
        if h == 0.0 or self.camera_center is None:
            return p
        c = self.camera_center
        s = (c[2] - h) / (c[2] - self.plane_z)
        return c[:2] + (p - c[:2]) * s


def camera_center_from_marks(pixel_pts, world_pts, K, dist=None, plane_z: float = 0.0) -> np.ndarray:
    """Camera center (x, y, z) in the table frame from 4 coplanar marks (solvePnP).

    SOLVEPNP_ITERATIVE on purpose: in OpenCV 4.5.4 SOLVEPNP_IPPE returned a wrong pose
    for this camera looking straight down at a symmetric rectangle of marks.
    """
    obj = np.column_stack([np.asarray(world_pts, np.float64), np.full(len(world_pts), plane_z)])
    img = np.asarray(pixel_pts, np.float64).reshape(-1, 1, 2)
    d = np.zeros(5) if dist is None else np.asarray(dist, np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img, np.asarray(K, np.float64), d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP failed")
    R, _ = cv2.Rodrigues(rvec)
    return (-R.T @ tvec).ravel()                      # C = -R^T t


class PinholeLocator:
    """Pixel to base_link with the pinhole model: back-project the ray, intersect z = h.

    K: 3x3 intrinsics (CameraInfo.k). R, t: pose of camera_optical_frame in base_link
    (p_base = R @ p_opt + t), what TF gives for lookup_transform("base_link", optical).
    """

    def __init__(self, K, R, t):
        self.K_inv = np.linalg.inv(np.asarray(K, float))
        self.R = np.asarray(R, float)
        self.t = np.asarray(t, float)

    def to_base(self, u: float, v: float, h: float = 0.0) -> np.ndarray:
        ray = self.R @ (self.K_inv @ np.array([u, v, 1.0]))
        if abs(ray[2]) < 1e-9:
            raise ValueError("ray parallel to the table")
        s = (h - self.t[2]) / ray[2]
        if s <= 0:
            raise ValueError("table plane is behind the camera")
        return (self.t + s * ray)[:2]


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix of a unit quaternion (TF order x, y, z, w)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def locate(pieces: list[Piece], locator, height: float = 0.0, use_blob: bool = False) -> list[Piece]:
    """Fill xy and yaw of every piece. height: z of the measured point (top face = piece height)."""
    for p in pieces:
        u, v = (p.blob_u, p.blob_v) if use_blob else (p.u, p.v)
        p.xy = locator.to_base(u, v, height)
        (_, _), (rw, rh), ang = p.rect
        a = math.radians(ang if rw >= rh else ang + 90.0)      # direction of the long side
        q = locator.to_base(u + 10 * math.cos(a), v + 10 * math.sin(a), height)
        yaw = math.atan2(q[1] - p.xy[1], q[0] - p.xy[0])
        p.yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
    return pieces


# ----------------------------------------------------------------- pick order


def path_length(points, order, start) -> float:
    """Length of the open path start -> points[order[0]] -> points[order[1]] -> ..."""
    pts = [np.asarray(start, float)] + [np.asarray(points[i], float) for i in order]
    return float(sum(np.linalg.norm(b - a) for a, b in zip(pts[:-1], pts[1:])))


def two_opt(points, order, start, max_rounds: int = 50) -> list[int]:
    """Improve an open route by reversing segments while it gets shorter (2-opt)."""
    best = list(order)
    best_len = path_length(points, best, start)
    for _ in range(max_rounds):
        improved = False
        for i in range(len(best) - 1):
            for j in range(i + 1, len(best)):
                cand = best[:i] + best[i:j + 1][::-1] + best[j + 1:]
                cand_len = path_length(points, cand, start)
                if cand_len < best_len - 1e-12:
                    best, best_len, improved = cand, cand_len, True
        if not improved:
            break
    return best


def order_pieces(points, colors, criterion: str = "greedy", start=(0.0, 0.0),
                 color_priority=("red", "green", "blue", "yellow", "orange")) -> list[int]:
    """Indices of the pieces in pick order.

    nearest      sort by distance to start (each pick is independent: the arm goes home)
    greedy       nearest unvisited from the last picked piece (route)
    color        by color priority, greedy route inside each color
    greedy_2opt  greedy route improved with 2-opt
    """
    if len(points) == 0:
        return []
    pts = np.asarray(points, float)
    if criterion == "nearest":
        return [int(i) for i in nearest_first(pts, start)]
    if criterion == "greedy":
        return [int(i) for i in greedy_route(pts, start)]
    if criterion == "greedy_2opt":
        return two_opt(pts, greedy_route(pts, start), start)
    if criterion == "color":
        rank = {c: i for i, c in enumerate(color_priority)}
        order, cur = [], np.asarray(start, float)
        for c in sorted(set(colors), key=lambda c: rank.get(c, len(rank))):
            idx = [i for i, ci in enumerate(colors) if ci == c]
            sub = greedy_route(pts[idx], cur)
            order += [idx[k] for k in sub]
            cur = pts[order[-1]]
        return order
    raise ValueError(f"unknown order criterion '{criterion}', use one of {ORDER_CRITERIA}")


# ----------------------------------------------------------------- full pipeline


@dataclass
class Config:
    colors: tuple = ("red", "green", "blue", "yellow", "orange")
    min_area: float = 150.0
    piece_height: float = 0.04          # m, height of the top face over the table
    height_correction: bool = True
    refine_top: bool = True
    order: str = "greedy"
    color_priority: tuple = ("red", "green", "blue", "yellow", "orange")
    start: tuple = (0.0, 0.0)


@dataclass
class Result:
    pieces: list = field(default_factory=list)      # valid pieces in pick order
    partial: list = field(default_factory=list)     # pieces cut by the image border
    length: float = 0.0                             # m, open route from start


def run_pipeline(bgr: np.ndarray, locator, cfg: Config) -> Result:
    """Detect, locate and order. Partial pieces are reported but never picked."""
    found = detect_pieces(bgr, cfg.colors, cfg.min_area, cfg.refine_top)
    h = cfg.piece_height if cfg.height_correction else 0.0
    locate(found, locator, h)
    valid = [p for p in found if not p.partial]
    order = order_pieces([p.xy for p in valid], [p.color for p in valid], cfg.order,
                         cfg.start, cfg.color_priority)
    pts = [p.xy for p in valid]
    return Result([valid[i] for i in order], [p for p in found if p.partial],
                  path_length(pts, order, cfg.start) if order else 0.0)


def _free_spot(c, centers, used, w: int = 92, h: int = 12) -> tuple[int, int]:
    """Text origin for a label near pixel c that does not cover other pieces or labels."""
    for dx, dy in ((-45, 30), (-45, -20), (16, 5), (-w - 14, 5)):
        org = (max(c[0] + dx, 2), c[1] + dy)
        box = (org[0] - 4, org[1] - h - 2, org[0] + w, org[1] + 4)

        def hits(px, py, r=16):
            return box[0] - r < px < box[2] + r and box[1] - r < py < box[3] + r

        if not any(hits(*q) for q in centers if abs(q[0] - c[0]) + abs(q[1] - c[1]) > 1) and \
                not any(abs(org[0] - o[0]) < w and abs(org[1] - o[1]) < h + 4 for o in used):
            return org
    return (max(c[0] - 45, 2), c[1] + 30)


def draw_debug(bgr: np.ndarray, result: Result, marks=None, method: str = "") -> np.ndarray:
    """Contours, pick order numbers and (x, y) in cm. Partial pieces in gray."""
    img = bgr.copy()
    if marks is not None:
        for m in np.asarray(marks):
            cv2.drawMarker(img, (int(round(m[0])), int(round(m[1]))), (255, 0, 255), cv2.MARKER_CROSS, 18, 2)
    for p in result.partial:
        cv2.drawContours(img, [p.contour], -1, (130, 130, 130), 2)
        org = (int(p.blob_u) + 14, int(p.blob_v) + 4)
        cv2.putText(img, "partial", org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(img, "partial", org, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1, cv2.LINE_AA)
    used = []
    centers = [(p.u, p.v) for p in result.pieces + result.partial]
    for k, p in enumerate(result.pieces, start=1):
        cv2.drawContours(img, [p.contour], -1, (255, 255, 255), 2)
        c = (int(round(p.u)), int(round(p.v)))
        cv2.circle(img, c, 11, (255, 255, 255), -1)
        cv2.circle(img, c, 11, (30, 30, 30), 1)
        txt = str(k)
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.putText(img, txt, (c[0] - tw // 2, c[1] + th // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (20, 20, 20), 1, cv2.LINE_AA)
        label = f"({p.xy[0] * 100:.1f}, {p.xy[1] * 100:.1f}) cm"
        org = _free_spot(c, centers, used)
        used.append(org)
        cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.4, (20, 20, 20), 1, cv2.LINE_AA)
    head = f"{method}  {len(result.pieces)} pieces  route {result.length:.2f} m"
    cv2.putText(img, head, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 3, cv2.LINE_AA)
    cv2.putText(img, head, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1, cv2.LINE_AA)
    return img
