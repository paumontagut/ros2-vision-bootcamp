"""Grasp points of boxes seen by a tilted RGB-D camera (pure NumPy + OpenCV, no ROS).

Pipeline (each step is a function so it can be tested and reused offline):
  1. depth_to_meters      16UC1 millimeters (or 32FC1 meters) to float meters, invalid = NaN
  2. cloud_in_base        back-project every pixel with K and move it to base_link with T
  3. segment_boxes        color mask, top face (brightest shade), cut at depth jumps,
                          split touching boxes with distance transform + watershed
  4. estimate_grasp       robust height of the top face, footprint in meters on the
                          plane z = height, minAreaRect, grasp yaw and gripper opening
  5. draw_grasps          debug image with the grasp axes projected back to the image

Frames: optical (x right, y down, z forward) and base_link (x forward, y left, z up).
T is always the 4x4 matrix that maps optical points to base_link: p_base = R p_opt + t.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from bootcamp_pipeline.control import wrap_angle, yaw_to_quaternion  # noqa: F401  (re-exported)
from bootcamp_pipeline.vision import color_mask

# camera_link (x forward, y left, z up) to optical (z forward, x right, y down)
R_LINK_TO_OPT = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


@dataclass
class GraspParams:
    """Tuning knobs. Distances in meters, sizes in pixels where it says px."""

    colors: tuple = ("red", "orange", "yellow", "green", "blue")
    min_area_px: int = 150          # smaller top faces are ignored
    top_ratio: float = 0.88         # top face = pixels with V >= top_ratio * bright V of the blob
    depth_jump_m: float = 0.015     # neighbor depth difference that counts as an edge
    split_ratio: float = 0.6        # watershed seeds = distance transform >= ratio * max
    erode_px: int = 2               # erosion before taking depth statistics (edge pixels lie)
    statistic: str = "median"       # "median" or "mean" for the height of the top face
    refine_with_plane: bool = True  # footprint = rays intersected with plane z = height
    min_height_m: float = 0.01      # tops lower than this are floor or noise
    gripper_max_m: float = 0.10     # max finger opening
    clearance_m: float = 0.02       # extra opening (1 cm per finger)


@dataclass
class BoxGrasp:
    """Grasp of one box, everything in base_link.

    position: center of the top face (x, y, z). yaw: direction of the long side,
    in (-pi/2, pi/2]. The fingers close along yaw + pi/2, across the short side.
    """

    label: str
    position: np.ndarray
    yaw: float
    length: float
    width: float
    height: float
    opening: float
    graspable: bool
    corners: np.ndarray = field(repr=False)     # (4, 3) top face corners
    n_points: int = 0
    yaw_pca: float = 0.0                        # same yaw from PCA, for comparison
    yaw_pixels: float = 0.0                     # naive yaw from minAreaRect in pixels

    def quaternion(self) -> tuple[float, float, float, float]:
        return yaw_to_quaternion(self.yaw)


# ------------------------------------------------------------------ geometry


def camera_to_base(mount_x: float, mount_y: float, mount_z: float, pitch: float) -> np.ndarray:
    """4x4 optical -> base_link for a camera at (mount_x, mount_y, mount_z) pitched down by `pitch`.

    The same chain the TF tree has: base_link -> camera_link (pitch about y) -> optical.
    """
    c, s = math.cos(pitch), math.sin(pitch)
    R_base_link = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    T = np.eye(4)
    T[:3, :3] = R_base_link @ R_LINK_TO_OPT.T
    T[:3, 3] = (mount_x, mount_y, mount_z)
    return T


def transform_from_quaternion(translation, quaternion) -> np.ndarray:
    """4x4 matrix from a translation (x, y, z) and a quaternion (x, y, z, w), as in a TF message."""
    x, y, z, w = quaternion
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = translation
    return T


def depth_to_meters(depth: np.ndarray) -> np.ndarray:
    """float32 meters with NaN where there is no measurement.

    16UC1 is millimeters and 0 means "no data" (not "0 m away"). 32FC1 is meters,
    with NaN or 0 as invalid. Mixing both conventions is a classic 1000x bug.
    """
    if depth.dtype == np.uint16:
        out = depth.astype(np.float32) * 0.001
        out[depth == 0] = np.nan
        return out
    out = depth.astype(np.float32).copy()
    out[~np.isfinite(out) | (out <= 0)] = np.nan
    return out


def cloud_in_base(depth_m: np.ndarray, K: np.ndarray, T: np.ndarray) -> np.ndarray:
    """(H, W, 3) point of every pixel in base_link. NaN where the depth is invalid.

    Back-projection with the pinhole model: X = (u - cx) / fx * Z, Y = (v - cy) / fy * Z.
    """
    h, w = depth_m.shape
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    z = depth_m
    p_opt = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], axis=-1)
    return p_opt @ T[:3, :3].T + T[:3, 3]


def rays_to_plane(us: np.ndarray, vs: np.ndarray, K: np.ndarray, T: np.ndarray, height: float) -> np.ndarray:
    """(N, 3) points where the rays of pixels (us, vs) hit the horizontal plane z = height in base_link.

    No depth needed: only the ray direction, which has no depth noise at all.
    """
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    rays = np.stack([(us - cx) / fx, (vs - cy) / fy, np.ones_like(us, dtype=float)], axis=-1)
    d = rays @ T[:3, :3].T                       # directions in base_link
    o = T[:3, 3]
    s = (height - o[2]) / d[:, 2]                # d_z < 0 when the ray looks down
    return o + d * s[:, None]


def project_to_image(points_base: np.ndarray, K: np.ndarray, T: np.ndarray) -> np.ndarray:
    """(N, 2) pixels of base_link points (inverse of cloud_in_base)."""
    p = (np.asarray(points_base, float) - T[:3, 3]) @ T[:3, :3]   # R^T (p - t), row form
    return np.stack([K[0, 0] * p[:, 0] / p[:, 2] + K[0, 2], K[1, 1] * p[:, 1] / p[:, 2] + K[1, 2]], axis=1)


def axis_angle(a: float) -> float:
    """An axis has no arrow: fold an angle to (-pi/2, pi/2]."""
    a = wrap_angle(a)
    if a <= -math.pi / 2:
        a += math.pi
    elif a > math.pi / 2:
        a -= math.pi
    return a


def axis_error(a: float, b: float, period: float = math.pi) -> float:
    """Smallest absolute difference between two axis angles, modulo `period` (pi for rectangles)."""
    d = (a - b) % period
    return min(d, period - d)


def rect_long_axis(points_2d: np.ndarray):
    """minAreaRect of 2D points: (center, long side, short side, yaw of long side, 4 corners)."""
    rect = cv2.minAreaRect(np.asarray(points_2d, np.float32))
    corners = cv2.boxPoints(rect).astype(float)
    e1, e2 = corners[1] - corners[0], corners[2] - corners[1]
    l1, l2 = float(np.hypot(*e1)), float(np.hypot(*e2))
    long_edge = e1 if l1 >= l2 else e2
    yaw = axis_angle(math.atan2(long_edge[1], long_edge[0]))
    return np.array(rect[0], float), max(l1, l2), min(l1, l2), yaw, corners


def pca_yaw(points_2d: np.ndarray) -> float:
    """Axis of largest spread of 2D points (principal component)."""
    p = np.asarray(points_2d, float)
    w, v = np.linalg.eigh(np.cov((p - p.mean(axis=0)).T))
    major = v[:, int(np.argmax(w))]
    return axis_angle(math.atan2(major[1], major[0]))


# ------------------------------------------------------------------ segmentation


def top_face_mask(bgr: np.ndarray, blob: np.ndarray, ratio: float) -> np.ndarray:
    """Brightest shade inside a blob of one color: the top face, lit from above.

    All faces of a box share the hue, only the brightness (V) changes. The 98th
    percentile is the top face level and anything clearly darker is a side face.
    """
    v = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[:, :, 2]
    vals = v[blob > 0]
    if vals.size == 0:
        return np.zeros_like(blob)
    bright = np.percentile(vals, 98)
    return ((v >= ratio * bright) & (blob > 0)).astype(np.uint8)


def depth_edges(depth_m: np.ndarray, jump: float) -> np.ndarray:
    """True where the depth jumps more than `jump` meters to a neighbor, or is invalid.

    A 5x5 median first, so isolated noisy pixels do not look like edges.
    """
    d = np.nan_to_num(depth_m, nan=0.0).astype(np.float32)
    d = cv2.medianBlur(d, 5)
    gx = np.abs(np.diff(d, axis=1, append=d[:, -1:]))
    gy = np.abs(np.diff(d, axis=0, append=d[-1:, :]))
    edges = (gx > jump) | (gy > jump) | (d <= 0)
    return cv2.dilate(edges.astype(np.uint8), np.ones((2, 2), np.uint8)) > 0


def split_touching(mask: np.ndarray, ratio: float, min_area: int, bgr: np.ndarray | None = None,
                   region: np.ndarray | None = None) -> list[np.ndarray]:
    """One mask per box. Blobs with a waist (two touching boxes) are split by watershed.

    Seeds are the cores of the distance transform of each blob (pixels far from any
    border). Two boxes joined by a narrow contact give two cores, one box gives one.
    cv2.watershed then grows all seeds at once over `region` (default: the mask),
    following the color image: it stops at strong color changes such as the seam
    between two boxes. Without an image all seeds grow at the same speed and meet halfway.
    """
    region = mask if region is None else region
    markers = np.zeros(mask.shape, np.int32)
    label = 1
    n, labels = cv2.connectedComponents(mask.astype(np.uint8))
    for i in range(1, n):
        comp = (labels == i).astype(np.uint8)
        if comp.sum() < min_area:
            continue
        dist = cv2.distanceTransform(comp, cv2.DIST_L2, 5)
        k, cores = cv2.connectedComponents((dist >= ratio * dist.max()).astype(np.uint8))
        for j in range(1, k):
            markers[cores == j] = label
            label += 1
    if label == 1:
        return []
    # No background seed on purpose: OpenCV floods in FIFO order, so a background seed
    # touching the region would eat flat areas before the box seeds reach them.
    # The seeds flood the whole image and the result is clipped to the region.
    if bgr is None:                                 # flat relief: seeds grow at the same speed
        bgr = np.zeros(mask.shape + (3,), np.uint8)
    cv2.watershed(bgr, markers)                     # -1 on the dividing lines
    out = []
    for j in range(1, label):
        part = largest_component(((markers == j) & (region > 0)).astype(np.uint8))
        if part.sum() >= min_area:
            out.append(part)
    return out


def largest_component(mask: np.ndarray) -> np.ndarray:
    """Keep only the biggest connected blob of a binary mask (drops thin tails and specks)."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    if n <= 2:
        return mask.astype(np.uint8)
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return (labels == best).astype(np.uint8)


def segment_boxes(bgr: np.ndarray, depth_m: np.ndarray, p: GraspParams) -> list[tuple[str, np.ndarray]]:
    """(color, top face mask) for every box. Masks are uint8 0/1 of the image size.

    Per color: color mask, keep the brightest shade (top faces), cut it where the
    depth jumps (boxes of different height), and split what still touches.
    """
    edges = depth_edges(depth_m, p.depth_jump_m)
    k3 = np.ones((3, 3), np.uint8)
    out = []
    for color in p.colors:
        blobs = color_mask(bgr, color)
        n, labels = cv2.connectedComponents(blobs)
        top = np.zeros(blobs.shape, np.uint8)
        for i in range(1, n):                       # brightness level per blob
            top |= top_face_mask(bgr, (labels == i).astype(np.uint8), p.top_ratio)
        top = cv2.morphologyEx(top, cv2.MORPH_OPEN, k3)   # drop 1 px lines (seams, aliasing)
        cores = top.copy()
        cores[edges] = 0                            # depth jumps separate boxes of different height
        cores = cv2.morphologyEx(cores, cv2.MORPH_OPEN, k3)
        # seeds come from the cut mask, but each box grows back over the whole top face
        for m in split_touching(cores, p.split_ratio, p.min_area_px, bgr, region=top):
            out.append((color, m))
    return out


# ------------------------------------------------------------------ grasp


def robust_stat(values: np.ndarray, statistic: str) -> float:
    return float(np.median(values) if statistic == "median" else np.mean(values))


def estimate_grasp(label: str, mask: np.ndarray, cloud: np.ndarray, K: np.ndarray, T: np.ndarray,
                   p: GraspParams) -> BoxGrasp | None:
    """Grasp of one box from its top face mask and the point cloud in base_link.

    1. Height: statistic of z over the eroded mask (edge pixels mix box and background).
    2. Footprint: every mask pixel ray hits the plane z = height (refine_with_plane), or
       the raw x, y of the points. Always in meters on the floor plane, never in pixels.
    3. minAreaRect of the footprint: center, long and short side, yaw of the long side.
    """
    stat_mask = cv2.erode(mask, np.ones((2 * p.erode_px + 1,) * 2, np.uint8)) if p.erode_px > 0 else mask
    valid = np.isfinite(cloud[:, :, 2])
    sel = (stat_mask > 0) & valid
    if sel.sum() < 20:                              # tiny mask after erosion: use what there is
        sel = (mask > 0) & valid
    if sel.sum() < 20:
        return None
    pts = cloud[sel]
    height = robust_stat(pts[:, 2], p.statistic)
    if height < p.min_height_m:
        return None

    if p.refine_with_plane:
        vs, us = np.nonzero(mask)
        xy = rays_to_plane(us.astype(float), vs.astype(float), K, T, height)[:, :2]
        center_xy, length, width, yaw, corners = rect_long_axis(xy)
    else:
        xy = pts[:, :2]
        _, length, width, yaw, corners = rect_long_axis(xy)
        center_xy = np.array([robust_stat(xy[:, 0], p.statistic), robust_stat(xy[:, 1], p.statistic)])

    # naive yaw from the rectangle in pixels: image up = +x, image right = -y (only right if looking down)
    vs, us = np.nonzero(mask)
    _, _, _, _, px_corners = rect_long_axis(np.column_stack([us, vs]))
    e1, e2 = px_corners[1] - px_corners[0], px_corners[2] - px_corners[1]
    e = e1 if np.hypot(*e1) >= np.hypot(*e2) else e2
    yaw_px = axis_angle(math.atan2(-e[0], -e[1]))

    opening = width + p.clearance_m
    return BoxGrasp(label=label, position=np.array([center_xy[0], center_xy[1], height]), yaw=yaw,
                    length=length, width=width, height=height, opening=opening,
                    graspable=opening <= p.gripper_max_m,
                    corners=np.column_stack([corners, np.full(4, height)]), n_points=int(sel.sum()),
                    yaw_pca=pca_yaw(xy), yaw_pixels=yaw_px)


def detect_grasps(bgr: np.ndarray, depth: np.ndarray, K: np.ndarray, T: np.ndarray,
                  p: GraspParams | None = None):
    """Full pipeline. Returns (grasps, masks), sorted by distance to the base (closest first)."""
    p = p or GraspParams()
    depth_m = depth_to_meters(depth)
    cloud = cloud_in_base(depth_m, K, T)
    grasps, masks = [], []
    for label, mask in segment_boxes(bgr, depth_m, p):
        g = estimate_grasp(label, mask, cloud, K, T, p)
        if g is not None:
            grasps.append(g)
            masks.append(mask)
    order = sorted(range(len(grasps)), key=lambda i: float(np.hypot(*grasps[i].position[:2])))
    return [grasps[i] for i in order], [masks[i] for i in order]


# ------------------------------------------------------------------ drawing


def draw_grasps(bgr: np.ndarray, grasps: list[BoxGrasp], K: np.ndarray, T: np.ndarray,
                masks: list[np.ndarray] | None = None, finger_len: float = 0.03, legend: bool = True) -> np.ndarray:
    """Debug image: top face masks, footprint, long axis (red) and finger closing axis (green)."""
    img = bgr.copy()
    if masks:
        tint = img.copy()
        for g, m in zip(grasps, masks):
            tint[m > 0] = (255, 255, 255)
        img = cv2.addWeighted(img, 0.6, tint, 0.4, 0)
    for i, g in enumerate(grasps):
        poly = project_to_image(g.corners, K, T)
        ok_color = (60, 200, 60) if g.graspable else (40, 40, 230)
        cv2.polylines(img, [np.round(poly).astype(np.int32)], True, ok_color, 2, cv2.LINE_AA)
        c, s = math.cos(g.yaw), math.sin(g.yaw)
        long_dir, close_dir = np.array([c, s, 0.0]), np.array([-s, c, 0.0])
        p0 = g.position
        pts = np.array([p0, p0 + long_dir * (g.length / 2 + 0.02),
                        p0 - close_dir * g.opening / 2, p0 + close_dir * g.opening / 2])
        px = np.round(project_to_image(pts, K, T)).astype(int)
        cv2.arrowedLine(img, tuple(px[0]), tuple(px[1]), (30, 30, 230), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.line(img, tuple(px[2]), tuple(px[3]), (40, 220, 40), 2, cv2.LINE_AA)
        for f in (-1, 1):                           # the two fingers, short bars along the long axis
            fc = p0 + f * close_dir * g.opening / 2
            seg = np.round(project_to_image(np.array([fc - long_dir * finger_len / 2,
                                                      fc + long_dir * finger_len / 2]), K, T)).astype(int)
            cv2.line(img, tuple(seg[0]), tuple(seg[1]), (40, 220, 40), 4, cv2.LINE_AA)
        cv2.circle(img, tuple(px[0]), 4, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(img, tuple(px[0]), 4, (0, 0, 0), 1, cv2.LINE_AA)
        _text(img, f"{i}", (int(px[0][0]) + 7, int(px[0][1]) + 16), 0.55)
    if legend and grasps:                           # one line per grasp in the top-left corner
        lines = [f"{i} {g.label:<6} yaw {math.degrees(g.yaw):+4.0f} apertura {g.opening * 1000:3.0f}mm"
                 + ("" if g.graspable else " NO CABE") for i, g in enumerate(grasps)]
        h = 18 * len(lines) + 8
        overlay = img.copy()
        w = max(cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)[0][0] for s in lines) + 16
        cv2.rectangle(overlay, (4, 4), (4 + w, 4 + h), (0, 0, 0), -1)
        img = cv2.addWeighted(overlay, 0.45, img, 0.55, 0)
        for k, line in enumerate(lines):
            _text(img, line, (10, 22 + 18 * k), 0.45)
    return img


def _text(img: np.ndarray, text: str, org, scale: float):
    """White text with a black outline, readable on any background."""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (255, 255, 255), 1, cv2.LINE_AA)
