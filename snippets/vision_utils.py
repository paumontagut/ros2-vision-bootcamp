"""Reusable OpenCV helpers for a vision pipeline (no ROS dependency).

Copy what you need into a node. Every function works on plain NumPy images
(BGR, uint8) so it can be tested with a saved picture before touching ROS.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

#: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]]: Rough HSV
#: ranges (H in [0, 179]). Red wraps around, so it needs two ranges.
HSV_RANGES = {
    "red": [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))],
    "orange": [((10, 120, 70), (25, 255, 255))],
    "yellow": [((25, 100, 100), (35, 255, 255))],
    "green": [((35, 80, 50), (85, 255, 255))],
    "blue": [((90, 80, 50), (130, 255, 255))],
}


@dataclass(frozen=True)
class Detection:
    """One detected blob.

    Attributes:
        cx (float): Centroid x in pixels.
        cy (float): Centroid y in pixels.
        area (float): Contour area in pixels.
        bbox (tuple[int, int, int, int]): Axis-aligned box (x, y, w, h).
        angle (float): Orientation in degrees from cv2.minAreaRect.
        label (str): Color or class name.
    """

    cx: float
    cy: float
    area: float
    bbox: tuple[int, int, int, int]
    angle: float
    label: str = ""


def color_mask(bgr: np.ndarray, color: str, kernel: int = 5) -> np.ndarray:
    """Binary mask of one color, cleaned with open and close."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in HSV_RANGES[color]:
        mask |= cv2.inRange(hsv, low, high)
    k = np.ones((kernel, kernel), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)


def find_blobs(mask: np.ndarray, min_area: float = 200.0, label: str = "") -> list[Detection]:
    """Detections from a binary mask, largest first."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        m = cv2.moments(c)
        if m["m00"] == 0:
            continue
        (_, _), (_, _), angle = cv2.minAreaRect(c)
        out.append(
            Detection(
                cx=m["m10"] / m["m00"],
                cy=m["m01"] / m["m00"],
                area=area,
                bbox=cv2.boundingRect(c),
                angle=angle,
                label=label,
            )
        )
    return sorted(out, key=lambda d: d.area, reverse=True)


def detect_colors(bgr: np.ndarray, colors=("red", "green", "blue"), min_area: float = 200.0) -> list[Detection]:
    """Detections for several colors at once."""
    dets = []
    for color in colors:
        dets += find_blobs(color_mask(bgr, color), min_area, label=color)
    return dets


def draw_detections(bgr: np.ndarray, dets: list[Detection]) -> np.ndarray:
    """Copy of the image with boxes, centers and labels drawn."""
    img = bgr.copy()
    for d in dets:
        x, y, w, h = d.bbox
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.circle(img, (int(d.cx), int(d.cy)), 4, (0, 0, 255), -1)
        cv2.putText(img, f"{d.label} ({d.cx:.0f},{d.cy:.0f})", (x, max(y - 5, 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return img


def median_depth(depth: np.ndarray, bbox: tuple[int, int, int, int], valid=(1, 10000)) -> float | None:
    """Median depth of the central half of a box, ignoring zeros and outliers."""
    x, y, w, h = bbox
    roi = depth[y + h // 4: y + 3 * h // 4, x + w // 4: x + 3 * w // 4]
    vals = roi[(roi > valid[0]) & (roi < valid[1])]
    return float(np.median(vals)) if vals.size else None


def pixel_to_3d(u: float, v: float, z: float, fx: float, fy: float, cx: float, cy: float) -> np.ndarray:
    """Pinhole back-projection to the camera optical frame (x right, y down, z forward)."""
    return np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])


def intrinsics_from_camera_info(k) -> tuple[float, float, float, float]:
    """(fx, fy, cx, cy) from a CameraInfo.k array of 9 values."""
    return k[0], k[4], k[2], k[5]


def plane_homography(pixel_pts, world_pts) -> np.ndarray:
    """Homography from image pixels to plane coordinates (needs 4 or more pairs)."""
    H, _ = cv2.findHomography(np.asarray(pixel_pts, np.float32), np.asarray(world_pts, np.float32))
    return H


def pixel_to_plane(H: np.ndarray, u: float, v: float) -> np.ndarray:
    """Plane coordinates of one pixel using a homography."""
    return cv2.perspectiveTransform(np.array([[[u, v]]], np.float32), H)[0, 0]


def detect_aruco(gray: np.ndarray, dictionary=cv2.aruco.DICT_4X4_50):
    """ArUco corners and ids, working with old and new OpenCV APIs.

    OpenCV >= 4.7 has cv2.aruco.ArucoDetector. Older versions (4.5.4 is the one
    Ubuntu 22.04 and ROS 2 Humble ship) only have cv2.aruco.detectMarkers.
    corners is a tuple of arrays shaped (1, 4, 2) in order TL, TR, BR, BL.
    """
    d = cv2.aruco.getPredefinedDictionary(dictionary)
    if hasattr(cv2.aruco, "ArucoDetector"):
        corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=cv2.aruco.DetectorParameters_create())
    return corners, ids


def aruco_marker_image(marker_id: int, side_px: int, dictionary=cv2.aruco.DICT_4X4_50) -> np.ndarray:
    """Grayscale image of one marker (for tests or to print). Works on old and new OpenCV."""
    d = cv2.aruco.getPredefinedDictionary(dictionary)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(d, marker_id, side_px)
    return cv2.aruco.drawMarker(d, marker_id, side_px)


def marker_object_points(side: float) -> np.ndarray:
    """3D corners of a square marker of side `side` meters, in the order ArUco returns them.

    TL, TR, BR, BL = (-s/2, s/2), (s/2, s/2), (s/2, -s/2), (-s/2, -s/2) with z = 0.
    This order is required by SOLVEPNP_IPPE_SQUARE. With the y sign flipped the
    rotation comes out 180 degrees off, and IPPE_SQUARE returns a wrong distance.
    """
    h = side / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)


def marker_pose(corners, side: float, K, dist=None):
    """(ok, rvec, tvec) of a square marker in the camera optical frame. tvec in meters.

    corners: the 4 image corners of one marker (any shape that reshapes to (4, 2)).
    K: 3x3 camera matrix (CameraInfo.k reshaped). dist: distortion (CameraInfo.d) or None.
    """
    img = np.asarray(corners, np.float64).reshape(4, 2)
    K = np.asarray(K, np.float64).reshape(3, 3)
    dist = np.zeros(5) if dist is None or len(dist) == 0 else np.asarray(dist, np.float64)
    obj = marker_object_points(side)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    # IPPE_SQUARE can return NaN with ok=True when the marker is seen exactly
    # head-on. A NaN pose later crashes tf2 (LinAlgError). Retry with ITERATIVE.
    if not (ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    ok = bool(ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)))
    return ok, rvec.ravel(), tvec.ravel()


def rvec_to_quaternion(rvec) -> tuple[float, float, float, float]:
    """(x, y, z, w) quaternion from an OpenCV rotation vector (axis * angle)."""
    rvec = np.asarray(rvec, float).ravel()
    angle = float(np.linalg.norm(rvec))
    if angle < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    axis = rvec / angle
    s = math.sin(angle / 2)
    return float(axis[0] * s), float(axis[1] * s), float(axis[2] * s), math.cos(angle / 2)


def shape_name(contour) -> str:
    """Rough shape from the number of vertices of the approximated polygon."""
    peri = cv2.arcLength(contour, True)
    n = len(cv2.approxPolyDP(contour, 0.04 * peri, True))
    if n == 3:
        return "triangle"
    if n == 4:
        _, _, w, h = cv2.boundingRect(contour)
        return "square" if 0.9 <= w / float(h) <= 1.1 else "rectangle"
    area = cv2.contourArea(contour)
    circularity = 4 * math.pi * area / (peri * peri) if peri else 0
    return "circle" if circularity > 0.8 else f"polygon{n}"


def match_template(gray: np.ndarray, template: np.ndarray, threshold: float = 0.8):
    """Top-left corners (x, y) and scores where the template matches above threshold.

    Neighbouring hits of the same object are merged with NMS.
    """
    res = cv2.matchTemplate(gray, template, cv2.TM_CCOEFF_NORMED)
    ys, xs = np.where(res >= threshold)
    th, tw = template.shape[:2]
    boxes = [(int(x), int(y), int(x) + tw, int(y) + th) for x, y in zip(xs, ys)]
    scores = [float(res[y, x]) for x, y in zip(xs, ys)]
    keep = nms(boxes, scores, threshold, 0.3)
    return [((boxes[i][0], boxes[i][1]), scores[i]) for i in keep]


def nms(boxes_xyxy, scores, score_threshold: float = 0.5, iou_threshold: float = 0.45) -> list[int]:
    """Indices kept after non-maximum suppression. Boxes as (x1, y1, x2, y2) in pixels."""
    if len(boxes_xyxy) == 0:
        return []
    xywh = [[float(x1), float(y1), float(x2 - x1), float(y2 - y1)] for x1, y1, x2, y2 in boxes_xyxy]
    idx = cv2.dnn.NMSBoxes(xywh, [float(s) for s in scores], score_threshold, iou_threshold)
    return sorted(np.asarray(idx).ravel().tolist(), key=lambda i: -scores[i])


def iou(a, b) -> float:
    """Intersection over union of two (x1, y1, x2, y2) boxes."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0
