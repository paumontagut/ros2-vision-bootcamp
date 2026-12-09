"""Reusable OpenCV helpers for a vision pipeline (no ROS dependency).

Copy what you need into a node. Every function works on plain NumPy images
(BGR, uint8) so it can be tested with a saved picture before touching ROS.
"""

from __future__ import annotations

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
    """ArUco corners and ids, working with old and new OpenCV APIs."""
    d = cv2.aruco.getPredefinedDictionary(dictionary)
    if hasattr(cv2.aruco, "ArucoDetector"):
        corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d)
    return corners, ids
