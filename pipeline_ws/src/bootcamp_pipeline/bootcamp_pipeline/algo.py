"""Small algorithm helpers for the step between detection and action (no ROS)."""

from __future__ import annotations

import heapq
import math

import numpy as np

# --------------------------------------------------------------- transforms


def rot2d(theta: float) -> np.ndarray:
    """2D rotation matrix for an angle in radians."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def rot_z(theta: float) -> np.ndarray:
    """3D rotation about Z, angle in radians."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def make_transform(R: np.ndarray, t) -> np.ndarray:
    """4x4 homogeneous transform from rotation and translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def invert_transform(T: np.ndarray) -> np.ndarray:
    """Inverse of a rigid transform: R^T and -R^T t."""
    R, t = T[:3, :3], T[:3, 3]
    return make_transform(R.T, -R.T @ t)


def apply_transform(T: np.ndarray, p) -> np.ndarray:
    """Apply a 4x4 transform to a 3D point."""
    return (T @ np.append(np.asarray(p, float), 1.0))[:3]


# --------------------------------------------------------------- ordering


def nearest_first(points, origin) -> list[int]:
    """Indices of points sorted by distance to origin."""
    d = np.linalg.norm(np.asarray(points, float) - np.asarray(origin, float), axis=1)
    return list(np.argsort(d, kind="stable"))


def greedy_route(points, start) -> list[int]:
    """Visit order by repeatedly going to the nearest unvisited point."""
    pts = np.asarray(points, float)
    left = set(range(len(pts)))
    cur = np.asarray(start, float)
    order = []
    while left:
        i = min(left, key=lambda k: np.linalg.norm(pts[k] - cur))
        order.append(i)
        cur = pts[i]
        left.remove(i)
    return order


# --------------------------------------------------------------- assignment


def greedy_assignment(cost: np.ndarray) -> list[tuple[int, int]]:
    """Pairs (row, col) taking the cheapest remaining pair each time. Not optimal."""
    cost = np.asarray(cost, float)
    pairs, used_r, used_c = [], set(), set()
    for flat in np.argsort(cost, axis=None):
        r, c = divmod(int(flat), cost.shape[1])
        if r not in used_r and c not in used_c:
            pairs.append((r, c))
            used_r.add(r)
            used_c.add(c)
    return sorted(pairs)


def optimal_assignment(cost: np.ndarray) -> list[tuple[int, int]]:
    """Hungarian algorithm via SciPy, falls back to greedy if SciPy is missing."""
    try:
        from scipy.optimize import linear_sum_assignment
    except ImportError:
        return greedy_assignment(cost)
    rows, cols = linear_sum_assignment(np.asarray(cost, float))
    return sorted(zip(rows.tolist(), cols.tolist()))


# --------------------------------------------------------------- tracking


class CentroidTracker:
    """Keeps stable ids for detections across frames by nearest centroid."""

    def __init__(self, max_dist: float = 50.0, max_missed: int = 5):
        self.max_dist = max_dist
        self.max_missed = max_missed
        self.tracks: dict[int, np.ndarray] = {}
        self.missed: dict[int, int] = {}
        self._next = 0

    def update(self, centroids) -> dict[int, np.ndarray]:
        """Match new centroids to tracks, create new ones, drop stale ones."""
        pts = [np.asarray(c, float) for c in centroids]
        unmatched = set(range(len(pts)))
        for tid in list(self.tracks):
            if not unmatched:
                self.missed[tid] += 1
                continue
            j = min(unmatched, key=lambda k: np.linalg.norm(pts[k] - self.tracks[tid]))
            if np.linalg.norm(pts[j] - self.tracks[tid]) <= self.max_dist:
                self.tracks[tid] = pts[j]
                self.missed[tid] = 0
                unmatched.remove(j)
            else:
                self.missed[tid] += 1
        for j in sorted(unmatched):
            self.tracks[self._next] = pts[j]
            self.missed[self._next] = 0
            self._next += 1
        for tid in [t for t, m in self.missed.items() if m > self.max_missed]:
            del self.tracks[tid], self.missed[tid]
        return dict(self.tracks)


# --------------------------------------------------------------- planning


def astar(grid, start, goal):
    """Shortest 4-connected path on a grid (1 = obstacle), or None."""
    rows, cols = len(grid), len(grid[0])

    def h(p):
        return abs(p[0] - goal[0]) + abs(p[1] - goal[1])

    open_set = [(h(start), 0, start)]
    came_from = {start: None}
    g = {start: 0}
    while open_set:
        _, cost, cur = heapq.heappop(open_set)
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = came_from[cur]
            return path[::-1]
        if cost > g[cur]:
            continue
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (cur[0] + dr, cur[1] + dc)
            if 0 <= nxt[0] < rows and 0 <= nxt[1] < cols and grid[nxt[0]][nxt[1]] == 0:
                ng = cost + 1
                if ng < g.get(nxt, math.inf):
                    g[nxt] = ng
                    came_from[nxt] = cur
                    heapq.heappush(open_set, (ng + h(nxt), ng, nxt))
    return None


# --------------------------------------------------------------- placement


def rects_overlap(a, b) -> bool:
    """True if two (x, y, w, h) rectangles overlap with non-zero area."""
    return a[0] < b[0] + b[2] and b[0] < a[0] + a[2] and a[1] < b[1] + b[3] and b[1] < a[1] + a[3]


def place_rectangles(sizes, area_w: float, area_h: float, allow_rotation: bool = True):
    """Greedy 2D placement: biggest first, candidates at origin and next to placed boxes.

    Returns a list of (index, x, y, w, h) for placed items and a list of indices
    that did not fit.
    """
    order = sorted(range(len(sizes)), key=lambda i: sizes[i][0] * sizes[i][1], reverse=True)
    placed, unplaced = [], []
    for i in order:
        w0, h0 = sizes[i]
        options = [(w0, h0)] + ([(h0, w0)] if allow_rotation and w0 != h0 else [])
        candidates = {(0.0, 0.0)}
        for _, x, y, w, h in placed:
            candidates |= {(x + w, y), (x, y + h)}
        best = None
        for x, y in candidates:
            for w, h in options:
                r = (x, y, w, h)
                if x + w > area_w or y + h > area_h:
                    continue
                if any(rects_overlap(r, p[1:]) for p in placed):
                    continue
                key = (y, x)  # lowest row first, then closest to origin
                if best is None or key < best[0]:
                    best = (key, r)
        if best is None:
            unplaced.append(i)
        else:
            placed.append((i, *best[1]))
    return placed, unplaced


# --------------------------------------------------------------- smoothing


class ExpFilter:
    """Exponential smoothing of a vector measurement."""

    def __init__(self, alpha: float = 0.3):
        self.alpha = alpha
        self.value = None

    def update(self, x) -> np.ndarray:
        x = np.asarray(x, float)
        self.value = x if self.value is None else self.alpha * x + (1 - self.alpha) * self.value
        return self.value
