"""Grid navigation from a ceiling image: occupancy grid, A*, path smoothing, pure pursuit.

Pure logic, no ROS. The nodes `map_builder` and `grid_planner`, the offline script and
the tests import it.

Pipeline:
  1. build_map: ceiling image (orthographic, known meters per pixel) -> obstacle mask
     (dark, unsaturated pixels = gray boxes) -> erase the robot itself -> green goal box
     -> occupancy grid (resolution in m per cell, row 0 at the lowest y like ROS).
  2. inflate: dilate obstacles by robot radius + safety margin, so the robot can be
     planned as a point.
  3. grid_astar: A* with 4 or 8 neighbors (diagonal cost sqrt(2), no corner cutting).
     heuristic_weight = 0 turns it into Dijkstra.
  4. shortcut_path: drop waypoints while there is line of sight on the inflated grid.
  5. PurePursuit: follow the waypoints with a lookahead point, (v, w) for a unicycle.
  6. GridNavigator: glues 2..5, replans when a new obstacle blocks the remaining path.

Frames: world = odom (x, y on the floor, z up). Grid cell (row, col): row along +y,
col along +x, cell (0, 0) has its lower left corner at (origin_x, origin_y).
The image has row 0 at the top (max y), so image -> grid flips the rows.
"""

from __future__ import annotations

import heapq
import math
import time
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np
from bootcamp_pipeline.control import clamp
from bootcamp_pipeline.vision import color_mask, find_blobs

FREE, OCCUPIED = 0, 1
SQRT2 = math.sqrt(2.0)
NEIGHBORS_4 = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0))
NEIGHBORS_8 = NEIGHBORS_4 + ((1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))

Cell = tuple[int, int]


# ----------------------------------------------------------------- geometry of grid and image


@dataclass(frozen=True)
class GridSpec:
    """Metric definition of an occupancy grid (what OccupancyGrid.info carries)."""

    resolution: float   # meters per cell
    origin_x: float     # world x of the lower left corner of cell (0, 0)
    origin_y: float
    rows: int           # cells along y (OccupancyGrid height)
    cols: int           # cells along x (OccupancyGrid width)

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Cell (row, col) that contains the world point (it may be outside the grid)."""
        return (int(math.floor((y - self.origin_y) / self.resolution)),
                int(math.floor((x - self.origin_x) / self.resolution)))

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        """World (x, y) of the cell center."""
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def inside(self, row: int, col: int) -> bool:
        return 0 <= row < self.rows and 0 <= col < self.cols


@dataclass(frozen=True)
class ImageSpec:
    """Orthographic ceiling image: which floor rectangle it covers and its scale."""

    extent: tuple[float, float, float, float]   # (xmin, xmax, ymin, ymax) in meters
    px_per_m: float

    def world_to_px(self, x: float, y: float) -> tuple[float, float]:
        xmin, _, _, ymax = self.extent
        return (x - xmin) * self.px_per_m, (ymax - y) * self.px_per_m

    def px_to_world(self, u: float, v: float) -> tuple[float, float]:
        xmin, _, _, ymax = self.extent
        return xmin + u / self.px_per_m, ymax - v / self.px_per_m

    def grid_spec(self, resolution: float) -> GridSpec:
        xmin, xmax, ymin, ymax = self.extent
        return GridSpec(resolution, xmin, ymin,
                        rows=int(round((ymax - ymin) / resolution)),
                        cols=int(round((xmax - xmin) / resolution)))


# ----------------------------------------------------------------- image -> occupancy grid


def obstacle_mask(bgr: np.ndarray, max_value: int = 180, max_saturation: int = 50,
                  open_kernel: int = 3) -> np.ndarray:
    """uint8 mask (255 = obstacle) of dark gray pixels: low saturation and low value.

    The floor is light gray (V around 245), grid lines are 200 or more, so V < 180 keeps
    only the boxes. Colored drawings (trail, field of view) have high saturation and
    are ignored. The opening removes 1 px lines and text.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = ((hsv[..., 2] < max_value) & (hsv[..., 1] < max_saturation)).astype(np.uint8) * 255
    if open_kernel > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((open_kernel, open_kernel), np.uint8))
    return mask


def mask_to_grid(mask: np.ndarray, spec: GridSpec, occupied_fraction: float = 0.0) -> np.ndarray:
    """Occupancy grid (uint8, 1 = occupied) from an image mask covering the whole grid.

    A cell is occupied if more than occupied_fraction of its pixels are obstacle
    (0.0 = any pixel, the safe choice). Rows are flipped: grid row 0 is the lowest y.
    """
    frac = cv2.resize((mask > 0).astype(np.float32), (spec.cols, spec.rows), interpolation=cv2.INTER_AREA)
    grid = (frac > occupied_fraction + 1e-6).astype(np.uint8)
    return np.ascontiguousarray(np.flipud(grid))


def inflate(grid: np.ndarray, radius_m: float, resolution: float) -> np.ndarray:
    """Dilate occupied cells by a disc of radius_m (morphological dilation)."""
    r = int(math.ceil(radius_m / resolution - 1e-9))
    if r <= 0:
        return grid.copy()
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    return cv2.dilate(grid.astype(np.uint8), kernel)


@dataclass
class MapResult:
    grid: np.ndarray                   # 1 = occupied, row 0 = lowest y
    spec: GridSpec
    mask: np.ndarray                   # obstacle mask in image pixels (255 = obstacle)
    goal_xy: tuple[float, float] | None
    goal_mask: np.ndarray              # goal color mask in image pixels


def find_goal(bgr: np.ndarray, image_spec: ImageSpec, color: str = "green",
              min_area: float = 200.0) -> tuple[tuple[float, float] | None, np.ndarray]:
    """World (x, y) of the biggest blob of the goal color, and a mask with only that blob.

    Only the chosen blob goes in the mask: other small things of the same color (the
    green axis arrow of the top view) must not become obstacles.
    """
    mask = color_mask(bgr, color)
    blobs = find_blobs(mask, min_area=min_area, label=color)
    only = np.zeros_like(mask)
    if not blobs:
        return None, only
    x, y, w, h = blobs[0].bbox
    only[y:y + h, x:x + w] = mask[y:y + h, x:x + w]
    return image_spec.px_to_world(blobs[0].cx, blobs[0].cy), only


def build_map(bgr: np.ndarray, image_spec: ImageSpec, resolution: float,
              robot_xy: tuple[float, float] | None = None, robot_erase_radius: float = 0.24,
              goal_color: str = "green") -> MapResult:
    """Ceiling image to occupancy grid. The goal box counts as an obstacle (do not hit it)."""
    mask = obstacle_mask(bgr)
    if robot_xy is not None:      # the camera also sees the robot: it is not an obstacle
        u, v = image_spec.world_to_px(*robot_xy)
        cv2.circle(mask, (int(round(u)), int(round(v))),
                   int(math.ceil(robot_erase_radius * image_spec.px_per_m)), 0, -1)
    goal_xy, goal_mask = find_goal(bgr, image_spec, goal_color)
    mask = cv2.bitwise_or(mask, cv2.dilate(goal_mask, np.ones((3, 3), np.uint8)))
    spec = image_spec.grid_spec(resolution)
    return MapResult(mask_to_grid(mask, spec), spec, mask, goal_xy, goal_mask)


# ----------------------------------------------------------------- search


@dataclass
class PlanResult:
    path: list[Cell] | None     # cells from start to goal, or None
    cost: float                 # path cost in cells (multiply by resolution for meters)
    expanded: int               # nodes taken out of the open list (the work A* did)
    time_ms: float
    closed: list[Cell] = field(default_factory=list)   # expanded cells, for figures


def heuristic(a: Cell, b: Cell, connectivity: int) -> float:
    """Manhattan for 4 neighbors, octile for 8. Both are admissible (never overestimate)."""
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    if connectivity == 4:
        return float(dr + dc)
    return float(dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def grid_astar(grid: np.ndarray, start: Cell, goal: Cell, connectivity: int = 8,
               heuristic_weight: float = 1.0) -> PlanResult:
    """A* on a grid (1 = occupied). 8 neighbors: diagonal cost sqrt(2) and no corner cutting.

    heuristic_weight = 0 gives Dijkstra (same path cost, many more expansions).
    """
    t0 = time.perf_counter()
    rows, cols = grid.shape
    neighbors = NEIGHBORS_4 if connectivity == 4 else NEIGHBORS_8
    free = grid == FREE
    if not (free[start] and free[goal]):
        return PlanResult(None, math.inf, 0, (time.perf_counter() - t0) * 1e3)
    g = {start: 0.0}
    came_from: dict[Cell, Cell | None] = {start: None}
    h0 = heuristic(start, goal, connectivity)
    open_heap = [(heuristic_weight * h0, h0, start)]   # (f, h, cell): ties go to the cell nearer the goal
    closed: set[Cell] = set()
    order: list[Cell] = []
    while open_heap:
        _, _, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue                      # stale entry, a cheaper one was already expanded
        closed.add(cur)
        order.append(cur)
        if cur == goal:
            path = [cur]
            while came_from[path[-1]] is not None:
                path.append(came_from[path[-1]])
            return PlanResult(path[::-1], g[goal], len(order), (time.perf_counter() - t0) * 1e3, order)
        r, c = cur
        for dr, dc, step in neighbors:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols) or not free[nr, nc]:
                continue
            if dr and dc and not (free[r + dr, c] and free[r, c + dc]):
                continue                  # diagonal would cut the corner of an obstacle
            ng = g[cur] + step
            if ng < g.get((nr, nc), math.inf):
                g[(nr, nc)] = ng
                came_from[(nr, nc)] = cur
                h = heuristic((nr, nc), goal, connectivity)
                heapq.heappush(open_heap, (ng + heuristic_weight * h, h, (nr, nc)))
    return PlanResult(None, math.inf, len(order), (time.perf_counter() - t0) * 1e3, order)


def nearest_free(grid: np.ndarray, cell: Cell, max_dist: int = 40) -> Cell | None:
    """Closest free cell to `cell` (BFS over all cells, 4 neighbors), or None."""
    rows, cols = grid.shape
    r0 = int(clamp(cell[0], 0, rows - 1))
    c0 = int(clamp(cell[1], 0, cols - 1))
    if grid[r0, c0] == FREE:
        return r0, c0
    seen = {(r0, c0)}
    queue = deque([(r0, c0)])
    while queue:
        r, c = queue.popleft()
        for dr, dc, _ in NEIGHBORS_4:
            n = (r + dr, c + dc)
            if n in seen or not (0 <= n[0] < rows and 0 <= n[1] < cols):
                continue
            if abs(n[0] - r0) + abs(n[1] - c0) > max_dist:
                continue
            if grid[n] == FREE:
                return n
            seen.add(n)
            queue.append(n)
    return None


def nearest_reachable(grid: np.ndarray, start: Cell, cell: Cell) -> Cell | None:
    """Free cell closest to `cell` that is connected to `start` (same free region).

    The plain closest free cell can be in a closed pocket (behind the goal box, for
    example), and then A* explores the whole map to say "no path". Labeling the free
    regions first (connected components, 8 neighbors) avoids it.
    """
    if grid[start] != FREE:
        return None
    _, labels = cv2.connectedComponents((grid == FREE).astype(np.uint8), connectivity=8)
    rr, cc = np.nonzero(labels == labels[start])
    k = int(np.argmin((rr - cell[0]) ** 2 + (cc - cell[1]) ** 2))
    return int(rr[k]), int(cc[k])


def path_length_cells(path: list[Cell]) -> float:
    """Euclidean length of a cell path, in cells."""
    p = np.asarray(path, float)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


# ----------------------------------------------------------------- smoothing


def line_of_sight(grid: np.ndarray, a: Cell, b: Cell, step: float = 0.25) -> bool:
    """True if the straight segment between two cell centers only crosses free cells.

    Samples the segment every `step` cells. Fine here because the grid is inflated,
    a supercover line (every cell the segment touches) is the exact version.
    """
    n = max(int(math.ceil(max(abs(b[0] - a[0]), abs(b[1] - a[1])) / step)), 1)
    t = np.linspace(0.0, 1.0, n + 1)
    rr = np.floor(a[0] + (b[0] - a[0]) * t + 0.5).astype(int)
    cc = np.floor(a[1] + (b[1] - a[1]) * t + 0.5).astype(int)
    rows, cols = grid.shape
    if rr.min() < 0 or cc.min() < 0 or rr.max() >= rows or cc.max() >= cols:
        return False
    return bool(np.all(grid[rr, cc] == FREE))


def shortcut_path(grid: np.ndarray, path: list[Cell]) -> list[Cell]:
    """Keep only the cells needed: from each kept cell jump to the farthest visible one."""
    if len(path) <= 2:
        return list(path)
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_of_sight(grid, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def densify(points, spacing: float = 0.02) -> np.ndarray:
    """Polyline resampled with points every `spacing` meters (keeps the corners)."""
    pts = np.asarray(points, float)
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(int(math.ceil(np.linalg.norm(b - a) / spacing)), 1)
        out.extend(a + (b - a) * (k / n) for k in range(1, n + 1))
    return np.array(out)


# ----------------------------------------------------------------- following


@dataclass
class PurePursuit:
    """Pure pursuit for a unicycle: drive on the arc that passes through a lookahead point.

    The lookahead point is the first path point at distance >= lookahead from the
    robot, searched forward from the closest point (never backwards). In the robot
    frame it is (xr, yr) at distance Ld, and the arc through it has curvature
    k = 2 * yr / Ld^2. Then w = v * k. A bigger lookahead is smoother but cuts corners.
    """

    lookahead: float = 0.35      # m
    max_v: float = 0.30          # m/s
    max_w: float = 1.2           # rad/s
    min_v: float = 0.05          # m/s, while driving (not when turning in place)
    goal_tol: float = 0.08       # m
    slow_radius: float = 0.5     # m, slow down linearly inside this distance to the end
    turn_in_place: float = 1.0   # rad, bigger heading error: rotate first, do not drive blind
    k_turn: float = 1.5          # rad/s per rad when turning in place
    path: np.ndarray | None = None
    index: int = 0
    target: tuple[float, float] | None = None

    def set_path(self, waypoints):
        self.path = densify(waypoints)
        self.index = 0
        self.target = None

    def remaining(self) -> np.ndarray:
        return np.empty((0, 2)) if self.path is None else self.path[self.index:]

    def command(self, x: float, y: float, yaw: float) -> tuple[float, float, bool]:
        """(v, w, done) for the robot pose in the world frame."""
        if self.path is None or len(self.path) == 0:
            return 0.0, 0.0, False
        pos = np.array([x, y])
        end = self.path[-1]
        dist_end = float(np.linalg.norm(end - pos))
        if dist_end < self.goal_tol:
            self.target = (float(end[0]), float(end[1]))
            return 0.0, 0.0, True
        window = self.path[self.index:self.index + 100]          # search ahead only
        self.index += int(np.argmin(np.linalg.norm(window - pos, axis=1)))
        ahead = np.linalg.norm(self.path[self.index:] - pos, axis=1)
        far = np.nonzero(ahead >= self.lookahead)[0]
        tx, ty = self.path[self.index + far[0]] if len(far) else end
        self.target = (float(tx), float(ty))
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = tx - x, ty - y
        xr, yr = c * dx + s * dy, -s * dx + c * dy               # lookahead point in base_link
        alpha = math.atan2(yr, xr)
        if abs(alpha) > self.turn_in_place:
            return 0.0, clamp(self.k_turn * alpha, -self.max_w, self.max_w), False
        ld2 = max(xr * xr + yr * yr, 1e-6)
        curvature = 2.0 * yr / ld2
        v = clamp(self.max_v * dist_end / self.slow_radius, self.min_v, self.max_v)
        w = v * curvature
        if abs(w) > self.max_w:            # keep the arc: lower v instead of clipping w alone
            v *= self.max_w / abs(w)
            w = math.copysign(self.max_w, w)
        return v, w, False


# ----------------------------------------------------------------- the whole navigator


@dataclass
class NavConfig:
    resolution: float = 0.05       # m per cell
    robot_radius: float = 0.18     # m, circle that contains the robot footprint
    safety_margin: float = 0.12    # m, extra inflation (map error, pure pursuit cutting corners)
    connectivity: int = 8
    lookahead: float = 0.35
    max_v: float = 0.30
    max_w: float = 1.2
    goal_tol: float = 0.08

    @property
    def inflation(self) -> float:
        return self.robot_radius + self.safety_margin


@dataclass
class PlanEvent:
    """One planning call, kept for logs and figures."""

    t: float
    reason: str                      # "initial", "blocked" (new obstacle on the path) or "retry"
    start: tuple[float, float]
    cells: list[Cell] | None
    waypoints: list[tuple[float, float]]
    result: PlanResult


class GridNavigator:
    """Holds the latest grid, plans with A*, smooths, follows, replans when blocked.

    update_grid() is called on every new map, command() on every control tick.
    """

    IDLE, FOLLOWING, NO_PATH, ARRIVED = "IDLE", "FOLLOWING", "NO_PATH", "ARRIVED"

    def __init__(self, cfg: NavConfig | None = None):
        self.cfg = cfg or NavConfig()
        self.pursuit = PurePursuit(lookahead=self.cfg.lookahead, max_v=self.cfg.max_v,
                                   max_w=self.cfg.max_w, goal_tol=self.cfg.goal_tol)
        self.spec: GridSpec | None = None
        self.grid: np.ndarray | None = None
        self.inflated: np.ndarray | None = None      # robot radius + safety margin: used to plan
        self.lethal: np.ndarray | None = None        # robot radius only: inside it the robot touches
        self.goal_xy: tuple[float, float] | None = None
        self.goal_cell: Cell | None = None
        self.waypoints: list[tuple[float, float]] = []
        self.events: list[PlanEvent] = []
        self.state = self.IDLE

    def set_goal(self, goal_xy: tuple[float, float]):
        """Goal in world coordinates (it can be inside an obstacle, e.g. the goal box center)."""
        self.goal_xy = (float(goal_xy[0]), float(goal_xy[1]))

    def update_grid(self, grid: np.ndarray, spec: GridSpec, robot_xy: tuple[float, float],
                    t: float = 0.0) -> bool:
        """New raw grid. Inflates it and replans if needed. Returns True if it planned."""
        self.grid, self.spec = grid, spec
        self.inflated = inflate(grid, self.cfg.inflation, spec.resolution)
        self.lethal = inflate(grid, self.cfg.robot_radius, spec.resolution)
        if self.goal_xy is None or self.state == self.ARRIVED:
            return False
        if self.state == self.FOLLOWING and not self.path_blocked():
            return False
        reason = "initial" if not self.events else ("blocked" if self.state == self.FOLLOWING else "retry")
        return self.plan(robot_xy, t, reason)

    def path_blocked(self) -> bool:
        """True if the remaining path now crosses the lethal grid (a new obstacle).

        It checks the lethal grid (robot radius only), not the planning one: the robot
        may drive inside the safety margin for a moment, and that must not trigger a
        replan on every map. Something that would really touch the robot does.
        """
        rest = self.pursuit.remaining()
        if len(rest) == 0:
            return False
        cells = np.array([self.spec.world_to_cell(x, y) for x, y in rest[::2]])
        ok = (cells[:, 0] >= 0) & (cells[:, 0] < self.spec.rows) & (cells[:, 1] >= 0) & (cells[:, 1] < self.spec.cols)
        if not np.all(ok):
            return True
        return bool(np.any(self.lethal[cells[:, 0], cells[:, 1]] != FREE))

    def plan(self, robot_xy: tuple[float, float], t: float = 0.0, reason: str = "initial") -> bool:
        spec, occ = self.spec, self.inflated
        # The robot can be inside the inflated band (it is not a collision): start from the
        # closest free cell. The goal box center is inside an obstacle: same trick.
        start = nearest_free(occ, spec.world_to_cell(*robot_xy))
        self.goal_cell = None if start is None else nearest_reachable(occ, start, spec.world_to_cell(*self.goal_xy))
        if start is None or self.goal_cell is None:
            result = PlanResult(None, math.inf, 0, 0.0)
        else:
            result = grid_astar(occ, start, self.goal_cell, self.cfg.connectivity)
        if result.path is None:
            self.waypoints = []
            self.pursuit.path = None
            self.state = self.NO_PATH
            self.events.append(PlanEvent(t, reason, robot_xy, None, [], result))
            return False
        cells = shortcut_path(occ, result.path)
        self.waypoints = [tuple(robot_xy)] + [spec.cell_to_world(r, c) for r, c in cells[1:]]
        self.pursuit.set_path(self.waypoints)
        self.state = self.FOLLOWING
        self.events.append(PlanEvent(t, reason, robot_xy, result.path, list(self.waypoints), result))
        return True

    def command(self, x: float, y: float, yaw: float) -> tuple[float, float]:
        """(v, w) for the current pose. Zero unless FOLLOWING."""
        if self.state != self.FOLLOWING:
            return 0.0, 0.0
        v, w, done = self.pursuit.command(x, y, yaw)
        if done:
            self.state = self.ARRIVED
        return v, w

    @property
    def replans(self) -> int:
        return sum(1 for e in self.events if e.reason != "initial")


# ----------------------------------------------------------------- evaluation helpers


def distance_to_box(px: float, py: float, cx: float, cy: float, yaw: float,
                    length: float, width: float) -> float:
    """Distance from a point to a rotated rectangle on the floor (0 if inside)."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - cx, py - cy
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return math.hypot(max(abs(lx) - length / 2, 0.0), max(abs(ly) - width / 2, 0.0))


# ----------------------------------------------------------------- debug drawing


def grid_image(grid: np.ndarray, inflated: np.ndarray, scale: int = 6) -> np.ndarray:
    """BGR picture of a grid, row 0 at the bottom: free white, inflated band orange, occupied dark."""
    img = np.full(grid.shape + (3,), 255, np.uint8)
    img[inflated != FREE] = (150, 200, 255)
    img[grid != FREE] = (70, 70, 70)
    img = np.flipud(img)
    return cv2.resize(img, (grid.shape[1] * scale, grid.shape[0] * scale), interpolation=cv2.INTER_NEAREST)


def draw_navigation(img: np.ndarray, image_spec: ImageSpec, waypoints=None, robot_pose=None,
                    goal_xy=None, target=None, text: str | None = None) -> np.ndarray:
    """Draw plan, robot, goal and lookahead point on an image with the given ImageSpec."""
    out = img.copy()

    def px(x, y):
        u, v = image_spec.world_to_px(x, y)
        return int(round(u)), int(round(v))

    if waypoints is not None and len(waypoints) > 1:
        pts = np.array([px(x, y) for x, y in waypoints], np.int32)
        cv2.polylines(out, [pts], False, (200, 120, 0), 2)
        for p in pts:
            cv2.circle(out, tuple(int(a) for a in p), 4, (200, 120, 0), -1)
    if goal_xy is not None:
        cv2.drawMarker(out, px(*goal_xy), (0, 140, 0), cv2.MARKER_STAR, 18, 2)
    if target is not None:
        cv2.circle(out, px(*target), 5, (0, 0, 220), -1)
    if robot_pose is not None:
        x, y, yaw = robot_pose
        cv2.circle(out, px(x, y), int(0.18 * image_spec.px_per_m), (60, 60, 60), 2)
        cv2.line(out, px(x, y), px(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw)), (60, 60, 60), 2)
        if target is not None:
            cv2.line(out, px(x, y), px(*target), (0, 0, 220), 1)
    if text:
        cv2.putText(out, text, (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 1)
    return out
