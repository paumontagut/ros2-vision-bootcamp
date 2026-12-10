"""Simulador 2.5D mínimo de un robot con cámara pinhole (sin ROS, solo NumPy y OpenCV).

Este archivo no sabe nada de ROS. sim_world.py lo envuelve en un nodo. Separarlo así permite
probarlo con pytest (test/test_sim_core.py) y usarlo desde scripts que generan figuras.

Qué simula:
  * Un suelo plano (z = 0) con patrón de ajedrez, visto a través de una cámara pinhole.
  * Objetos apoyados en el suelo: cajas de colores y marcadores ArUco verticales.
    Los objetos pueden moverse a velocidad constante (cintas transportadoras) o seguir un camino.
  * Un robot diferencial (modelo de uniciclo) que se mueve con comandos (v, w).
  * La cámara va montada en el robot (o fija, para una mesa vista desde arriba).
  * Imagen de color (BGR), profundidad alineada (uint16, milímetros) e intrínsecos.
  * Una vista cenital del mundo para figuras y depuración.

Frames (REP 103):
  world         x, y sobre el suelo, z hacia arriba (hace el papel de "odom")
  base          frame del robot, x hacia delante, y a la izquierda, z hacia arriba
  camera_link   x hacia delante, y a la izquierda, z hacia arriba (pose dada por mount x, z y pitch)
  optical       z hacia delante, x a la derecha, y hacia abajo (lo que usan OpenCV y CameraInfo)

Bloques del archivo:
  mundo         SimObject, Camera, Robot y World (dataclasses), y world_from_dict() que crea el
                mundo a partir del YAML de worlds/.
  geometría     cambios de frame world <-> optical y proyección pinhole de puntos 3D a píxeles.
  renderizado   render(): suelo por lanzado de rayos, después cada objeto como polígonos rellenos
                con prueba de profundidad (z-buffer), de lejos a cerca. Devuelve color y profundidad.
  vista cenital top_view(): dibujo 2D desde arriba con el robot, su campo de visión y los objetos.

Todo son funciones sencillas y clases pequeñas para poder testearlo y reutilizarlo.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

# Rotación de camera_link a óptico: p_optical = R_LINK_TO_OPT @ p_link (x óptico = -y link, y óptico = -z link, z óptico = x link)
R_LINK_TO_OPT = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])

COLORS_BGR = {
    "red": (40, 40, 210),
    "green": (60, 170, 60),
    "blue": (200, 90, 30),
    "yellow": (40, 210, 230),
    "orange": (30, 130, 240),
    "white": (235, 235, 235),
    "black": (25, 25, 25),
    "gray": (128, 128, 128),
}


# ----------------------------------------------------------------- mundo
# Estado del mundo: objetos, cámara, robot y su avance en el tiempo (step). Unidades SI (m, rad, s).


@dataclass
class SimObject:
    """Something standing on the floor.

    kind: "box" (colored box) or "aruco" (vertical marker on a thin white board).
    x, y: center on the floor in meters (world frame). yaw: rotation in radians.
    size: (length along its x, width along its y, height) in meters for boxes.
          For markers, size[0] is the black square side and z_center its height.
    vx, vy: constant velocity in m/s (conveyor). wrap_x: (min, max) to loop on x.
    """

    name: str
    kind: str = "box"
    x: float = 1.0
    y: float = 0.0
    yaw: float = 0.0
    size: tuple = (0.1, 0.1, 0.1)
    color: str = "red"
    marker_id: int = 0
    z_center: float = 0.25
    vx: float = 0.0
    vy: float = 0.0
    wrap_x: tuple | None = None
    path: list | None = None       # waypoints [[x, y], ...] followed in a loop at `speed`
    speed: float = 0.0
    _target: int = 1

    def step(self, dt: float):
        if self.path and self.speed > 0:
            self._follow_path(dt)
            return
        self.x += self.vx * dt
        self.y += self.vy * dt
        if self.wrap_x is not None and self.x > self.wrap_x[1]:
            self.x = self.wrap_x[0] + (self.x - self.wrap_x[1])

    def _follow_path(self, dt: float):
        """Move toward the next waypoint, facing the motion direction, looping over the path."""
        remaining = self.speed * dt
        while remaining > 1e-9:
            tx, ty = self.path[self._target % len(self.path)]
            dx, dy = tx - self.x, ty - self.y
            d = math.hypot(dx, dy)
            if d < 1e-9:
                self._target = (self._target + 1) % len(self.path)
                continue
            self.yaw = math.atan2(dy, dx)
            if d <= remaining:
                self.x, self.y = tx, ty
                remaining -= d
                self._target = (self._target + 1) % len(self.path)
            else:
                self.x += dx / d * remaining
                self.y += dy / d * remaining
                remaining = 0.0


@dataclass
class Camera:
    """Pinhole camera mounted on the robot base (or on a fixed base if the robot never moves)."""

    width: int = 640
    height: int = 480
    fx: float = 500.0
    fy: float = 500.0
    mount_x: float = 0.10    # camera_link position in base (m)
    mount_y: float = 0.0
    mount_z: float = 0.30
    pitch: float = 0.25      # rad, positive looks down (rotation about base y)
    max_depth: float = 8.0   # m, farther floor is drawn as background

    @property
    def cx(self) -> float:
        return self.width / 2.0

    @property
    def cy(self) -> float:
        return self.height / 2.0

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def R_base_link(self) -> np.ndarray:
        """Rotation of camera_link expressed in base (pitch about y)."""
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


@dataclass
class Robot:
    """Unicycle robot. x, y, yaw in the world frame."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0
    max_v: float = 0.5
    max_w: float = 1.5
    trail: list = field(default_factory=list)

    def command(self, v: float, w: float):
        self.v = float(np.clip(v, -self.max_v, self.max_v))
        self.w = float(np.clip(w, -self.max_w, self.max_w))

    def step(self, dt: float):
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = (self.yaw + self.w * dt + math.pi) % (2 * math.pi) - math.pi
        self.trail.append((self.x, self.y))
        if len(self.trail) > 5000:
            self.trail = self.trail[-5000:]


@dataclass
class World:
    objects: list = field(default_factory=list)
    robot: Robot = field(default_factory=Robot)
    camera: Camera = field(default_factory=Camera)
    floor: str = "checker"            # checker, plain or conveyor
    conveyor_y: tuple = (-0.25, 0.25)  # belt band (world y range) when floor == conveyor
    time: float = 0.0

    def step(self, dt: float):
        self.robot.step(dt)
        for o in self.objects:
            o.step(dt)
        self.time += dt

    def find(self, name: str) -> SimObject:
        return next(o for o in self.objects if o.name == name)


def world_from_dict(d: dict) -> World:
    """Build a World from a dict (the YAML world files)."""
    cam = Camera(**d.get("camera", {}))
    rob = Robot(**d.get("robot", {}))
    objs = []
    for o in d.get("objects", []):
        o = dict(o)
        if "size" in o:
            o["size"] = tuple(o["size"])
        if o.get("wrap_x") is not None:
            o["wrap_x"] = tuple(o["wrap_x"])
        objs.append(SimObject(**o))
    w = World(objects=objs, robot=rob, camera=cam, floor=d.get("floor", "checker"))
    if "conveyor_y" in d:
        w.conveyor_y = tuple(d["conveyor_y"])
    return w


# ----------------------------------------------------------------- geometría
# Transformaciones entre frames y proyección pinhole (u = fx * x / z + cx, v = fy * y / z + cy).


def camera_pose_world(world: World):
    """(R_world_link, t_world_link): camera_link pose in the world frame."""
    r, cam = world.robot, world.camera
    c, s = math.cos(r.yaw), math.sin(r.yaw)
    R_wb = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    t_wb = np.array([r.x, r.y, 0.0])
    R_wl = R_wb @ cam.R_base_link()
    t_wl = R_wb @ np.array([cam.mount_x, cam.mount_y, cam.mount_z]) + t_wb
    return R_wl, t_wl


def world_to_optical(world: World, pts_w: np.ndarray) -> np.ndarray:
    """World points (N, 3) to camera optical frame (N, 3)."""
    R_wl, t_wl = camera_pose_world(world)
    p_link = (np.asarray(pts_w, float) - t_wl) @ R_wl          # R_wl^T (p - t), row form
    return p_link @ R_LINK_TO_OPT.T


def optical_to_world(world: World, pts_o: np.ndarray) -> np.ndarray:
    """Optical frame points (N, 3) to world (N, 3). Inverse of world_to_optical."""
    R_wl, t_wl = camera_pose_world(world)
    p_link = np.asarray(pts_o, float) @ R_LINK_TO_OPT
    return p_link @ R_wl.T + t_wl


def project(world: World, pts_o: np.ndarray) -> np.ndarray:
    """Optical points (N, 3) with z > 0 to pixels (N, 2)."""
    cam = world.camera
    p = np.asarray(pts_o, float)
    return np.stack([cam.fx * p[:, 0] / p[:, 2] + cam.cx, cam.fy * p[:, 1] / p[:, 2] + cam.cy], axis=1)


def box_corners(o: SimObject) -> np.ndarray:
    """8 world corners of a box: bottom 4 then top 4 (counterclockwise from above)."""
    L, W, H = o.size
    c, s = math.cos(o.yaw), math.sin(o.yaw)
    local = np.array([[L / 2, W / 2], [-L / 2, W / 2], [-L / 2, -W / 2], [L / 2, -W / 2]])
    xy = local @ np.array([[c, s], [-s, c]]) + [o.x, o.y]
    bottom = np.column_stack([xy, np.zeros(4)])
    top = np.column_stack([xy, np.full(4, H)])
    return np.vstack([bottom, top])


def marker_corners(o: SimObject, side: float | None = None) -> np.ndarray:
    """World corners TL, TR, BR, BL of a vertical marker, as seen by someone facing it.

    The marker faces +yaw direction: its normal points to (cos yaw, sin yaw, 0).
    """
    s = o.size[0] if side is None else side
    n = np.array([math.cos(o.yaw), math.sin(o.yaw), 0.0])
    d = -n                                         # viewer looks along -n
    right = np.array([d[1], -d[0], 0.0])
    up = np.array([0.0, 0.0, 1.0])
    c = np.array([o.x, o.y, o.z_center])
    h = s / 2
    return np.array([c - right * h + up * h, c + right * h + up * h,
                     c + right * h - up * h, c - right * h - up * h])


# ----------------------------------------------------------------- renderizado
# Imagen de color y profundidad. Las cachés guardan lo que no cambia entre frames (rayos por píxel, suelo).


_RAYS_CACHE = {}
_FLOOR_CACHE = {}


FLOOR_STEP = 2   # el suelo se calcula cada 2 píxeles y se escala (4 veces más rápido, es suave de todos modos)


def _pixel_rays(cam: Camera) -> np.ndarray:
    """Ray direction of every FLOOR_STEP-th pixel center in camera_link, z_optical = 1 (cached)."""
    key = (cam.width, cam.height, cam.fx, cam.fy)
    if key not in _RAYS_CACHE:
        k = FLOOR_STEP
        u, v = np.meshgrid(np.arange(0, cam.width, k) + k / 2, np.arange(0, cam.height, k) + k / 2)
        rays_o = np.stack([(u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, np.ones_like(u)], axis=-1)
        _RAYS_CACHE[key] = rays_o.reshape(-1, 3) @ R_LINK_TO_OPT
    return _RAYS_CACHE[key]


def _floor(world: World):
    """Per-pixel ray cast of the floor plane. Returns (bgr, depth_m).

    Cached while the camera does not move (fixed cameras, robot standing still).
    """
    cam = world.camera
    R_wl, t_wl = camera_pose_world(world)
    key = (cam.width, cam.height, cam.fx, cam.fy, world.floor, tuple(world.conveyor_y),
           tuple(np.round(R_wl.ravel(), 9)), tuple(np.round(t_wl, 9)))
    if key in _FLOOR_CACHE:
        img, depth = _FLOOR_CACHE[key]
        return img.copy(), depth.copy()
    if len(_FLOOR_CACHE) > 8:
        _FLOOR_CACHE.clear()
    rays_w = _pixel_rays(cam) @ R_wl.T                               # direction in world
    dz = rays_w[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        tpar = -t_wl[2] / dz                                        # hit z = 0
    hit = (dz < -1e-6) & (tpar > 0)
    pts = t_wl + rays_w * tpar[:, None]
    depth = np.where(hit, tpar, 0.0)                                # rays_o has z = 1, so t is z-depth
    hit &= depth < cam.max_depth

    img = np.empty((len(rays_w), 3), np.uint8)
    img[:] = (205, 200, 195)                                        # background wall
    gx, gy = pts[:, 0], pts[:, 1]
    if world.floor == "checker":
        check = ((np.floor(gx / 0.5) + np.floor(gy / 0.5)) % 2) == 0
        floor = np.where(check[:, None], [168, 168, 168], [150, 150, 150])
        line = (np.abs(gx - np.round(gx)) < 0.006) | (np.abs(gy - np.round(gy)) < 0.006)
        floor[line] = (110, 110, 110)
    elif world.floor == "conveyor":
        y0, y1 = world.conveyor_y
        belt = (gy > y0) & (gy < y1)
        floor = np.where(belt[:, None], [70, 70, 70], [175, 175, 170])
        stripes = belt & ((np.floor((gx - world.time * 0.0) / 0.1) % 2) == 0)
        floor[stripes] = (82, 82, 82)
        edge = (np.abs(gy - y0) < 0.008) | (np.abs(gy - y1) < 0.008)
        floor[edge] = (30, 200, 230)
    else:
        floor = np.tile([175, 175, 170], (len(gx), 1))
    img[hit] = floor[hit].astype(np.uint8)
    depth[~hit] = 0.0
    k = FLOOR_STEP
    hh, ww = len(range(0, cam.height, k)), len(range(0, cam.width, k))
    img = cv2.resize(img.reshape(hh, ww, 3), (cam.width, cam.height), interpolation=cv2.INTER_LINEAR)
    # nearest for depth: linear would invent depths between the floor and the empty background
    depth = cv2.resize(depth.reshape(hh, ww), (cam.width, cam.height), interpolation=cv2.INTER_NEAREST)
    _FLOOR_CACHE[key] = (img, depth)
    return img.copy(), depth.copy()


def _shade(color, factor):
    return tuple(int(np.clip(c * factor, 0, 255)) for c in color)


def _roi(poly_px, shape, pad=2):
    """Bounding box (x0, y0, x1, y1) of a polygon clipped to the image, or None if outside."""
    h, w = shape[:2]
    x0 = max(int(np.floor(poly_px[:, 0].min())) - pad, 0)
    y0 = max(int(np.floor(poly_px[:, 1].min())) - pad, 0)
    x1 = min(int(np.ceil(poly_px[:, 0].max())) + pad, w)
    y1 = min(int(np.ceil(poly_px[:, 1].max())) + pad, h)
    return None if x0 >= x1 or y0 >= y1 else (x0, y0, x1, y1)


def _fill(img, depth, poly_px, color, z):
    """Fill a convex polygon at depth z with a depth test. Returns (roi, mask) or None."""
    roi = _roi(poly_px, depth.shape)
    if roi is None:
        return None
    x0, y0, x1, y1 = roi
    pts = np.round(poly_px - [x0, y0]).astype(np.int32).reshape(-1, 1, 2)
    mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
    cv2.fillConvexPoly(mask, pts, 1, lineType=cv2.LINE_8)
    dz = depth[y0:y1, x0:x1]
    sel = mask.astype(bool) & ((dz == 0) | (dz > z))
    img[y0:y1, x0:x1][sel] = color
    dz[sel] = z
    return roi, sel


_ARUCO_CACHE = {}


def _marker_image(marker_id: int, px: int = 200) -> np.ndarray:
    key = (marker_id, px)
    if key not in _ARUCO_CACHE:
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "generateImageMarker"):
            m = cv2.aruco.generateImageMarker(d, marker_id, px)
        else:
            m = cv2.aruco.drawMarker(d, marker_id, px)
        _ARUCO_CACHE[key] = m
    return _ARUCO_CACHE[key]


def render(world: World, noise: float = 0.0, seed: int | None = None):
    """Render the camera view. Returns (bgr uint8, depth uint16 in millimeters).

    Depth is z-depth (distance along the optical axis), 0 where there is nothing
    (background), aligned pixel by pixel with the color image, like a RealSense
    "aligned_depth_to_color" stream.
    """
    img, depth = _floor(world)
    zbuf = depth.copy()                       # meters, 0 = empty
    cam = world.camera
    near = 0.05

    # Draw far objects first, the depth test keeps the nearest anyway.
    def dist(o):
        return float(np.linalg.norm(world_to_optical(world, np.array([[o.x, o.y, 0.05]]))[0]))

    for o in sorted(world.objects, key=dist, reverse=True):
        if o.kind == "box":
            cw = box_corners(o)
            co = world_to_optical(world, cw)
            if np.any(co[:, 2] < near):
                continue
            px = project(world, co)
            base = COLORS_BGR.get(o.color, (128, 128, 128))
            faces = [([0, 1, 5, 4], 0.75), ([1, 2, 6, 5], 0.65), ([2, 3, 7, 6], 0.75),
                     ([3, 0, 4, 7], 0.85), ([4, 5, 6, 7], 1.15)]
            # visible side faces + top: draw all, depth test per face (z = face mean)
            for idx, f in faces:
                z = float(co[idx, 2].mean())
                _fill(img, zbuf, px[idx], _shade(base, f), z)
        elif o.kind == "aruco":
            border = marker_corners(o, o.size[0] * 1.4)
            inner = marker_corners(o)
            bo = world_to_optical(world, border)
            io = world_to_optical(world, inner)
            if np.any(bo[:, 2] < near) or np.any(io[:, 2] < near):
                continue
            # only visible from the front
            normal = np.array([math.cos(o.yaw), math.sin(o.yaw), 0.0])
            _, t_wl = camera_pose_world(world)
            if np.dot(t_wl - np.array([o.x, o.y, o.z_center]), normal) <= 0:
                continue
            z = float(bo[:, 2].mean())
            filled = _fill(img, zbuf, project(world, bo), (240, 240, 240), z)
            if filled is None:
                continue
            (x0, y0, x1, y1), sel = filled
            ipx = project(world, io).astype(np.float32) - np.float32([x0, y0])
            mk = _marker_image(o.marker_id)
            src = np.float32([[0, 0], [mk.shape[1], 0], [mk.shape[1], mk.shape[0]], [0, mk.shape[0]]])
            H = cv2.getPerspectiveTransform(src, ipx)
            size = (x1 - x0, y1 - y0)
            warped = cv2.warpPerspective(mk, H, size, flags=cv2.INTER_LINEAR)
            wmask = (cv2.warpPerspective(np.full(mk.shape, 255, np.uint8), H, size) > 127) & sel
            img[y0:y1, x0:x1][wmask] = np.repeat(warped[wmask][:, None], 3, axis=1)
            # a post under the board, so it does not float
            post = world_to_optical(world, np.array([[o.x, o.y, 0.0], [o.x, o.y, o.z_center - o.size[0] * 0.7]]))
            if np.all(post[:, 2] > near):
                p0, p1 = project(world, post).astype(int)
                cv2.line(img, tuple(p0), tuple(p1), (60, 60, 60), 3)

    if noise > 0:
        rng = np.random.default_rng(seed)
        img = np.clip(img.astype(np.int16) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    depth_mm = np.clip(zbuf * 1000.0, 0, 65535).astype(np.uint16)
    return img, depth_mm


# ----------------------------------------------------------------- vista cenital
# Imagen 2D desde arriba, en el frame world (odom), para depurar y para las figuras.


def top_view(world: World, extent=(-1.0, 4.0, -2.5, 2.5), px_per_m: int = 120, show_fov: bool = True,
             extra_points=None, path=None) -> np.ndarray:
    """Bird's eye image of the world: objects, robot, trail, camera field of view.

    extent: (xmin, xmax, ymin, ymax) in meters. World +x points right, +y up.
    extra_points: list of (x, y, bgr, label) to mark estimates (e.g. detections).
    path: list of (x, y) to draw as a planned path.
    """
    xmin, xmax, ymin, ymax = extent
    W, H = int((xmax - xmin) * px_per_m), int((ymax - ymin) * px_per_m)
    img = np.full((H, W, 3), 245, np.uint8)

    def to_px(x, y):
        return int((x - xmin) * px_per_m), int((ymax - y) * px_per_m)

    for gx in np.arange(math.ceil(xmin), xmax + 1e-9, 0.5):
        cv2.line(img, to_px(gx, ymin), to_px(gx, ymax), (225, 225, 225) if gx % 1 else (200, 200, 200), 1)
    for gy in np.arange(math.ceil(ymin), ymax + 1e-9, 0.5):
        cv2.line(img, to_px(xmin, gy), to_px(xmax, gy), (225, 225, 225) if gy % 1 else (200, 200, 200), 1)
    if world.floor == "conveyor":
        y0, y1 = world.conveyor_y
        cv2.rectangle(img, to_px(xmin, y1), to_px(xmax, y0), (90, 90, 90), -1)
    cv2.arrowedLine(img, to_px(0, 0), to_px(0.5, 0), (40, 40, 200), 2, tipLength=0.2)
    cv2.arrowedLine(img, to_px(0, 0), to_px(0, 0.5), (40, 160, 40), 2, tipLength=0.2)

    for o in world.objects:
        if o.kind == "box":
            poly = np.array([to_px(*p[:2]) for p in box_corners(o)[:4]], np.int32)
            cv2.fillConvexPoly(img, poly, COLORS_BGR.get(o.color, (128, 128, 128)))
            cv2.polylines(img, [poly], True, (40, 40, 40), 1)
        else:
            c = marker_corners(o, o.size[0] * 1.4)
            cv2.line(img, to_px(*c[0][:2]), to_px(*c[1][:2]), (20, 20, 20), 4)
            n = (o.x + 0.15 * math.cos(o.yaw), o.y + 0.15 * math.sin(o.yaw))
            cv2.arrowedLine(img, to_px(o.x, o.y), to_px(*n), (20, 20, 20), 1, tipLength=0.3)
            cv2.putText(img, f"id {o.marker_id}", (to_px(o.x, o.y)[0] + 6, to_px(o.x, o.y)[1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1)

    if path is not None and len(path) > 1:
        cv2.polylines(img, [np.array([to_px(*p) for p in path], np.int32)], False, (200, 120, 0), 2)
    r = world.robot
    if len(r.trail) > 1:
        cv2.polylines(img, [np.array([to_px(*p) for p in r.trail[::2]], np.int32)], False, (170, 60, 170), 2)

    cam = world.camera
    if show_fov:
        R_wl, t_wl = camera_pose_world(world)
        half = math.atan2(cam.width / 2, cam.fx)
        fwd = math.atan2(R_wl[1, 0], R_wl[0, 0])
        rng = 2.5
        p0 = to_px(t_wl[0], t_wl[1])
        for a in (fwd - half, fwd + half):
            cv2.line(img, p0, to_px(t_wl[0] + rng * math.cos(a), t_wl[1] + rng * math.sin(a)), (0, 170, 255), 1)

    tri = np.array([[0.18, 0], [-0.12, 0.11], [-0.12, -0.11]])
    c, s = math.cos(r.yaw), math.sin(r.yaw)
    pts = tri @ np.array([[c, s], [-s, c]]) + [r.x, r.y]
    cv2.fillConvexPoly(img, np.array([to_px(*p) for p in pts], np.int32), (60, 60, 60))

    for item in extra_points or []:
        x, y, color = item[:3]
        cv2.drawMarker(img, to_px(x, y), color, cv2.MARKER_CROSS, 16, 2)
        if len(item) > 3 and item[3]:
            cv2.putText(img, str(item[3]), (to_px(x, y)[0] + 8, to_px(x, y)[1] + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    cv2.putText(img, f"t = {world.time:5.1f} s", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (60, 60, 60), 1)
    return img
