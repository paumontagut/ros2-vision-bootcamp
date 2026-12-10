"""Project 07 without ROS: ceiling image -> occupancy grid -> A* -> smoothing -> pure pursuit.

Runs the whole project on sim_core (the same world the ROS launch uses), prints the
metrics and writes every figure to img/. Deterministic, run it from any folder:

    PYTHONNOUSERSITE=1 python3 projects/07_navegacion_rejilla/solve_offline.py
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SRC = ROOT / "pipeline_ws" / "src"
PKG = SRC / "projects" / "bootcamp_p07_navigation"
for p in (SRC / "bootcamp_sim", SRC / "bootcamp_pipeline", PKG):
    sys.path.insert(0, str(p))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from bootcamp_pipeline.algo import astar as astar_reference  # noqa: E402  (same as snippets/algo_utils.astar)
from bootcamp_pipeline.vision import plane_homography  # noqa: E402
from bootcamp_sim.sim_core import (Camera, Robot, World, box_corners, project, render,  # noqa: E402
                                   top_view, world_from_dict, world_to_optical)

from bootcamp_p07_navigation.logic import (FREE, GridNavigator, ImageSpec, NavConfig,  # noqa: E402
                                           PurePursuit, build_map, distance_to_box,
                                           draw_navigation, grid_astar, inflate,
                                           nearest_free, nearest_reachable, path_length_cells,
                                           shortcut_path)

IMG = HERE / "img"
WORLD_FILE = PKG / "worlds" / "maze.yaml"
IMAGE_SPEC = ImageSpec(extent=(-0.5, 4.5, -2.5, 2.5), px_per_m=120.0)   # same as sim_world top_view
CFG = NavConfig()
DT = 0.025            # physics step (s)
CONTROL_EVERY = 2     # control at 20 Hz
MAP_EVERY = 8         # ceiling image and map at 5 Hz (like /sim/top_view)
T_MAX = 120.0
EXTENT = IMAGE_SPEC.extent


def load_world() -> World:
    with open(WORLD_FILE) as f:
        return world_from_dict(yaml.safe_load(f))


def rgb(bgr: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def save(fig, name: str, max_kb: int = 400):
    """Save a figure, lowering the dpi until the PNG is under max_kb."""
    path = IMG / name
    for dpi in (110, 95, 80, 70):
        fig.savefig(path, dpi=dpi, bbox_inches="tight")
        if path.stat().st_size <= max_kb * 1024:
            break
    plt.close(fig)
    print(f"  saved img/{name} ({path.stat().st_size // 1024} KB)")


def map_axes(ax, title: str):
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x odom (m)")
    ax.set_ylabel("y odom (m)")
    ax.set_xlim(EXTENT[0], EXTENT[1])
    ax.set_ylim(EXTENT[2], EXTENT[3])


def show_grid(ax, grid, inflated=None):
    """Grid on metric axes: free white, inflated band orange, occupied dark gray."""
    img = np.full(grid.shape + (3,), 255, np.uint8)
    if inflated is not None:
        img[inflated != FREE] = (255, 200, 150)
    img[grid != FREE] = (70, 70, 70)
    ax.imshow(img, origin="lower", extent=EXTENT, interpolation="nearest")


def cells_xy(spec, cells) -> np.ndarray:
    return np.array([spec.cell_to_world(r, c) for r, c in cells])


def obstacles(world: World):
    return [o for o in world.objects if o.kind == "box"]


def clearance(world: World, x: float, y: float) -> float:
    """Ground truth distance from the robot center to the nearest box surface (m)."""
    return min(distance_to_box(x, y, o.x, o.y, o.yaw, o.size[0], o.size[1]) for o in obstacles(world))


# ----------------------------------------------------------------- step 0: the ceiling camera


def fig_ceiling_camera():
    """A real ceiling camera is a pinhole: rectify it to the floor with a homography."""
    world = load_world()
    world.robot = Robot(x=2.0, y=0.0, yaw=0.0)        # camera "on the ceiling" above (2, 0)
    world.camera = Camera(width=600, height=600, fx=520.0, fy=520.0, mount_x=0.0, mount_z=5.0,
                          pitch=math.pi / 2)
    world.floor = "plain"
    pinhole, _ = render(world)
    xmin, xmax, ymin, ymax = EXTENT
    floor_pts = np.array([[xmin, ymin, 0], [xmax, ymin, 0], [xmax, ymax, 0], [xmin, ymax, 0]], float)
    pix = project(world, world_to_optical(world, floor_pts))
    dst = np.array([IMAGE_SPEC.world_to_px(x, y) for x, y, _ in floor_pts])
    H = plane_homography(pix, dst)                     # image pixels -> top view pixels (floor plane)
    size = (int((xmax - xmin) * IMAGE_SPEC.px_per_m), int((ymax - ymin) * IMAGE_SPEC.px_per_m))
    rectified = cv2.warpPerspective(pinhole, H, size)
    for o in obstacles(world):                         # true footprints (z = 0) in red
        poly = np.array([IMAGE_SPEC.world_to_px(*p[:2]) for p in box_corners(o)[:4]], np.int32)
        cv2.polylines(rectified, [poly], True, (0, 0, 230), 2)
    shift = []
    for o in obstacles(world):                         # parallax of the box top at its far corner
        top = box_corners(o)[4:]
        uv = project(world, world_to_optical(world, top))
        on_floor = cv2.perspectiveTransform(uv.reshape(-1, 1, 2).astype(np.float32), H).reshape(-1, 2)
        true_px = np.array([IMAGE_SPEC.world_to_px(*p[:2]) for p in top])
        shift.append(np.max(np.linalg.norm(on_floor - true_px, axis=1)) / IMAGE_SPEC.px_per_m)
    world2 = load_world()
    ortho = top_view(world2, extent=EXTENT)

    fig, axes = plt.subplots(1, 3, figsize=(15, 5.3))
    axes[0].imshow(rgb(pinhole))
    axes[0].set_title("a) Cámara de techo pinhole a 5 m (imagen cruda)", fontsize=10)
    axes[0].set_xlabel("u (px)")
    axes[0].set_ylabel("v (px)")
    axes[1].imshow(rgb(rectified), extent=EXTENT)
    map_axes(axes[1], f"b) Rectificada al suelo con homografía\nrojo = huella real, error por altura hasta {max(shift) * 100:.0f} cm")
    axes[2].imshow(rgb(ortho), extent=EXTENT)
    map_axes(axes[2], "c) /sim/top_view: vista ortográfica\n(la que usa el mapa, robot dibujado como triángulo)")
    fig.suptitle("Paso 0 · De dónde sale la imagen cenital", fontsize=12)
    fig.tight_layout()
    save(fig, "01_camara_techo.png")
    return max(shift)


# ----------------------------------------------------------------- step 1: image -> grid


def fig_map(world: World):
    img = top_view(world, extent=EXTENT)
    r = world.robot
    m = build_map(img, IMAGE_SPEC, CFG.resolution, (r.x, r.y))
    inflated = inflate(m.grid, CFG.inflation, CFG.resolution)
    spec = m.spec
    fig, axes = plt.subplots(1, 4, figsize=(20, 5.4))
    axes[0].imshow(rgb(img), extent=EXTENT)
    map_axes(axes[0], "1) Imagen cenital (top view)")
    shown = cv2.cvtColor(m.mask, cv2.COLOR_GRAY2BGR)
    u, v = IMAGE_SPEC.world_to_px(r.x, r.y)
    cv2.circle(shown, (int(u), int(v)), int(0.24 * IMAGE_SPEC.px_per_m), (0, 0, 255), 2)
    axes[1].imshow(rgb(shown), extent=EXTENT)
    map_axes(axes[1], "2) Máscara: gris oscuro + caja verde\n(círculo rojo: robot borrado)")
    show_grid(axes[2], m.grid)
    rc = spec.world_to_cell(r.x, r.y)
    cx, cy = spec.cell_to_world(*rc)
    axes[2].plot(cx, cy, "o", color="tab:purple", ms=6)
    axes[2].annotate(f"robot ({r.x:.2f}, {r.y:.2f}) m\n-> celda (fila {rc[0]}, col {rc[1]})",
                     (cx, cy), (0.1, -1.0), fontsize=8, arrowprops=dict(arrowstyle="->"))
    map_axes(axes[2], f"3) Rejilla {spec.cols}x{spec.rows}, {spec.resolution * 100:.0f} cm/celda\n"
                      f"{100 * m.grid.mean():.1f} % ocupado")
    show_grid(axes[3], m.grid, inflated)
    map_axes(axes[3], f"4) Inflada {CFG.inflation * 100:.0f} cm (radio {CFG.robot_radius * 100:.0f} + margen "
                      f"{CFG.safety_margin * 100:.0f})\n{100 * (inflated != FREE).mean():.1f} % no transitable")
    fig.suptitle("Paso 1 · Imagen -> máscara -> rejilla de ocupación -> inflado", fontsize=12)
    fig.tight_layout()
    save(fig, "02_mascara_rejilla.png")
    print(f"map: {spec.cols}x{spec.rows} cells of {spec.resolution} m, occupied {100 * m.grid.mean():.1f} %, "
          f"inflated {100 * (inflated != FREE).mean():.1f} %, goal box at ({m.goal_xy[0]:.3f}, {m.goal_xy[1]:.3f})")
    return m, inflated


# ----------------------------------------------------------------- step 2: A* 4 vs 8


def timed(fn, repeat: int = 5):
    best = None
    times = []
    for _ in range(repeat):
        t0 = time.perf_counter()
        best = fn()
        times.append((time.perf_counter() - t0) * 1e3)
    return best, float(np.median(times))


def fig_astar(m, inflated, world: World):
    spec = m.spec
    start = nearest_free(inflated, spec.world_to_cell(world.robot.x, world.robot.y))
    goal = nearest_reachable(inflated, start, spec.world_to_cell(*m.goal_xy))
    variants = [("A* 4 vecinos", 4, 1.0), ("A* 8 vecinos", 8, 1.0), ("Dijkstra 8 vecinos", 8, 0.0)]
    results = []
    for name, conn, wgt in variants:
        res, ms = timed(lambda: grid_astar(inflated, start, goal, conn, wgt))
        results.append((name, conn, res, ms))
    ref, ref_ms = timed(lambda: astar_reference(inflated.tolist(), start, goal))
    print(f"astar from snippets (4 neighbors): {len(ref) - 1} steps = {(len(ref) - 1) * spec.resolution:.2f} m, "
          f"{ref_ms:.1f} ms (same length as ours: {len(ref) - 1 == round(results[0][2].cost)})")
    rows = []
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.8))
    for ax, (name, conn, res, ms) in zip(axes, results):
        show_grid(ax, m.grid, inflated)
        closed = cells_xy(spec, res.closed)
        ax.scatter(closed[:, 0], closed[:, 1], s=2, c="tab:cyan", alpha=0.35, marker="s", label="nodos expandidos")
        p = cells_xy(spec, res.path)
        ax.plot(p[:, 0], p[:, 1], "-", color="tab:blue", lw=2, label="camino")
        ax.plot(*p[0], "o", color="tab:purple", ms=8, label="inicio")
        ax.plot(*p[-1], "*", color="tab:green", ms=14, label="objetivo")
        length = res.cost * spec.resolution
        rows.append((name, length, res.expanded, ms, len(res.path)))
        map_axes(ax, f"{name}\n{length:.2f} m, {res.expanded} nodos expandidos, {ms:.0f} ms")
        ax.legend(loc="lower right", fontsize=7, markerscale=1.5)
        print(f"{name:20s} length {length:6.2f} m  expanded {res.expanded:5d}  time {ms:6.1f} ms  cells {len(res.path)}")
    fig.suptitle("Paso 2 · A* con 4 y 8 vecinos (diagonal sqrt(2), sin cortar esquinas) y Dijkstra", fontsize=12)
    fig.tight_layout()
    save(fig, "03_astar_4_vs_8.png")
    return results, start, goal, rows, (len(ref) - 1) * spec.resolution, ref_ms


# ----------------------------------------------------------------- step 3: smoothing


def fig_smoothing(m, inflated, results):
    spec = m.spec
    fig, axes = plt.subplots(1, 2, figsize=(13, 6))
    out = []
    for ax, idx in zip(axes, (0, 1)):
        name, _, res, _ = results[idx]
        raw = res.path
        short = shortcut_path(inflated, raw)
        t0 = time.perf_counter()
        for _ in range(5):
            shortcut_path(inflated, raw)
        ms = (time.perf_counter() - t0) / 5 * 1e3
        lr, ls = path_length_cells(raw) * spec.resolution, path_length_cells(short) * spec.resolution
        out.append((name, len(raw), lr, len(short), ls, ms))
        show_grid(ax, m.grid, inflated)
        p, q = cells_xy(spec, raw), cells_xy(spec, short)
        ax.plot(p[:, 0], p[:, 1], ".-", color="tab:blue", lw=1, ms=3, label=f"A*: {len(raw)} celdas, {lr:.2f} m")
        ax.plot(q[:, 0], q[:, 1], "o-", color="tab:red", lw=2, ms=6,
                label=f"atajos por línea de visión: {len(short)} puntos, {ls:.2f} m")
        map_axes(ax, f"{name} + simplificación")
        ax.legend(loc="lower right", fontsize=8)
        print(f"shortcut {name}: {len(raw)} cells {lr:.2f} m -> {len(short)} waypoints {ls:.2f} m ({ms:.1f} ms)")
    fig.suptitle("Paso 3 · Simplificar el camino: saltar al punto más lejano que se ve en línea recta", fontsize=12)
    fig.tight_layout()
    save(fig, "04_suavizado.png")
    return out


# ----------------------------------------------------------------- step 4: pure pursuit


def cross_track(points: np.ndarray, polyline: np.ndarray) -> np.ndarray:
    """Distance from each point to a polyline."""
    d = np.full(len(points), np.inf)
    for a, b in zip(polyline[:-1], polyline[1:]):
        ab = b - a
        t = np.clip(((points - a) @ ab) / (ab @ ab), 0, 1)
        d = np.minimum(d, np.linalg.norm(points - (a + t[:, None] * ab), axis=1))
    return d


def run_pursuit(path: np.ndarray, lookahead: float, t_max: float = 40.0):
    robot = Robot(x=path[0, 0], y=path[0, 1], yaw=0.0)
    pp = PurePursuit(lookahead=lookahead)
    pp.set_path(path)
    trail, t = [(robot.x, robot.y)], 0.0
    while t < t_max:
        v, w, done = pp.command(robot.x, robot.y, robot.yaw)
        if done:
            break
        robot.command(v, w)
        for _ in range(CONTROL_EVERY):
            robot.step(DT)
            trail.append((robot.x, robot.y))
        t += DT * CONTROL_EVERY
    return np.array(trail), t, done


def fig_pure_pursuit():
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    ax = axes[0]
    # geometry: robot at origin looking +x, path, lookahead circle, arc
    path = np.array([[0.0, 0.25], [0.6, 0.25], [1.0, 0.45], [1.6, 0.95]])
    L = 0.7
    pp = PurePursuit(lookahead=L)
    pp.set_path(path)
    pp.command(0.0, 0.0, 0.0)
    tx, ty = pp.target
    ld2 = tx * tx + ty * ty
    k = 2 * ty / ld2
    R = 1 / k
    ang = np.linspace(-math.pi / 2, -math.pi / 2 + 2 * math.asin(math.sqrt(ld2) / (2 * R)), 60)
    ax.plot(path[:, 0], path[:, 1], "-", color="tab:blue", lw=2.5, label="camino planificado")
    circ = plt.Circle((0, 0), L, fill=False, ls="--", color="gray")
    ax.add_patch(circ)
    ax.plot(R * np.cos(ang), R + R * np.sin(ang), "-", color="tab:red", lw=2, label=f"arco que sigue el robot (R = {R:.2f} m)")
    ax.plot(tx, ty, "o", color="tab:red", ms=9, label="punto de anticipación (lookahead)")
    ax.annotate("", (0.35, 0), (0, 0), arrowprops=dict(arrowstyle="->", lw=2))
    ax.plot([0, tx], [0, ty], ":", color="k")
    ax.plot(0, 0, "s", color="k", ms=10, label="robot (x adelante)")
    ax.plot([tx, tx], [0, ty], "-", color="tab:orange", lw=1.5)
    ax.text(tx + 0.03, ty / 2, "y_r", color="tab:orange", fontsize=11)
    ax.text(0.33 * L, -0.12, f"L = {L} m (radio del círculo gris)", fontsize=9)
    alpha = math.atan2(ty, tx)
    ax.text(0.15, 0.03, f"alpha = {math.degrees(alpha):.0f} grados", fontsize=9)
    ax.text(-0.35, 1.05, "curvatura k = 2 y_r / L^2\nw = v k", fontsize=11,
            bbox=dict(boxstyle="round", fc="white", ec="gray"))
    ax.set_aspect("equal")
    ax.set_xlim(-0.5, 1.7)
    ax.set_ylim(-0.8, 1.3)
    ax.set_xlabel("x base_link (m)")
    ax.set_ylabel("y base_link (m)")
    ax.set_title("Pure pursuit: perseguir un punto a distancia L sobre el camino", fontsize=10)
    ax.legend(loc="lower right", fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[1]
    lpath = np.array([[0.0, 0.0], [2.0, 0.0], [2.0, 2.0]])
    ax.plot(lpath[:, 0], lpath[:, 1], "-", color="k", lw=3, alpha=0.4, label="camino (giro de 90 grados)")
    stats = []
    for L, color in ((0.15, "tab:orange"), (0.35, "tab:blue"), (0.8, "tab:red")):
        trail, t, done = run_pursuit(lpath, L)
        err = cross_track(trail, lpath)
        stats.append((L, float(err.max()), t, done))
        ax.plot(trail[:, 0], trail[:, 1], "-", color=color, lw=2,
                label=f"L = {L} m: error máx {err.max() * 100:.0f} cm, {t:.1f} s")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Efecto de L: pequeño sigue pegado, grande recorta la esquina", fontsize=10)
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)
    fig.suptitle("Paso 4 · Seguimiento con pure pursuit", fontsize=12)
    fig.tight_layout()
    save(fig, "05_pure_pursuit.png")
    for L, e, t, done in stats:
        print(f"pure pursuit L={L:.2f} m: max cross track {e * 100:.1f} cm, time {t:.1f} s, arrived {done}")
    return stats


# ----------------------------------------------------------------- step 5: closed loop with replanning


def overlay_inflation(img: np.ndarray, nav: GridNavigator) -> np.ndarray:
    """Top view with the inflated band painted in translucent orange."""
    band = np.flipud((nav.inflated != FREE) & (nav.grid == FREE)).astype(np.uint8)
    band = cv2.resize(band, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST).astype(bool)
    out = img.copy()
    out[band] = (0.65 * out[band] + 0.35 * np.array([90, 170, 255])).astype(np.uint8)
    return out


def simulate():
    world = load_world()
    nav = GridNavigator(CFG)
    log = {"t": [], "x": [], "y": [], "yaw": [], "v": [], "clear": []}
    snapshots, frames = [], []
    frames_dir = HERE / "_frames"
    shutil.rmtree(frames_dir, ignore_errors=True)
    frames_dir.mkdir()
    k = 0
    t_wall = time.perf_counter()
    map_ms = []
    while world.time < T_MAX:
        r = world.robot
        if k % MAP_EVERY == 0:
            img = top_view(world, extent=EXTENT)
            t0 = time.perf_counter()
            m = build_map(img, IMAGE_SPEC, CFG.resolution, (r.x, r.y))
            if nav.goal_xy is None and m.goal_xy is not None:
                nav.set_goal(m.goal_xy)
            map_ms.append((time.perf_counter() - t0) * 1e3)
            if nav.update_grid(m.grid, m.spec, (r.x, r.y), world.time) or (nav.events and nav.events[-1].t == world.time):
                e = nav.events[-1]
                snapshots.append((overlay_inflation(img, nav), e, (r.x, r.y, r.yaw)))
                print(f"  t = {world.time:5.2f} s  plan ({e.reason}): {len(e.waypoints)} waypoints, "
                      f"{e.result.cost * CFG.resolution:.2f} m, {e.result.expanded} expanded, {e.result.time_ms:.0f} ms")
            if k % (MAP_EVERY * 4) == 0 or nav.state == nav.ARRIVED:   # GIF frame every 0.8 s
                frame = draw_navigation(overlay_inflation(img, nav), IMAGE_SPEC, nav.waypoints, (r.x, r.y, r.yaw),
                                        nav.goal_xy, nav.pursuit.target,
                                        f"{nav.state}  replanificaciones {nav.replans}")
                cv2.imwrite(str(frames_dir / f"{len(frames):04d}.png"), frame)
                frames.append(world.time)
        if k % CONTROL_EVERY == 0:
            v, w = nav.command(r.x, r.y, r.yaw)
            r.command(v, w)
        log["t"].append(world.time)
        log["x"].append(r.x)
        log["y"].append(r.y)
        log["yaw"].append(r.yaw)
        log["v"].append(r.v)
        log["clear"].append(clearance(world, r.x, r.y))
        if nav.state == nav.ARRIVED:
            break
        world.step(DT)
        k += 1
    for _ in range(6):                                # hold the last frame a bit in the GIF
        shutil.copy(frames_dir / f"{len(frames) - 1:04d}.png", frames_dir / f"{len(frames):04d}.png")
        frames.append(world.time)
    log = {key: np.array(val) for key, val in log.items()}
    print(f"  simulated {world.time:.1f} s in {time.perf_counter() - t_wall:.1f} s of CPU, "
          f"build_map {np.median(map_ms):.1f} ms median")
    return world, nav, log, snapshots, frames_dir, float(np.median(map_ms))


def fig_replanning(snapshots):
    chosen = [snapshots[0]] + [s for s in snapshots[1:] if s[1].reason == "blocked"]
    if len(chosen) > 3:
        chosen = [chosen[0], chosen[1], chosen[-1]]
    fig, axes = plt.subplots(1, len(chosen), figsize=(6 * len(chosen), 6.2))
    axes = np.atleast_1d(axes)
    for ax, (img, e, pose) in zip(axes, chosen):
        shown = draw_navigation(img, IMAGE_SPEC, e.waypoints, pose)
        ax.imshow(rgb(shown), extent=EXTENT)
        label = "plan inicial" if e.reason == "initial" else "replanificación (camino bloqueado)"
        map_axes(ax, f"t = {e.t:.1f} s · {label}\nA*: {e.result.cost * CFG.resolution:.2f} m, "
                     f"{e.result.expanded} nodos, {e.result.time_ms:.0f} ms")
    fig.suptitle("Paso 5 · La puerta cierra el hueco 1: el camino restante choca con la rejilla y se replanifica "
                 "(naranja = zona inflada)", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))         # leave room for the suptitle above the panel titles
    save(fig, "06_replanificacion.png")


def fig_trajectory(world, nav, log, events):
    i_min = int(np.argmin(log["clear"]))
    fig = plt.figure(figsize=(15, 6.5))
    ax = fig.add_subplot(1, 2, 1)
    show_grid(ax, nav.grid, nav.inflated)
    for e in events:
        if e.waypoints:
            wp = np.array(e.waypoints)
            ax.plot(wp[:, 0], wp[:, 1], "--", lw=1, color="tab:blue", alpha=0.6)
    sc = ax.scatter(log["x"][::4], log["y"][::4], c=log["clear"][::4], cmap="viridis", s=6, vmin=0.15, vmax=0.6)
    fig.colorbar(sc, ax=ax, fraction=0.04, label="distancia del centro al obstáculo más cercano (m)")
    ax.plot(log["x"][0], log["y"][0], "o", color="tab:purple", ms=9, label="inicio")
    ax.plot(*nav.goal_xy, "*", color="tab:green", ms=16, label="caja objetivo")
    ax.plot(log["x"][i_min], log["y"][i_min], "x", color="red", ms=12, mew=3,
            label=f"mínima distancia {log['clear'][i_min] * 100:.0f} cm (t = {log['t'][i_min]:.1f} s)")
    ax.plot([], [], "--", color="tab:blue", label="planes (inicial y replanificados)")
    map_axes(ax, f"Trayectoria real en lazo cerrado sobre el mapa final\nobjetivo en {log['t'][-1]:.1f} s, "
                 f"{nav.replans} replanificaciones")
    ax.legend(loc="lower right", fontsize=8)

    ax1 = fig.add_subplot(2, 2, 2)
    ax1.plot(log["t"], log["clear"], color="tab:blue", label="distancia al obstáculo más cercano")
    ax1.axhline(CFG.robot_radius, color="red", ls="--", label=f"radio del robot {CFG.robot_radius} m (choque)")
    ax1.axhline(CFG.inflation, color="tab:orange", ls=":", label=f"inflado {CFG.inflation:.2f} m")
    for e in events[1:]:
        ax1.axvline(e.t, color="gray", lw=0.8)
    ax1.set_ylabel("distancia (m)")
    ax1.set_title("Distancia mínima a obstáculos (verdad del simulador). Gris = replanificación", fontsize=10)
    ax1.legend(fontsize=7, loc="upper right")
    ax1.grid(alpha=0.3)
    ax2 = fig.add_subplot(2, 2, 4, sharex=ax1)
    ax2.plot(log["t"], log["v"], color="tab:green")
    ax2.set_xlabel("tiempo (s)")
    ax2.set_ylabel("v (m/s)")
    ax2.set_title("Velocidad lineal: 0 al girar en el sitio, baja al llegar", fontsize=10)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    save(fig, "07_trayectoria.png")
    return i_min


def make_gif(frames_dir: Path):
    out = IMG / "navegacion.gif"
    cmd = ["ffmpeg", "-loglevel", "error", "-y", "-framerate", "8", "-i", str(frames_dir / "%04d.png"),
           "-vf", "fps=8,scale=420:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=64[p];"
                  "[s1][p]paletteuse=dither=bayer", str(out)]
    subprocess.run(cmd, check=True)
    shutil.rmtree(frames_dir)
    print(f"  saved img/navegacion.gif ({out.stat().st_size // 1024} KB)")


def main():
    os.makedirs(IMG, exist_ok=True)
    print("== step 0: ceiling camera")
    parallax = fig_ceiling_camera()
    print(f"pinhole ceiling camera: box tops shift up to {parallax * 100:.1f} cm after floor rectification")

    print("== step 1: map")
    world = load_world()
    m, inflated = fig_map(world)

    print("== step 2: A*")
    results, start, goal, rows, ref_len, ref_ms = fig_astar(m, inflated, world)

    print("== step 3: smoothing")
    fig_smoothing(m, inflated, results)

    print("== step 4: pure pursuit")
    fig_pure_pursuit()

    print("== step 5: closed loop with replanning")
    world, nav, log, snapshots, frames_dir, map_ms = simulate()
    fig_replanning(snapshots)
    i_min = fig_trajectory(world, nav, log, nav.events)
    make_gif(frames_dir)

    goal_box = world.find("goal_box")
    travelled = float(np.sum(np.hypot(np.diff(log["x"]), np.diff(log["y"]))))
    print("== results")
    print(f"arrived: {nav.state == nav.ARRIVED}  time to goal: {log['t'][-1]:.1f} s (sim)")
    print(f"travelled: {travelled:.2f} m  initial plan: {nav.events[0].result.cost * CFG.resolution:.2f} m  "
          f"final plan: {nav.events[-1].result.cost * CFG.resolution:.2f} m  replans: {nav.replans}")
    print(f"min distance robot center -> obstacle: {log['clear'][i_min]:.3f} m at t = {log['t'][i_min]:.1f} s "
          f"(gap to the robot circle {(log['clear'][i_min] - CFG.robot_radius) * 100:.1f} cm)")
    print(f"final distance to goal box center: {math.hypot(log['x'][-1] - goal_box.x, log['y'][-1] - goal_box.y):.3f} m, "
          f"to goal box surface: {clearance(world, log['x'][-1], log['y'][-1]):.3f} m")
    print(f"mean speed while moving: {log['v'][log['v'] > 0.01].mean():.3f} m/s")


if __name__ == "__main__":
    main()
