"""Project 01 offline: pieces on a table, pixel to meters two ways, pick order. No ROS.

Runs the same logic as the ROS node (bootcamp_p01_piezas.logic) on images rendered by
the simulator core, measures errors against the simulator ground truth and writes
every figure of the README to img/. Deterministic (fixed seeds).

    python3 projects/01_piezas_en_mesa/solve_offline.py
"""

from __future__ import annotations

import copy
import math
import sys
import time
from pathlib import Path

import cv2
import matplotlib
import numpy as np
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
SRC = REPO / "pipeline_ws" / "src"
PKG = SRC / "projects" / "bootcamp_p01_piezas"
for p in (SRC / "bootcamp_sim", SRC / "bootcamp_pipeline", PKG):
    sys.path.insert(0, str(p))

from bootcamp_sim.sim_core import (R_LINK_TO_OPT, box_corners, camera_pose_world,  # noqa: E402
                                   optical_to_world, project, render, world_from_dict,
                                   world_to_optical)
from bootcamp_p01_piezas.logic import (Config, HomographyLocator, PinholeLocator,  # noqa: E402
                                       camera_center_from_marks, detect_marks, detect_pieces,
                                       draw_debug, locate, order_pieces, path_length, run_pipeline,
                                       split_touching, top_face_mask)
from bootcamp_pipeline.vision import color_mask  # noqa: E402

IMG = HERE / "img"
WORLD_FILE = PKG / "worlds" / "table_pieces.yaml"
PARAMS = yaml.safe_load((PKG / "config" / "params.yaml").read_text())["pieces_locator"]["ros__parameters"]
MARKS_WORLD = np.reshape(PARAMS["marks_world"], (4, 2))
H_PIECE = float(PARAMS["piece_height"])

# Figure style: recessive axes, text in ink colors, categorical series in fixed order
INK, INK2, SURFACE = "#0b0b0b", "#52514e", "#fcfcfb"
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]
PIECE_RGB = {"red": "#d83a3a", "green": "#3aa63a", "blue": "#2a62c8", "yellow": "#e6cf28",
             "orange": "#f08a1e", "black": "#222222"}
plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": "#b5b4ae", "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "axes.titlecolor": INK, "axes.titlesize": 12, "axes.labelsize": 10, "font.size": 10,
    "axes.grid": True, "grid.color": "#e6e5e0", "grid.linewidth": 0.8, "axes.axisbelow": True,
    "legend.frameon": False,
})


# ----------------------------------------------------------------- helpers


def load_world():
    return world_from_dict(yaml.safe_load(WORLD_FILE.read_text()))


def pieces_gt(world):
    """Ground truth pieces (the 4 cm boxes, not the flat marks)."""
    return [o for o in world.objects if o.kind == "box" and o.size[2] > 0.01]


def optical_pose_in_base(world):
    """(R, t) of camera_optical_frame in base_link. The robot is at the world origin."""
    R_wl, t_wl = camera_pose_world(world)
    return R_wl @ R_LINK_TO_OPT.T, t_wl


def match_errors(pieces, gt):
    """xy error in mm of each located piece against the nearest ground truth piece."""
    out = []
    for p in pieces:
        o = min(gt, key=lambda o: math.hypot(o.x - p.xy[0], o.y - p.xy[1]))
        out.append(1000.0 * math.hypot(o.x - p.xy[0], o.y - p.xy[1]))
    return np.array(out)


def table_axes(ax, title=""):
    """Top view axes with the same orientation as the camera image: +x up, +y to the left."""
    ax.set_xlim(0.62, -0.62)
    ax.set_ylim(-0.06, 0.86)
    ax.set_aspect("equal")
    ax.set_xlabel("y en base_link (m), positivo a la izquierda")
    ax.set_ylabel("x en base_link (m), hacia delante")
    if title:
        ax.set_title(title)


def draw_route(ax, start, pts, cols, order=None):
    """Route from start through the pieces, numbered circles filled with the piece color."""
    order = range(len(pts)) if order is None else order
    route = np.array([start] + [pts[i] for i in order])
    ax.plot(route[:, 1], route[:, 0], "-", color=INK, lw=1.6, zorder=4)
    for k, i in enumerate(order, start=1):
        ax.plot(pts[i][1], pts[i][0], "o", ms=15, mfc=PIECE_RGB[cols[i]], mec=INK, mew=1.0, zorder=5)
        ax.annotate(str(k), (pts[i][1], pts[i][0]), ha="center", va="center", fontsize=8, zorder=6,
                    color=INK if cols[i] in ("yellow", "orange") else "white", fontweight="bold")


def draw_table(ax, world, alpha=0.9, marks=True, nadir=True):
    """Pieces (true pose), reference marks, robot base and camera nadir on a top view axis."""
    for o in world.objects:
        if o.kind != "box":
            continue
        if o.size[2] < 0.01 and not marks:
            continue
        c = box_corners(o)[:4, :2]
        ax.add_patch(Polygon(np.column_stack([c[:, 1], c[:, 0]]), closed=True,
                             fc=PIECE_RGB.get(o.color, "#888"), ec="#333", lw=0.6, alpha=alpha, zorder=2))
    ax.plot([0.03, -0.03, 0.0, 0.03], [-0.03, -0.03, 0.04, -0.03], color=INK, lw=1.2, zorder=3)
    ax.annotate("base_link", (0.0, 0.0), xytext=(0.0, -0.05), ha="center", fontsize=8, color=INK2)
    if not nadir:
        return
    ax.plot([0.0], [0.40], marker="x", color=INK2, ms=7, zorder=3)
    ax.annotate("nadir cámara", (0.0, 0.40), xytext=(0.03, 0.405), ha="right", fontsize=8, color=INK2)


def save(fig, name):
    path = IMG / name
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)
    print(f"  wrote img/{name} ({path.stat().st_size // 1024} KB)")


def bgr2rgb(img):
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


# ----------------------------------------------------------------- steps


def fig_detection(img):
    """Step 1: masks, splitting touching pieces, top face refinement."""
    colors = PARAMS["colors"]
    all_mask = np.zeros(img.shape[:2], np.uint8)
    for c in colors:
        all_mask |= color_mask(img, c)

    # the two blue pieces that touch: one blob before splitting
    blue = color_mask(img, "blue")
    n, lab, stats, _ = cv2.connectedComponentsWithStats(blue)
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    blob = (lab == k).astype(np.uint8) * 255
    x, y, w, h = stats[k, :4]
    pad = 10
    crop = (slice(y - pad, y + h + pad), slice(x - pad, x + w + pad))
    dist = cv2.distanceTransform(blob, cv2.DIST_L2, 5)
    parts = split_touching(blob)
    split_rgb = np.full(blob.shape + (3,), 245, np.uint8)
    for i, part in enumerate(parts):
        split_rgb[part > 0] = [(42, 120, 214), (235, 104, 52)][i % 2]

    # top face refinement on one red piece far from the camera axis
    pieces = detect_pieces(img, colors, PARAMS["min_area"])
    red = max((p for p in pieces if p.color == "red"), key=lambda p: math.hypot(p.u - 320, p.v - 240))
    rx, ry, rw, rh = cv2.boundingRect(red.contour)
    rcrop = (slice(ry - 8, ry + rh + 8), slice(rx - 8, rx + rw + 8))
    whole = np.zeros(img.shape[:2], np.uint8)
    cv2.drawContours(whole, [red.contour], -1, 255, -1)
    top = top_face_mask(img, whole)

    fig, axs = plt.subplots(1, 4, figsize=(15, 4.0))
    axs[0].imshow(bgr2rgb(img))
    axs[0].set_title("Imagen de la cámara cenital")
    axs[1].imshow(all_mask, cmap="gray")
    axs[1].set_title("Máscara HSV de los 5 colores")
    axs[2].imshow(dist[crop], cmap="magma")
    axs[2].contour((dist[crop] >= 0.7 * dist.max()).astype(float), levels=[0.5], colors="white", linewidths=1.5)
    axs[2].set_title("Dos azules juntas: distancia al fondo\n(blanco: los 2 picos)")
    axs[3].imshow(bgr2rgb(img)[rcrop])
    tc, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    t = tc[0][:, 0, :] - [rx - 8, ry - 8]
    w_c = red.contour[:, 0, :] - [rx - 8, ry - 8]
    axs[3].plot(*np.vstack([w_c, w_c[:1]]).T, color="white", lw=1.5, label="blob entero")
    axs[3].plot(*np.vstack([t, t[:1]]).T, color="#111", lw=1.5, ls="--", label="cara superior")
    axs[3].plot(red.blob_u - rx + 8, red.blob_v - ry + 8, "o", color="white", mec="#111", ms=8)
    axs[3].plot(red.u - rx + 8, red.v - ry + 8, "s", color="#111", ms=7)
    axs[3].set_title("Cara superior (más clara)\ncírculo: blob, cuadrado: cara superior")
    axs[3].legend(loc="lower left", fontsize=8, labelcolor="white")
    for a in axs:
        a.set_xticks([])
        a.set_yticks([])
        a.grid(False)
    save(fig, "01_deteccion.png")

    fig, ax = plt.subplots(1, 2, figsize=(8, 3.6))
    ax[0].imshow(bgr2rgb(img)[crop])
    ax[0].set_title("Recorte: un solo blob azul")
    ax[1].imshow(split_rgb[crop])
    ax[1].set_title(f"Separado en {len(parts)} piezas")
    for a in ax:
        a.set_xticks([])
        a.set_yticks([])
        a.grid(False)
    save(fig, "02_separar_juntas.png")
    return len(parts)


def fig_homography(img, marks):
    """Step 2: reference marks and the rectified (metric) top view."""
    H = HomographyLocator(marks, MARKS_WORLD).H
    # metric image: 500 px per meter, u_img = (0.6 - y) * s, v_img = (0.85 - x) * s
    s = 500.0
    A = np.array([[0, -s, 0.6 * s], [-s, 0, 0.85 * s], [0, 0, 1.0]])
    rect = cv2.warpPerspective(img, A @ H, (int(1.2 * s), int(0.9 * s)))

    fig, axs = plt.subplots(1, 2, figsize=(13, 5.0))
    axs[0].imshow(bgr2rgb(img))
    names = ["TL", "TR", "BR", "BL"]
    for (u, v), (wx, wy), nm in zip(marks, MARKS_WORLD, names):
        axs[0].plot(u, v, "+", color="#e0218a", ms=16, mew=2)
        axs[0].annotate(f"{nm}  ({wx:.2f}, {wy:.2f}) m", (u, v), xytext=(u + (-12 if u > 320 else 12), v + 22),
                        ha="right" if u > 320 else "left", fontsize=9, color=INK,
                        bbox=dict(fc="white", ec="none", alpha=0.8, pad=1.5))
    axs[0].set_title("4 marcas de referencia: píxel ↔ metros en base_link")
    axs[0].set_xlabel("u (px)")
    axs[0].set_ylabel("v (px)")
    axs[0].grid(False)
    axs[1].imshow(bgr2rgb(rect), extent=[0.6, -0.6, -0.05, 0.85])
    axs[1].set_xlim(0.6, -0.6)
    axs[1].set_title("Imagen rectificada con la homografía (escala métrica)")
    axs[1].set_xlabel("y en base_link (m)")
    axs[1].set_ylabel("x en base_link (m)")
    save(fig, "03_homografia.png")


def evaluate_all(img, world, locs):
    """Error table: method x (blob or top face) x (no correction, correction)."""
    gt = pieces_gt(world)
    rows = []
    for name, loc in locs.items():
        for use_blob, point in ((False, "cara superior"), (True, "blob entero")):
            for h, corr in ((0.0, "no"), (H_PIECE, "sí")):
                ps = [p for p in detect_pieces(img, PARAMS["colors"], PARAMS["min_area"]) if not p.partial]
                locate(ps, loc, h, use_blob=use_blob)
                e = match_errors(ps, gt)
                rows.append(dict(method=name, point=point, corr=corr, mean=e.mean(), max=e.max(), n=len(e)))
    return rows


def fig_parallax(img, world, loc):
    """Step 3: parallax. Arrows from truth to the uncorrected estimate, error vs distance to nadir."""
    gt = pieces_gt(world)
    ps = [p for p in detect_pieces(img, PARAMS["colors"], PARAMS["min_area"]) if not p.partial]
    raw = [loc.to_base(p.u, p.v, 0.0) for p in ps]
    fixed = [loc.to_base(p.u, p.v, H_PIECE) for p in ps]
    nadir = np.array([0.40, 0.0])
    Hc = 1.0

    fig, axs = plt.subplots(1, 2, figsize=(13, 5.2), gridspec_kw=dict(width_ratios=[1.25, 1]))
    ax = axs[0]
    table_axes(ax, "Paralaje: la cara superior se ve desplazada hacia fuera")
    draw_table(ax, world, alpha=0.55, marks=False)
    gain = 5.0
    for p, r in zip(ps, raw):
        o = min(gt, key=lambda o: math.hypot(o.x - r[0], o.y - r[1]))
        ax.annotate("", xy=(o.y + gain * (r[1] - o.y), o.x + gain * (r[0] - o.x)), xytext=(o.y, o.x),
                    arrowprops=dict(arrowstyle="->", color=INK, lw=1.4))
    ax.plot([], [], color=INK, lw=1.4, label="error sin corrección (×5)")
    ax.legend(loc="upper right", fontsize=9)

    ax = axs[1]
    d_true, e_raw, e_fix = [], [], []
    for r, f in zip(raw, fixed):
        o = min(gt, key=lambda o: math.hypot(o.x - r[0], o.y - r[1]))
        d_true.append(math.hypot(o.x - nadir[0], o.y - nadir[1]))
        e_raw.append(1000 * math.hypot(o.x - r[0], o.y - r[1]))
        e_fix.append(1000 * math.hypot(o.x - f[0], o.y - f[1]))
    d = np.linspace(0, 0.5, 50)
    ax.plot(d, 1000 * d * H_PIECE / (Hc - H_PIECE), color=INK2, lw=1.5, ls="--",
            label="teoría: d · h / (H − h)")
    ax.plot(d_true, e_raw, "o", color=SERIES[1], ms=8, label="sin corrección (plano z = 0)")
    ax.plot(d_true, e_fix, "s", color=SERIES[0], ms=8, label="con corrección (plano z = 4 cm)")
    ax.set_xlabel("distancia horizontal de la pieza al nadir de la cámara (m)")
    ax.set_ylabel("error de posición (mm)")
    ax.set_title("Error frente a distancia al eje (pinhole, H = 1 m, h = 4 cm)")
    ax.set_xlim(0, 0.5)
    ax.set_ylim(0, 25)
    ax.legend(loc="upper left", fontsize=9)
    save(fig, "04_paralaje.png")


def fig_errors(rows):
    """Bar chart of mean and max error per configuration."""
    labels = [f"{r['method']}\n{r['point']}\ncorr. {r['corr']}" for r in rows]
    x = np.arange(len(rows))
    fig, ax = plt.subplots(figsize=(13, 4.6))
    ax.bar(x - 0.2, [r["mean"] for r in rows], 0.38, color=SERIES[0], label="error medio")
    ax.bar(x + 0.2, [r["max"] for r in rows], 0.38, color=SERIES[1], label="error máximo")
    for i, r in enumerate(rows):
        ax.annotate(f"{r['mean']:.1f}", (i - 0.2, r["mean"]), xytext=(0, 2), textcoords="offset points",
                    ha="center", fontsize=8, color=INK)
        ax.annotate(f"{r['max']:.1f}", (i + 0.2, r["max"]), xytext=(0, 2), textcoords="offset points",
                    ha="center", fontsize=8, color=INK)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylabel("error de posición xy (mm)")
    ax.set_title("Error contra la verdad del simulador (10 piezas, sin ruido)")
    ax.legend(loc="upper right")
    ax.grid(axis="x", visible=False)
    save(fig, "05_errores.png")


def project_ground(world, xy):
    """Exact pixel of floor points (N, 2) for the current camera."""
    pts = np.column_stack([np.asarray(xy, float), np.zeros(len(xy))])
    return project(world, world_to_optical(world, pts))


def marks_spread_experiment(world, seed=0, trials=400, sigma_px=0.5):
    """Homography error vs size of the reference square, with sigma_px noise on the marks."""
    rng = np.random.default_rng(seed)
    gt = pieces_gt(world)
    targets = np.array([[o.x, o.y] for o in gt if abs(o.y) < 0.55])
    target_px = project_ground(world, targets)
    sides = [0.05, 0.10, 0.20, 0.40, 0.70]
    out = []
    for side in sides:
        h = side / 2
        ref = np.array([[0.4 + h, h], [0.4 + h, -h], [0.4 - h, -h], [0.4 - h, h]])
        ref_px = project_ground(world, ref)
        errs = []
        for _ in range(trials):
            H = HomographyLocator(ref_px + rng.normal(0, sigma_px, ref_px.shape), ref).H
            est = cv2.perspectiveTransform(target_px.reshape(-1, 1, 2), H)[:, 0, :]
            errs.append(1000 * np.linalg.norm(est - targets, axis=1))
        errs = np.concatenate(errs)
        out.append((side, errs.mean(), np.percentile(errs, 95)))
    return out


def stale_calibration_experiment(world, img_ok):
    """Each method fails when its calibration no longer matches reality.

    A: the TF (URDF) says the camera is 1 cm higher than it really is.
    B: the camera got bumped 0.5 degrees after calibrating (pitch error).
    Homography 'cached' = computed once at start, 'per frame' = recomputed from the marks.
    """
    gt = pieces_gt(world)
    K = world.camera.K
    marks_ok = detect_marks(img_ok)
    H_cached = HomographyLocator(marks_ok, MARKS_WORLD, camera_center_from_marks(marks_ok, MARKS_WORLD, K))
    R_ok, t_ok = optical_pose_in_base(world)

    def err(img, loc):
        ps = [p for p in detect_pieces(img, PARAMS["colors"], PARAMS["min_area"]) if not p.partial]
        locate(ps, loc, H_PIECE)
        e = match_errors(ps, gt)
        return e.mean(), e.max()

    rows = []
    # A: wrong TF height, the real camera is fine
    rows.append(("TF con la altura mal (+1 cm)", "pinhole", err(img_ok, PinholeLocator(K, R_ok, t_ok + [0, 0, 0.01]))))
    rows.append(("TF con la altura mal (+1 cm)", "homografía", err(img_ok, H_cached)))
    # B: the real camera moved, TF and cached homography still describe the old pose
    bumped = copy.deepcopy(world)
    bumped.camera.pitch += math.radians(0.5)
    img_b, _ = render(bumped)
    marks_b = detect_marks(img_b)
    H_new = HomographyLocator(marks_b, MARKS_WORLD, camera_center_from_marks(marks_b, MARKS_WORLD, K))
    rows.append(("cámara movida 0,5° (golpe)", "pinhole", err(img_b, PinholeLocator(K, R_ok, t_ok))))
    rows.append(("cámara movida 0,5° (golpe)", "homografía guardada", err(img_b, H_cached)))
    rows.append(("cámara movida 0,5° (golpe)", "homografía por frame", err(img_b, H_new)))
    # C: pixel noise in the image (sensor noise std 8 on 0-255)
    img_n, _ = render(world, noise=8.0, seed=1)
    marks_n = detect_marks(img_n)
    H_n = HomographyLocator(marks_n, MARKS_WORLD, camera_center_from_marks(marks_n, MARKS_WORLD, K))
    rows.append(("ruido de imagen (σ = 8)", "pinhole", err(img_n, PinholeLocator(K, R_ok, t_ok))))
    rows.append(("ruido de imagen (σ = 8)", "homografía por frame", err(img_n, H_n)))
    return rows


def fig_robustness(spread, stale):
    fig, axs = plt.subplots(1, 2, figsize=(14, 6.2), gridspec_kw=dict(width_ratios=[1, 1.35]))
    ax = axs[0]
    sides = [s[0] for s in spread]
    ax.plot(sides, [s[1] for s in spread], "-o", color=SERIES[0], lw=2, ms=8, label="error medio")
    ax.plot(sides, [s[2] for s in spread], "-s", color=SERIES[1], lw=2, ms=8, label="percentil 95")
    ax.annotate("las 4 esquinas de\nun ArUco de 10 cm", (0.10, spread[1][2]), xytext=(0.22, spread[1][2] * 0.95),
                fontsize=9, color=INK, arrowprops=dict(arrowstyle="->", color=INK2))
    ax.annotate("marcas en las esquinas\nde la mesa (70 cm)", (0.70, spread[-1][2]),
                xytext=(0.42, spread[1][2] * 0.5), fontsize=9, color=INK,
                arrowprops=dict(arrowstyle="->", color=INK2))
    ax.set_yscale("log")
    ax.set_xlabel("lado del cuadrado de referencia (m)")
    ax.set_ylabel("error en las piezas (mm, escala log)")
    ax.set_title("Homografía: ruido de 0,5 px en las marcas")
    ax.legend(loc="upper right")

    ax = axs[1]
    labels = [f"{m}\n{s}" for s, m, _ in stale]
    y = np.arange(len(stale))[::-1]
    ax.barh(y + 0.2, [e[0] for _, _, e in stale], 0.38, color=SERIES[0], label="error medio")
    ax.barh(y - 0.2, [e[1] for _, _, e in stale], 0.38, color=SERIES[1], label="error máximo")
    for yi, (_, _, e) in zip(y, stale):
        ax.annotate(f"{e[0]:.1f}", (e[0], yi + 0.2), xytext=(3, 0), textcoords="offset points",
                    va="center", fontsize=8, color=INK)
        ax.annotate(f"{e[1]:.1f}", (e[1], yi - 0.2), xytext=(3, 0), textcoords="offset points",
                    va="center", fontsize=8, color=INK)
    ax.set_yticks(y)
    ax.set_yticklabels(labels, fontsize=9)
    ax.tick_params(axis="y", length=0)
    ax.set_xlabel("error de posición xy (mm), con corrección de altura")
    ax.set_title("Cuando la calibración ya no describe la realidad")
    ax.legend(loc="lower right")
    ax.grid(axis="y", visible=False)
    save(fig, "06_robustez.png")


def fig_order(world, located):
    """Routes of the 4 criteria on the top view, with the total distance."""
    pts = [p.xy for p in located]
    cols = [p.color for p in located]
    start = tuple(PARAMS["start"])
    crit = [("nearest", "Más cercana primero"), ("greedy", "Ruta voraz (vecino más cercano)"),
            ("color", "Prioridad por color (rojo, verde, azul...)"), ("greedy_2opt", "Voraz + mejora 2-opt")]
    lengths = {}
    fig, axs = plt.subplots(2, 2, figsize=(12, 10.5))
    for ax, (c, title) in zip(axs.ravel(), crit):
        order = order_pieces(pts, cols, c, start, PARAMS["color_priority"])
        L = path_length(pts, order, start)
        lengths[c] = (order, L)
        table_axes(ax, f"{title}\ndistancia total {L:.2f} m")
        draw_table(ax, world, alpha=0.35, marks=False, nadir=False)
        draw_route(ax, start, pts, cols, order)
    save(fig, "07_orden_recogida.png")
    return lengths


def fig_hero(img, result, world):
    dbg = draw_debug(img, result, None, "homografia + correccion de altura")
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.4), gridspec_kw=dict(width_ratios=[1.33, 1]))
    axs[0].imshow(bgr2rgb(dbg))
    axs[0].set_title("Imagen de debug: orden de recogida y posición en cm (base_link)")
    axs[0].set_xticks([])
    axs[0].set_yticks([])
    axs[0].grid(False)
    ax = axs[1]
    table_axes(ax, f"Vista cenital: ruta voraz, {result.length:.2f} m")
    draw_table(ax, world, alpha=0.35, nadir=False)
    draw_route(ax, PARAMS["start"], [p.xy for p in result.pieces], [p.color for p in result.pieces])
    for p in result.partial:
        ax.plot(p.xy[1], p.xy[0], "x", color=INK2, ms=9)
        ax.annotate("parcial,\nno se recoge", (p.xy[1], p.xy[0]), xytext=(p.xy[1] - 0.03, p.xy[0] + 0.05),
                    fontsize=8, color=INK2)
    save(fig, "00_resultado.png")
    cv2.imwrite(str(IMG / "debug_offline.png"), dbg)
    print("  wrote img/debug_offline.png")


# ----------------------------------------------------------------- main


def main():
    IMG.mkdir(exist_ok=True)
    world = load_world()
    img, _ = render(world)
    K = world.camera.K
    R, t = optical_pose_in_base(world)

    # sanity: our optical pose agrees with the simulator conversion
    assert np.allclose(R @ [0.1, 0.2, 1.0] + t, optical_to_world(world, np.array([[0.1, 0.2, 1.0]]))[0])

    print("Step 1: detection")
    n_split = fig_detection(img)
    found = detect_pieces(img, PARAMS["colors"], PARAMS["min_area"])
    n_partial = sum(p.partial for p in found)
    print(f"  {len(found)} blobs after splitting, {n_partial} partial, blue pair split in {n_split}")

    print("Step 2: homography from the 4 marks")
    marks = detect_marks(img)
    C = camera_center_from_marks(marks, MARKS_WORLD, K)
    print(f"  marks px: {np.round(marks, 1).tolist()}")
    print(f"  camera center from solvePnP: {np.round(C, 4).tolist()} (truth [0.4, 0.0, 1.0])")
    fig_homography(img, marks)
    locs = {"homografía": HomographyLocator(marks, MARKS_WORLD, C), "pinhole": PinholeLocator(K, R, t)}

    print("Step 3: errors against ground truth (mm)")
    rows = evaluate_all(img, world, locs)
    print("  | Método | Punto medido | Corrección de altura | Error medio (mm) | Error máximo (mm) |")
    for r in rows:
        print(f"  | {r['method']} | {r['point']} | {r['corr']} | {r['mean']:.2f} | {r['max']:.2f} |")
    fig_parallax(img, world, locs["pinhole"])
    fig_errors(rows)

    print("Step 4: robustness")
    spread = marks_spread_experiment(world)
    for side, mean, p95 in spread:
        print(f"  reference square {side:.2f} m: mean {mean:.2f} mm, p95 {p95:.2f} mm")
    stale = stale_calibration_experiment(world, img)
    for s, m, (mean, mx) in stale:
        print(f"  {s} | {m}: mean {mean:.2f} mm, max {mx:.2f} mm")
    fig_robustness(spread, stale)

    print("Step 5: pick order")
    cfg = Config(colors=tuple(PARAMS["colors"]), min_area=PARAMS["min_area"], piece_height=H_PIECE,
                 order="greedy", color_priority=tuple(PARAMS["color_priority"]), start=tuple(PARAMS["start"]))
    result = run_pipeline(img, locs["homografía"], cfg)
    lengths = fig_order(world, result.pieces)
    for c, (order, L) in lengths.items():
        print(f"  {c:12s} route {L:.3f} m  order {order}")
    roundtrip = sum(2 * np.linalg.norm(p.xy - np.array(PARAMS["start"])) for p in result.pieces)
    print(f"  going back to the start after every piece: {roundtrip:.3f} m whatever the order")
    fig_hero(img, result, world)

    print("Step 6: timing")
    for name, loc in locs.items():
        t0 = time.perf_counter()
        for _ in range(30):
            run_pipeline(img, loc, cfg)
        print(f"  run_pipeline with {name}: {1000 * (time.perf_counter() - t0) / 30:.1f} ms per frame")
    t0 = time.perf_counter()
    for _ in range(30):
        detect_marks(img)
    print(f"  detect_marks: {1000 * (time.perf_counter() - t0) / 30:.2f} ms per frame")
    print("Done.")


if __name__ == "__main__":
    main()
