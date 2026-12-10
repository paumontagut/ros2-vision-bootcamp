#!/usr/bin/env python3
"""04 · Grasp point of boxes from a tilted RGB-D camera, offline (no ROS).

Runs the same logic as the ROS node (bootcamp_p04_grasp.logic) on frames of the
simulator, measures the errors against the ground truth of the world file and
writes every figure of the README to img/.

    export PYTHONNOUSERSITE=1
    python3 projects/04_punto_de_agarre_rgbd/solve_offline.py
"""

from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent.parent / "pipeline_ws" / "src"
for p in (SRC / "bootcamp_sim", SRC / "bootcamp_pipeline", SRC / "projects" / "bootcamp_p04_grasp"):
    sys.path.insert(0, str(p))

import cv2  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

from bootcamp_pipeline.algo import optimal_assignment  # noqa: E402
from bootcamp_sim.sim_core import COLORS_BGR, box_corners, render, world_from_dict  # noqa: E402
from bootcamp_p04_grasp.logic import (GraspParams, axis_angle, axis_error, camera_to_base,  # noqa: E402
                                      cloud_in_base, color_mask, depth_edges, depth_to_meters,
                                      detect_grasps, draw_grasps, rays_to_plane, rect_long_axis,
                                      segment_boxes, top_face_mask)

WORLD = SRC / "projects" / "bootcamp_p04_grasp" / "worlds" / "grasp_boxes.yaml"
IMG = HERE / "img"
SEEDS = 20                      # noisy repetitions per condition
SIGMA_1M_MM = 10.0              # depth noise std at 1 m (grows with z^2, like stereo sensors)


# ------------------------------------------------------------------ ground truth and noise


@dataclass
class TrueBox:
    name: str
    color: str
    xyz: np.ndarray             # top face center in base_link
    yaw: float                  # axis of the long side, (-pi/2, pi/2]
    length: float
    width: float
    corners: np.ndarray         # (4, 2) footprint


def ground_truth(world) -> list[TrueBox]:
    """Boxes of the world file in base_link (the robot is at the origin of the world)."""
    out = []
    for o in world.objects:
        L, W, H = o.size
        yaw = axis_angle(o.yaw if L >= W else o.yaw + math.pi / 2)
        out.append(TrueBox(o.name, o.color, np.array([o.x, o.y, H]), yaw, max(L, W), min(L, W),
                           box_corners(o)[:4, :2]))
    return out


def corrupt_depth(depth_mm: np.ndarray, rng: np.random.Generator, sigma_1m_mm: float,
                  edges: bool, dropout: float) -> np.ndarray:
    """Make a clean simulator depth look like a real sensor.

    * gaussian noise with std sigma_1m_mm * z^2 (z in meters)
    * edges=True: pixels at depth jumps get a random mix of the near and far depth
      ("flying pixels": the sensor footprint covers object and background)
    * dropout: fraction of random pixels set to 0 (no data). Edges also lose 30 %.
    """
    d = depth_mm.astype(np.float64)
    valid = d > 0
    z = d / 1000.0
    out = d + rng.normal(0.0, 1.0, d.shape) * sigma_1m_mm * z * z
    if edges:
        k = np.ones((3, 3), np.uint8)
        dmax = cv2.dilate(depth_mm, k).astype(np.float64)
        dmin = cv2.erode(depth_mm, k).astype(np.float64)
        jump = (dmax - dmin) > 20.0
        t = rng.uniform(0.0, 1.0, d.shape)
        out[jump] = (t * dmin + (1 - t) * dmax)[jump]
        out[jump & (rng.uniform(size=d.shape) < 0.3)] = 0
    out[rng.uniform(size=d.shape) < dropout] = 0
    out[~valid] = 0
    return np.clip(out, 0, 65535).astype(np.uint16)


CONDITIONS = {
    "limpia": None,
    "gauss": dict(sigma_1m_mm=SIGMA_1M_MM, edges=False, dropout=0.0),
    "gauss+bordes+huecos": dict(sigma_1m_mm=SIGMA_1M_MM, edges=True, dropout=0.03),
}


# ------------------------------------------------------------------ evaluation


def match(grasps, truth, max_dist: float = 0.05):
    """Pairs (grasp, true box) by xy distance with the Hungarian algorithm."""
    if not grasps:
        return []
    cost = np.array([[np.hypot(*(g.position[:2] - t.xyz[:2])) for t in truth] for g in grasps])
    return [(grasps[i], truth[j]) for i, j in optimal_assignment(cost) if cost[i, j] < max_dist]


def errors(g, t) -> dict:
    return dict(xy_mm=1000 * float(np.hypot(*(g.position[:2] - t.xyz[:2]))),
                z_mm=1000 * float(g.position[2] - t.xyz[2]),
                yaw_deg=math.degrees(axis_error(g.yaw, t.yaw)),
                yaw_pca_deg=math.degrees(axis_error(g.yaw_pca, t.yaw)),
                yaw_px_deg=math.degrees(axis_error(g.yaw_pixels, t.yaw)),
                width_mm=1000 * (g.width - t.width),
                length_mm=1000 * (g.length - t.length))


def run(bgr, depth, K, T, truth, params):
    grasps, masks = detect_grasps(bgr, depth, K, T, params)
    pairs = match(grasps, truth)
    return grasps, masks, {t.name: errors(g, t) for g, t in pairs}


# ------------------------------------------------------------------ figures


def save(fig, name: str):
    fig.savefig(IMG / name, dpi=90, bbox_inches="tight")
    plt.close(fig)
    print(f"  img/{name}  {(IMG / name).stat().st_size // 1024} KB")


def rgb(bgr):
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def mpl_color(name: str):
    b, g, r = COLORS_BGR[name]
    return (r / 255, g / 255, b / 255)


CROP = (slice(60, 440), slice(90, 590))     # rows, cols with all the boxes


def fig_scene(bgr, depth):
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
    ax[0].imshow(rgb(bgr))
    ax[0].set_title("Imagen color (bgr8, 640x480)")
    d = depth.astype(float)
    d[depth == 0] = np.nan
    im = ax[1].imshow(d, cmap="viridis")
    ax[1].set_title("Profundidad alineada (16UC1, mm)")
    fig.colorbar(im, ax=ax[1], fraction=0.035, label="z óptica (mm)")
    for a in ax:
        a.set_xlabel("u (px)")
        a.set_ylabel("v (px)")
    fig.suptitle("Escena: cámara a 0,65 m con pitch 0,80 rad, 7 cajas (dos parejas se tocan)")
    save(fig, "01_escena.png")


def fig_segmentation(bgr, depth_m, params):
    union = np.zeros(bgr.shape[:2], np.uint8)
    top = np.zeros_like(union)
    for color in params.colors:
        m = color_mask(bgr, color)
        union |= m
        n, labels = cv2.connectedComponents(m)
        for i in range(1, n):
            top |= top_face_mask(bgr, (labels == i).astype(np.uint8), params.top_ratio)
    edges = depth_edges(depth_m, params.depth_jump_m)
    cores = top.copy()
    cores[edges] = 0
    cores = cv2.morphologyEx(cores, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    dist = cv2.distanceTransform(cores, cv2.DIST_L2, 5)
    inst = np.zeros(bgr.shape, np.uint8)
    inst[:] = 255
    palette = plt.cm.tab10(np.arange(10))[:, :3] * 255
    for k, (_, m) in enumerate(segment_boxes(bgr, depth_m, params)):
        inst[m > 0] = palette[k % 10]
    r, c = CROP
    fig, ax = plt.subplots(2, 3, figsize=(15, 8.2))
    panels = [(union[r, c], "1. Máscara de color (HSV, 5 colores)", "gray"),
              (top[r, c], "2. Cara superior: el tono más claro de cada blob", "gray"),
              (edges[r, c], "3. Saltos de profundidad (> 15 mm)", "gray"),
              (cores[r, c], "4. Cara superior menos saltos: núcleos", "gray"),
              (dist[r, c], "5. Transformada de distancia (semillas = picos)", "magma"),
              (inst[r, c], "6. Watershed: una máscara por caja", None)]
    for a, (img, title, cmap) in zip(ax.ravel(), panels):
        a.imshow(img, cmap=cmap)
        a.set_title(title)
        a.set_xticks([])
        a.set_yticks([])
    ax[1, 2].annotate("verdes que se tocan:\nseparadas por watershed", xy=(125, 80), xytext=(5, 25),
                      arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax[1, 2].annotate("azules de distinta altura:\nseparadas por el salto", xy=(398, 78), xytext=(270, 330),
                      arrowprops=dict(arrowstyle="->"), fontsize=9)
    fig.suptitle("Segmentación: de color a una máscara de cara superior por caja (recorte de la imagen)")
    save(fig, "02_segmentacion.png")


def fig_cloud(bgr, depth_noisy, K, T, truth, params):
    """Raw points with noise vs the footprint from rays + plane, side and top view."""
    depth_m = depth_to_meters(depth_noisy)
    cloud = cloud_in_base(depth_m, K, T)
    grasps, masks = detect_grasps(bgr, depth_noisy, K, T, params)
    fig, ax = plt.subplots(1, 2, figsize=(14, 5.6))
    for g, m in zip(grasps, masks):
        col = mpl_color(g.label)
        pts = cloud[(m > 0) & np.isfinite(cloud[:, :, 2])]
        ax[0].scatter(pts[:, 0], pts[:, 2] * 1000, s=1, color=col, alpha=0.25)
        ax[0].plot([g.position[0] - 0.05, g.position[0] + 0.05], [g.height * 1000] * 2, color="k", lw=1.5)
        ax[1].scatter(pts[:, 0], pts[:, 1], s=1, color=col, alpha=0.25)
        vs, us = np.nonzero(m)
        ref = rays_to_plane(us.astype(float), vs.astype(float), K, T, g.height)
        ax[1].scatter(ref[::3, 0], ref[::3, 1], s=1, color="k", alpha=0.3)
    for t in truth:
        ax[0].plot([t.xyz[0] - 0.05, t.xyz[0] + 0.05], [t.xyz[2] * 1000] * 2, color="r", lw=1.5, ls="--")
        ax[1].add_patch(Polygon(t.corners, closed=True, fill=False, ec="r", lw=1.5, ls="--"))
    ax[0].plot([], [], color="k", label="altura estimada (mediana)")
    ax[0].plot([], [], color="r", ls="--", label="altura real")
    ax[0].set_xlabel("x en base_link (m)")
    ax[0].set_ylabel("z en base_link (mm)")
    ax[0].set_title("Vista lateral: puntos de la cara superior con ruido")
    ax[0].set_ylim(-10, 160)
    ax[0].legend(loc="upper right")
    ax[1].scatter([], [], s=10, color="gray", label="puntos crudos (x, y) con ruido")
    ax[1].scatter([], [], s=10, color="k", label="rayos cortados con el plano z = altura")
    ax[1].plot([], [], color="r", ls="--", label="caja real")
    ax[1].set_xlabel("x en base_link (m)")
    ax[1].set_ylabel("y en base_link (m)")
    ax[1].set_aspect("equal")
    ax[1].invert_xaxis()
    ax[1].set_title("Vista cenital (x hacia la izquierda, como desde la cámara)")
    ax[1].legend(loc="lower left", fontsize=8, markerscale=3)
    fig.suptitle(f"Nube de la máscara en base_link, ruido {SIGMA_1M_MM:.0f} mm a 1 m + bordes mezclados")
    save(fig, "03_nube_base_link.png")


def fig_pixels_vs_meters(bgr, depth, K, T, truth, params, clean_err):
    """Why the yaw is measured on the floor plane in meters and not on the image."""
    grasps, masks = detect_grasps(bgr, depth, K, T, params)
    pairs = match(grasps, truth)
    name = "green_a"
    g, t = next((g, t) for g, t in pairs if t.name == name)
    m = masks[grasps.index(g)]
    vs, us = np.nonzero(m)
    _, _, _, _, px_corners = rect_long_axis(np.column_stack([us, vs]))
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.9), gridspec_kw=dict(width_ratios=[1, 1, 1.25]))
    cu, cv = us.mean(), vs.mean()
    ax[0].imshow(rgb(bgr))
    ax[0].add_patch(Polygon(px_corners, closed=True, fill=False, ec="m", lw=2, label="minAreaRect en píxeles"))
    ax[0].set_xlim(cu - 60, cu + 60)
    ax[0].set_ylim(cv + 60, cv - 60)
    ax[0].set_title(f"'{name}' en píxeles: más ancha que larga (eje girado 90°)")
    ax[0].legend(loc="lower left", fontsize=8)
    ax[0].set_xlabel("u (px)")
    ax[0].set_ylabel("v (px)")
    xy = rays_to_plane(us.astype(float), vs.astype(float), K, T, g.height)[:, :2]
    ax[1].scatter(xy[::2, 1], xy[::2, 0], s=1, color=mpl_color("green"), alpha=0.4)
    ax[1].add_patch(Polygon(g.corners[:, [1, 0]], closed=True, fill=False, ec="k", lw=2,
                            label=f"minAreaRect en metros {g.length * 1000:.0f}x{g.width * 1000:.0f} mm"))
    ax[1].add_patch(Polygon(t.corners[:, [1, 0]], closed=True, fill=False, ec="r", ls="--", lw=1.5,
                            label=f"real {t.length * 1000:.0f}x{t.width * 1000:.0f} mm"))
    ax[1].set_aspect("equal")
    ax[1].invert_xaxis()
    ax[1].set_xlabel("y en base_link (m)")
    ax[1].set_ylabel("x en base_link (m)")
    ax[1].set_title("La misma cara en el plano de la mesa (metros)")
    ax[1].legend(loc="lower left", fontsize=8)
    names = list(clean_err)
    x = np.arange(len(names))
    ax[2].bar(x - 0.27, [clean_err[n]["yaw_px_deg"] for n in names], 0.27, color="m", label="píxeles (ingenuo)")
    ax[2].bar(x, [clean_err[n]["yaw_pca_deg"] for n in names], 0.27, color="tab:blue", label="PCA en metros")
    ax[2].bar(x + 0.27, [clean_err[n]["yaw_deg"] for n in names], 0.27, color="k", label="minAreaRect en metros")
    ax[2].set_xticks(x)
    ax[2].set_xticklabels(names, rotation=30)
    ax[2].set_ylabel("error de yaw (grados)")
    ax[2].set_yscale("symlog", linthresh=1)
    ax[2].set_title("Error de yaw por caja y método (sin ruido)")
    ax[2].legend(fontsize=8)
    ax[2].grid(axis="y", alpha=0.3)
    fig.suptitle("La perspectiva deforma ángulos y longitudes: el yaw se mide en metros sobre la mesa")
    save(fig, "04_pixeles_vs_metros.png")


def fig_top_view(grasps, truth, params, name: str, title: str):
    fig, ax = plt.subplots(figsize=(8.5, 7))
    for t in truth:
        ax.add_patch(Polygon(t.corners[:, [1, 0]], closed=True, fc=mpl_color(t.color), alpha=0.35, ec="none"))
        ax.plot(t.xyz[1], t.xyz[0], "+", color="k", ms=10)
        d = np.array([math.cos(t.yaw), math.sin(t.yaw)]) * 0.07
        ax.plot([t.xyz[1] - d[1], t.xyz[1] + d[1]], [t.xyz[0] - d[0], t.xyz[0] + d[0]], "k--", lw=1)
    for i, g in enumerate(grasps):
        ec = "tab:green" if g.graspable else "tab:red"
        ax.add_patch(Polygon(g.corners[:, [1, 0]], closed=True, fill=False, ec=ec, lw=1.5))
        c, s = math.cos(g.yaw), math.sin(g.yaw)
        x, y = g.position[:2]
        ax.annotate("", xy=(y + s * (g.length / 2 + 0.03), x + c * (g.length / 2 + 0.03)), xytext=(y, x),
                    arrowprops=dict(arrowstyle="->", color="tab:red", lw=1.5))
        for f in (-1, 1):                     # finger positions across the short side
            fx, fy = x - f * s * g.opening / 2, y + f * c * g.opening / 2
            ax.plot([fy - s * 0.015, fy + s * 0.015], [fx - c * 0.015, fx + c * 0.015], color=ec, lw=4)
        ax.plot(y, x, "o", color="w", mec="k", ms=5)
        ax.text(y - 0.012, x + 0.012, str(i), fontsize=10, weight="bold")
    ax.plot(0, 0, "ks", ms=8)
    ax.annotate("base_link", (0, 0), xytext=(0.03, 0.02), fontsize=9)
    ax.plot([], [], "s", color="gray", alpha=0.35, label="caja real (relleno) y su eje largo (--)")
    ax.plot([], [], color="tab:green", label="estimada, se puede coger")
    ax.plot([], [], color="tab:red", label="estimada, demasiado ancha para la pinza")
    ax.plot([], [], color="tab:red", marker=r"$\rightarrow$", ls="none", ms=12, label="yaw de agarre (eje largo)")
    ax.plot([], [], color="tab:green", lw=4, label="dedos de la pinza (apertura)")
    ax.set_xlim(0.38, -0.38)
    ax.set_ylim(-0.26, 0.98)
    ax.set_aspect("equal")
    ax.set_xlabel("y en base_link (m), izquierda del robot a la izquierda")
    ax.set_ylabel("x en base_link (m), hacia delante")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower left", fontsize=8)
    ax.set_title(title)
    save(fig, name)


def fig_noise(bgr, depth, depth_noisy, K, T, truth, params):
    r, c = CROP
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.6), gridspec_kw=dict(width_ratios=[1, 1, 1.1]))
    for a, d, title in ((ax[0], depth, "Profundidad del simulador (limpia)"),
                        (ax[1], depth_noisy, "Con ruido, píxeles mezclados y huecos (0)")):
        dd = d.astype(float)
        dd[d == 0] = np.nan
        cmap = plt.cm.viridis.copy()
        cmap.set_bad("red")
        a.imshow(dd[r, c], cmap=cmap, vmin=500, vmax=1100)
        a.set_title(title + "\nrojo = 0, sin dato")
        a.set_xticks([])
        a.set_yticks([])
    # heights of the red box top face, clean vs noisy, without erosion
    seg = segment_boxes(bgr, depth_to_meters(depth), params)
    t = next(t for t in truth if t.name == "red")
    cloud_c = cloud_in_base(depth_to_meters(depth), K, T)
    cloud_n = cloud_in_base(depth_to_meters(depth_noisy), K, T)
    mask = None
    for _, m in seg:
        vs, us = np.nonzero(m)
        if abs(cloud_c[vs, us, 0].mean() - t.xyz[0]) < 0.03 and abs(cloud_c[vs, us, 1].mean() - t.xyz[1]) < 0.03:
            mask = m
    zn = cloud_n[(mask > 0) & np.isfinite(cloud_n[:, :, 2])][:, 2] * 1000
    zc = cloud_c[(mask > 0) & np.isfinite(cloud_c[:, :, 2])][:, 2] * 1000
    bins = np.arange(-20, 110, 2)
    ax[2].hist(zc, bins, color="gray", alpha=0.6, label="limpia")
    ax[2].hist(zn, bins, color="tab:orange", alpha=0.6, label="con ruido")
    ax[2].axvline(t.xyz[2] * 1000, color="r", ls="--", label=f"real {t.xyz[2] * 1000:.0f} mm")
    ax[2].axvline(np.mean(zn), color="tab:blue", label=f"media {np.mean(zn):.1f} mm")
    ax[2].axvline(np.median(zn), color="k", label=f"mediana {np.median(zn):.1f} mm")
    ax[2].set_xlabel("altura z en base_link (mm)")
    ax[2].set_ylabel("píxeles")
    ax[2].set_title("Alturas de la cara superior de 'red' (máscara sin erosionar)")
    ax[2].legend(fontsize=8, loc="upper left")
    fig.suptitle("El ruido de profundidad simulado: gaussiano que crece con z², bordes mezclados y huecos")
    save(fig, "07_ruido_profundidad.png")


def fig_mean_median(grid):
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.6))
    configs = [(st, er) for st in ("mean", "median") for er in (0, 2, 4)]
    labels = [f"{'media' if st == 'mean' else 'mediana'}\nerosión\n{er} px" for st, er in configs]
    x = np.arange(len(configs))
    for a, metric, title in ((ax[0], "z_mm", "Error de altura |z| (mm)"),
                             (ax[1], "xy_mm", "Error de posición en x, y (mm)"),
                             (ax[2], "width_mm", "Error de ancho |w| (mm)")):
        for k, (cond, col) in enumerate((("gauss", "tab:blue"), ("gauss+bordes+huecos", "tab:orange"))):
            vals = [grid[(cond, "plano", st, er)][metric] for st, er in configs]
            a.bar(x + (k - 0.5) * 0.38, vals, 0.38, color=col, label=cond)
        a.set_xticks(x)
        a.set_xticklabels(labels, fontsize=8)
        a.set_title(title)
        a.grid(axis="y", alpha=0.3)
    ax[0].legend()
    fig.suptitle(f"Media vs mediana y erosión de la máscara ({SEEDS} repeticiones, 7 cajas, método rayos + plano)")
    save(fig, "08_media_vs_mediana.png")


# ------------------------------------------------------------------ main


def table(rows, header):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join([" --- "] * len(header)) + "|"]
    out += ["| " + " | ".join(str(v) for v in r) + " |" for r in rows]
    return "\n".join(out)


def mean_abs(err_list, key):
    return float(np.mean([abs(e[key]) for e in err_list])) if err_list else float("nan")


def main():
    IMG.mkdir(exist_ok=True)
    world = world_from_dict(yaml.safe_load(WORLD.read_text()))
    cam = world.camera
    K = cam.K
    T = camera_to_base(cam.mount_x, cam.mount_y, cam.mount_z, cam.pitch)
    truth = ground_truth(world)
    bgr, depth = render(world)
    params = GraspParams()
    print(f"world {WORLD.name}: {len(truth)} boxes, camera z {cam.mount_z} m pitch {cam.pitch} rad")

    # ---------------------------------------------------------------- clean frame
    t0 = time.perf_counter()
    for _ in range(10):
        grasps, masks, err = run(bgr, depth, K, T, truth, params)
    ms = (time.perf_counter() - t0) / 10 * 1000
    print(f"\nclean frame: {len(grasps)} grasps for {len(truth)} boxes, {ms:.1f} ms per frame")
    _, _, err_raw = run(bgr, depth, K, T, truth, replace(params, refine_with_plane=False))
    rows = []
    for g in grasps:
        t = match([g], truth)[0][1]
        e = err[t.name]
        rows.append([t.name, f"{g.position[0]:.3f}, {g.position[1]:.3f}, {g.position[2]:.3f}",
                     f"{e['xy_mm']:.1f}", f"{e['z_mm']:+.1f}", f"{math.degrees(g.yaw):+.1f}",
                     f"{e['yaw_deg']:.1f}", f"{e['yaw_px_deg']:.1f}", f"{g.width * 1000:.0f} ({e['width_mm']:+.1f})",
                     f"{g.opening * 1000:.0f}", "sí" if g.graspable else "no",
                     f"{err_raw[t.name]['xy_mm']:.1f}", f"{err_raw[t.name]['yaw_deg']:.1f}"])
    print(table(rows, ["caja", "x, y, z (m)", "err xy (mm)", "err z (mm)", "yaw (°)", "err yaw (°)",
                       "err yaw píxeles (°)", "ancho mm (err)", "apertura (mm)", "cabe",
                       "crudo: err xy", "crudo: err yaw"]))

    print("\nfigures:")
    fig_scene(bgr, depth)
    fig_segmentation(bgr, depth_to_meters(depth), params)
    debug = draw_grasps(bgr, grasps, K, T, masks)
    cv2.imwrite(str(IMG / "05_agarres.png"), debug)
    print(f"  img/05_agarres.png  {(IMG / '05_agarres.png').stat().st_size // 1024} KB")
    fig_top_view(grasps, truth, params, "06_cenital.png",
                 "Vista cenital en base_link: poses de agarre estimadas vs cajas reales (sin ruido)")
    fig_pixels_vs_meters(bgr, depth, K, T, truth, params, err)

    # ---------------------------------------------------------------- noise experiment
    rng0 = np.random.default_rng(4)
    depth_noisy0 = corrupt_depth(depth, rng0, **CONDITIONS["gauss+bordes+huecos"])
    fig_cloud(bgr, depth_noisy0, K, T, truth, params)
    fig_noise(bgr, depth, depth_noisy0, K, T, truth, params)

    grid, per_box = {}, {}
    variants = [(method, st, er) for method in ("plano", "crudo") for st in ("mean", "median") for er in (0, 2, 4)]
    for cond, kw in CONDITIONS.items():
        seeds = [None] if kw is None else range(SEEDS)
        acc = {v: [] for v in variants}
        found = {v: 0 for v in variants}
        for seed in seeds:
            d = depth if kw is None else corrupt_depth(depth, np.random.default_rng(100 + seed), **kw)
            for v in variants:
                method, st, er = v
                p = replace(params, statistic=st, erode_px=er, refine_with_plane=(method == "plano"))
                _, _, e = run(bgr, d, K, T, truth, p)
                acc[v] += list(e.values())
                found[v] += len(e)
                if v == ("plano", "median", 2):
                    for name, ee in e.items():
                        per_box.setdefault((cond, name), []).append(ee)
        for v in variants:
            grid[(cond,) + v] = {k: mean_abs(acc[v], k) for k in ("xy_mm", "z_mm", "yaw_deg", "width_mm")}
            grid[(cond,) + v]["found"] = found[v] / (len(truth) * len(list(seeds)))

    print("\nnoise grid (mean absolute error over boxes and seeds):")
    rows = []
    for cond in CONDITIONS:
        for method, st, er in variants:
            r = grid[(cond, method, st, er)]
            rows.append([cond, method, st, er, f"{r['xy_mm']:.1f}", f"{r['z_mm']:.1f}", f"{r['yaw_deg']:.2f}",
                         f"{r['width_mm']:.1f}", f"{100 * r['found']:.0f} %"])
    print(table(rows, ["profundidad", "método", "estadístico", "erosión px", "xy (mm)", "z (mm)",
                       "yaw (°)", "ancho (mm)", "detectadas"]))

    print("\nper box, method plano + median + erosion 2 (mean |error| over seeds):")
    rows = []
    for t in truth:
        row = [t.name]
        for cond in ("limpia", "gauss+bordes+huecos"):
            es = per_box.get((cond, t.name), [])
            row += [f"{mean_abs(es, 'xy_mm'):.1f}", f"{mean_abs(es, 'z_mm'):.1f}",
                    f"{mean_abs(es, 'yaw_deg'):.2f}", f"{mean_abs(es, 'width_mm'):.1f}"]
        rows.append(row)
    print(table(rows, ["caja", "limpia xy", "limpia z", "limpia yaw", "limpia ancho",
                       "ruido xy", "ruido z", "ruido yaw", "ruido ancho"]))
    fig_mean_median(grid)

    noisy_grasps, _, _ = run(bgr, depth_noisy0, K, T, truth, params)
    fig_top_view(noisy_grasps, truth, params, "09_cenital_con_ruido.png",
                 f"Vista cenital con ruido ({SIGMA_1M_MM:.0f} mm a 1 m, bordes mezclados, 3 % huecos)")
    print("\ndone")


if __name__ == "__main__":
    main()
