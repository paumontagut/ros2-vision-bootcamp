"""Project 05 without ROS: conveyor tracking, belt speed, counting and pick prediction.

Runs three scenarios with bootcamp_sim's sim_core, feeds every frame to the
same ConveyorPipeline the ROS node uses, compares against the simulator's
ground truth and writes every figure of the README to img/.

    python3 projects/05_cinta_transportadora/solve_offline.py

Scenarios:
    conveyor    bootcamp_sim's conveyor world, 4 pieces at 0.10 m/s
    dense       the package world conveyor_dense.yaml, 12 pieces at 0.15 m/s, some 13 cm apart
    fast_drops  the same 12 pieces at 0.30 m/s, and the processing loses 4 frames in a row every 2.5 s

Each frame is also given an arrival time (capture + simulated latency of
40 ms plus a random part) to compare timing with the image stamp vs with now().
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from collections import Counter, defaultdict
from dataclasses import dataclass, field

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
PKG = os.path.join(REPO, "pipeline_ws", "src", "projects", "bootcamp_p05_conveyor")
for p in (os.path.join(REPO, "pipeline_ws", "src", "bootcamp_sim"),
          os.path.join(REPO, "pipeline_ws", "src", "bootcamp_pipeline"), PKG):
    if p not in sys.path:
        sys.path.insert(0, p)

import cv2  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from bootcamp_sim.sim_core import R_LINK_TO_OPT, camera_pose_world, render, top_view, world_from_dict  # noqa: E402

from bootcamp_p05_conveyor.logic import (  # noqa: E402
    ConveyorPipeline, PipelineConfig, PlaneProjector, detect_pieces, draw_debug, id_color)

IMG = os.path.join(HERE, "img")
FPS = 15.0
SUBSTEPS = 4                      # physics at 60 Hz, camera at 15 Hz (like sim_world)
NOISE = 3.0
BOX_HEIGHT = 0.06
VARIANTS = ("kalman", "kalman_now", "centroid")
LABELS = {"kalman": "húngaro + Kalman, stamp", "kalman_now": "húngaro + Kalman, now()",
          "centroid": "CentroidTracker, stamp"}
# cv2.putText cannot draw accents, so the labels drawn inside the debug images are ASCII
LABELS_CV = {"kalman": "hungaro + Kalman, stamp", "kalman_now": "hungaro + Kalman, now()",
             "centroid": "CentroidTracker, stamp"}
COLOR_ES = {"red": "rojo", "green": "verde", "blue": "azul", "yellow": "amarillo"}
STYLE = {"kalman": dict(color="#1f77b4", ls="-"), "kalman_now": dict(color="#ff7f0e", ls="--"),
         "centroid": dict(color="#d62728", ls=":")}


@dataclass
class Scenario:
    name: str
    world_file: str
    speed: float | None              # override vx of every object (None keeps the YAML)
    pick_x: float
    duration: float
    drop_every: float = 0.0          # seconds between bursts of lost frames (0 = none)
    drop_len: int = 4                # frames lost in each burst
    commit_x: float = 0.55


SCENARIOS = [
    Scenario("conveyor", os.path.join(REPO, "pipeline_ws", "src", "bootcamp_sim", "worlds", "conveyor.yaml"),
             None, pick_x=0.95, duration=40.0),
    Scenario("dense", os.path.join(PKG, "worlds", "conveyor_dense.yaml"), None, pick_x=1.25, duration=40.0),
    Scenario("fast_drops", os.path.join(PKG, "worlds", "conveyor_dense.yaml"), 0.30, pick_x=1.25,
             duration=24.0, drop_every=2.5),
]


# ----------------------------------------------------------------- setup


def load_world(sc: Scenario):
    with open(sc.world_file) as f:
        w = world_from_dict(yaml.safe_load(f))
    if sc.speed is not None:
        for o in w.objects:
            o.vx = sc.speed
    return w


def projector_for(world, z_plane: float = BOX_HEIGHT) -> PlaneProjector:
    """Camera pose from the simulator (in ROS it comes from TF) and K -> pixel to plane homography."""
    R_wl, t_wl = camera_pose_world(world)
    R_w_opt = R_wl @ R_LINK_TO_OPT.T
    cam = world.camera
    return PlaneProjector(cam.K, R_w_opt, t_wl, z_plane, cam.width, cam.height)


def config_for(sc: Scenario, tracker: str) -> PipelineConfig:
    return PipelineConfig(tracker=tracker, pick_line_x=sc.pick_x, commit_x=sc.commit_x)


def crossings(traj: list, x_line: float) -> list[float]:
    """Times when a (t, x) trajectory crosses x_line going forward (linear interpolation, wraps ignored)."""
    out = []
    for (t0, x0), (t1, x1) in zip(traj[:-1], traj[1:]):
        if x0 < x_line <= x1 and x1 - x0 < 0.5:
            out.append(t0 + (x_line - x0) / (x1 - x0) * (t1 - t0))
    return out


# ----------------------------------------------------------------- run


@dataclass
class Run:
    sc: Scenario
    gt_traj: dict = field(default_factory=lambda: defaultdict(list))      # name -> [(t, x)]
    gt_color: dict = field(default_factory=dict)
    frames: list = field(default_factory=list)                            # per processed frame dict
    events: dict = field(default_factory=lambda: defaultdict(list))       # variant -> [(PickEvent, t_cap)]
    owner_votes: dict = field(default_factory=lambda: defaultdict(Counter))  # (variant, id) -> Counter(name)
    seq: dict = field(default_factory=lambda: defaultdict(list))          # (variant, name) -> [(t, id, x)]
    counts: dict = field(default_factory=dict)
    v_series: dict = field(default_factory=lambda: defaultdict(list))     # variant -> [(t_cap, vx)]
    pred_series: list = field(default_factory=list)                       # kalman: (t_cap, id, t_cross)
    tracks_xt: dict = field(default_factory=lambda: defaultdict(lambda: defaultdict(list)))  # variant -> id -> [(t,x)]
    det_errors: list = field(default_factory=list)
    snapshots: dict = field(default_factory=dict)                         # (variant, frame) -> debug image
    latencies: list = field(default_factory=list)
    drop_frames: set = field(default_factory=set)
    ms_per_frame: list = field(default_factory=list)


def nearest_gt(world, x: float, y: float, max_d: float = 0.04):
    best, bd = None, max_d
    for o in world.objects:
        d = float(np.hypot(o.x - x, o.y - y))
        if d < bd:
            best, bd = o, d
    return best, bd


def run_scenario(sc: Scenario, gif_dir: str | None = None, snapshot_frames=()) -> Run:
    import time as _time
    world = load_world(sc)
    proj = projector_for(world)
    pipes = {v: ConveyorPipeline(config_for(sc, "centroid" if v == "centroid" else "kalman"), proj)
             for v in VARIANTS}
    run = Run(sc)
    rng = np.random.default_rng(5)
    n_frames = int(sc.duration * FPS)
    drop_period = int(round(sc.drop_every * FPS)) if sc.drop_every > 0 else 0
    t_arrival = -1.0
    for o in world.objects:
        run.gt_color[o.name] = o.color
        run.gt_traj[o.name].append((world.time, o.x))
    for k in range(n_frames):
        for _ in range(SUBSTEPS):
            world.step(1.0 / (FPS * SUBSTEPS))
            for o in world.objects:
                run.gt_traj[o.name].append((world.time, o.x))
        t_cap = world.time
        # arrival = capture + transport and queue delay. Callbacks run in order, so now() never goes back.
        t_arrival = max(t_arrival + 0.002, t_cap + 0.040 + float(rng.exponential(0.040)))
        latency = t_arrival - t_cap
        if drop_period and k > 30 and (k % drop_period) < sc.drop_len:
            run.drop_frames.add(k)
            continue
        img, _ = render(world, noise=NOISE, seed=k)
        run.latencies.append(latency)
        for v, pipe in pipes.items():
            t_in = t_arrival if v == "kalman_now" else t_cap
            t0 = _time.perf_counter()
            res = pipe.process(img, t_in)
            if v == "kalman":
                run.ms_per_frame.append((_time.perf_counter() - t0) * 1000.0)
            if res.belt_v is not None:
                run.v_series[v].append((t_cap, res.belt_v[0]))
            for ev in res.events:
                run.events[v].append((ev, t_cap))
            for tr in res.tracks:
                run.tracks_xt[v][tr.id].append((t_cap, tr.x))
                if tr.missed:
                    continue
                o, _ = nearest_gt(world, tr.x, tr.y)
                if o is not None:
                    run.owner_votes[(v, tr.id)][o.name] += 1
                    run.seq[(v, o.name)].append((t_cap, tr.id, o.x))
            if v == "kalman":
                for p in res.pieces:
                    o, d = nearest_gt(world, p.x, p.y, 0.10)
                    if o is not None:
                        run.det_errors.append(d)
                for tid, (tc, _) in res.predictions.items():
                    run.pred_series.append((t_cap, tid, tc))
                if gif_dir is not None and k % 2 == 0 and 30 <= k < 30 + 2 * 60:
                    dbg = draw_debug(cv2.GaussianBlur(img, (5, 5), 0), res, proj, pipe.cfg)  # blur: GIF size
                    cv2.imwrite(os.path.join(gif_dir, f"{(k - 30) // 2:04d}.png"), dbg)
            if k in snapshot_frames:
                run.snapshots[(v, k)] = draw_debug(cv2.medianBlur(img, 3), res, proj, pipe.cfg, label=LABELS_CV[v])
        run.frames.append(dict(k=k, t=t_cap))
    for v, pipe in pipes.items():
        run.counts[v] = dict(pipe.counter.counts)
    return run


# ----------------------------------------------------------------- metrics


def gt_counts(run: Run, x_line: float, h: float, t_end: float) -> dict:
    """Ground truth count: crossings of x_line + h by pieces seen before at x < x_line - h."""
    out = Counter()
    for name, traj in run.gt_traj.items():
        armed = False
        for (t0, x0), (t1, x1) in zip(traj[:-1], traj[1:]):
            if x1 < x0 - 0.5:                       # wrapped around: a new pass
                armed = False
            if x1 < x_line - h:
                armed = True
            if armed and x0 <= x_line + h < x1 and t1 <= t_end:
                out[run.gt_color[name]] += 1
                armed = False
    return dict(out)


def id_switches(run: Run, variant: str) -> int:
    """Times the id on the same physical piece changes during one pass under the camera."""
    total = 0
    for name in run.gt_traj:
        s = run.seq.get((variant, name), [])
        for (t0, i0, x0), (t1, i1, x1) in zip(s[:-1], s[1:]):
            if x1 >= x0 - 0.5 and i1 != i0:         # same pass (no wrap) and different id
                total += 1
    return total


def pick_metrics(run: Run, variant: str) -> dict:
    """Error of each pick event against the true crossing time of its piece (ms) and y (cm)."""
    sc = run.sc
    gt_cross = {n: crossings(tr, sc.pick_x) for n, tr in run.gt_traj.items()}
    errs, yerrs, used = [], [], Counter()
    for ev, t_cap in run.events[variant]:
        votes = run.owner_votes.get((variant, ev.id))
        if not votes:
            continue
        name = votes.most_common(1)[0][0]
        later = [t for t in gt_cross[name] if t > t_cap]
        if not later:
            continue
        used[(name, round(later[0], 3))] += 1
        errs.append((ev.t_cross - later[0]) * 1000.0)
        o_y = yaml_y(run, name)
        yerrs.append((ev.y_cross - o_y) * 100.0)
    # expected picks: true crossings (inside the run) of pieces that were inside the image
    # (-0.75 < x < 0.75) earlier in the same pass
    expected = 0
    for name, traj in run.gt_traj.items():
        seen = False
        for (t0, x0), (t1, x1) in zip(traj[:-1], traj[1:]):
            if x1 < x0 - 0.5:
                seen = False
            if -0.75 < x1 < 0.75:
                seen = True
            if seen and x0 < sc.pick_x <= x1:
                expected += 1
                seen = False
    dup = sum(c - 1 for c in used.values() if c > 1)
    e = np.array(errs) if errs else np.zeros(1)
    return dict(events=len(run.events[variant]), expected=expected, unique=len(used), duplicates=dup,
                mean_ms=float(e.mean()), std_ms=float(e.std()), max_abs_ms=float(np.abs(e).max()),
                y_mae_cm=float(np.mean(np.abs(yerrs))) if yerrs else 0.0, errors=errs)


_Y_CACHE: dict = {}


def yaml_y(run: Run, name: str) -> float:
    """y of a piece (constant on the belt) from the world file."""
    key = (run.sc.world_file, name)
    if key not in _Y_CACHE:
        w = load_world(run.sc)
        for o in w.objects:
            _Y_CACHE[(run.sc.world_file, o.name)] = o.y
    return _Y_CACHE[key]


def speed_metrics(run: Run, variant: str, true_v: float, t_from: float = 3.0) -> dict:
    s = np.array([(t, v) for t, v in run.v_series[variant] if t >= t_from])
    if s.size == 0:
        return dict(mean_err_pct=float("nan"), max_err_pct=float("nan"))
    err = (s[:, 1] - true_v) / true_v * 100.0
    return dict(mean_err_pct=float(np.mean(np.abs(err))), max_err_pct=float(np.max(np.abs(err))),
                bias_pct=float(np.mean(err)))


def prediction_vs_horizon(run: Run) -> np.ndarray:
    """(time to the true crossing, error in ms) of every per-frame prediction of the kalman variant."""
    gt_cross = {n: crossings(tr, run.sc.pick_x) for n, tr in run.gt_traj.items()}
    out = []
    for t_cap, tid, tc in run.pred_series:
        votes = run.owner_votes.get(("kalman", tid))
        if not votes:
            continue
        name = votes.most_common(1)[0][0]
        later = [t for t in gt_cross[name] if t > t_cap]
        if later:
            out.append((later[0] - t_cap, (tc - later[0]) * 1000.0))
    return np.array(out)


# ----------------------------------------------------------------- figures


def save(fig, name: str, dpi: int = 100, palette: bool = False):
    path = os.path.join(IMG, name)
    fig.savefig(path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    if palette:                       # figures made of photos: 128 color palette keeps them under 400 KB
        quantize_png(path)
    print(f"  wrote img/{name} ({os.path.getsize(path) // 1024} KB)")


def quantize_png(path: str, colors: int = 128):
    from PIL import Image as PILImage
    PILImage.open(path).convert("RGB").quantize(colors).save(path, optimize=True)


def write_png(name: str, img: np.ndarray, max_kb: int = 380):
    """cv2 PNG, scaled down until it fits under max_kb (noisy images compress badly)."""
    path = os.path.join(IMG, name)
    scale = 1.0
    while True:
        out = img if scale == 1.0 else cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        cv2.imwrite(path, out, [cv2.IMWRITE_PNG_COMPRESSION, 9])
        if os.path.getsize(path) <= max_kb * 1024 or scale < 0.5:
            break
        scale *= 0.9
    print(f"  wrote img/{name} ({os.path.getsize(path) // 1024} KB)")


def bgr2rgb(img):
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def fig_detection():
    """Step 1: belt ROI, whole blob vs top face centroid, and the error of each choice."""
    sc = SCENARIOS[1]
    world = load_world(sc)
    for _ in range(8):
        world.step(1.0 / FPS)
    img, _ = render(world, noise=NOISE, seed=1)
    p0, ph = projector_for(world, 0.0), projector_for(world, BOX_HEIGHT)
    variants = [("blob completo, plano z = 0", p0, False), ("blob completo, plano z = 6 cm", ph, False),
                ("tapa, plano z = 6 cm", ph, True)]
    stats = []
    for label, pr, top in variants:
        w = load_world(sc)
        errs, n = [], 0
        for k in range(60):
            for _ in range(SUBSTEPS):
                w.step(1.0 / (FPS * SUBSTEPS))
            im, _ = render(w, noise=NOISE, seed=k)
            dets = detect_pieces(im, pr, top_face=top)
            n += len(dets)
            for d in dets:
                o, dd = nearest_gt(w, d.x, d.y, 0.15)
                if o is not None:
                    errs.append(dd * 100)
        visible = 0
        w = load_world(sc)
        for k in range(60):
            for _ in range(SUBSTEPS):
                w.step(1.0 / (FPS * SUBSTEPS))
            for o in w.objects:
                u, _v = ph.to_pixel(o.x, o.y)
                visible += int(45 < u < 595)
        stats.append((label, float(np.mean(errs)), float(np.max(errs)), n, visible))

    vis = img.copy()
    roi = ph.band_mask(-0.23, 0.23)
    vis[roi == 0] = (vis[roi == 0] * 0.35).astype(np.uint8)
    whole = detect_pieces(img, ph, top_face=False)
    top = detect_pieces(img, ph, top_face=True)
    for d in whole:
        cv2.drawMarker(vis, (int(d.u), int(d.v)), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 14, 2)
    for d in top:
        cv2.circle(vis, (int(d.u), int(d.v)), 5, (255, 255, 255), -1)
        cv2.circle(vis, (int(d.u), int(d.v)), 5, (0, 0, 0), 1)
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.6), gridspec_kw=dict(width_ratios=[1.35, 1]))
    ax[0].imshow(bgr2rgb(vis))
    ax[0].set_title("ROI de la cinta (banda clara)\nx = centroide del blob completo, o = centroide de la tapa",
                    fontsize=9.5)
    ax[0].set_xlabel("u (px)")
    ax[0].set_ylabel("v (px)")
    names = [s[0].replace(", ", "\n") for s in stats]
    ax[1].barh(names, [s[1] for s in stats], color=["#bbbbbb", "#999999", "#1f77b4"])
    for i, s in enumerate(stats):
        ax[1].text(s[1] + 0.05, i, f"{s[1]:.2f} cm  (máx {s[2]:.1f}, {s[3]} det.)", va="center", fontsize=9)
    ax[1].set_xlabel("error medio de posición frente al simulador (cm)")
    ax[1].set_xlim(0, max(s[1] for s in stats) * 1.9)
    ax[1].set_title(f"Detecciones en metros, mundo denso\n60 frames ({stats[0][4]} piezas a la vista)", fontsize=10)
    ax[1].invert_yaxis()
    fig.tight_layout()
    save(fig, "fig_01_deteccion.png")
    return stats


def fig_id_swap(run: Run):
    """Step 2: the frame before and after a burst of lost frames, CentroidTracker vs Hungarian + Kalman."""
    k_after = run.sc.__dict__.get("_swap_frame")
    k_before = k_after - run.sc.drop_len - 1
    fig, ax = plt.subplots(2, 2, figsize=(14, 6.0))
    for r, v in enumerate(("centroid", "kalman")):
        for c, k in enumerate((k_before, k_after)):
            a = ax[r, c]
            a.imshow(bgr2rgb(run.snapshots[(v, k)][110:370]))         # crop to the belt
            when = "antes" if c == 0 else f"tras perder {run.sc.drop_len} frames ({(run.sc.drop_len + 1) / FPS * 1000:.0f} ms)"
            a.set_title(f"{LABELS[v]}  |  frame {k}, {when}", fontsize=11)
            a.axis("off")
    fig.suptitle("0,30 m/s, piezas a 13 cm: una pieza avanza 10 cm mientras se pierden frames. "
                 "Asociar con la última posición le da el id de la vecina, asociar con la predicción no", fontsize=11)
    fig.tight_layout()
    save(fig, "fig_02_cambio_de_id.png", dpi=85, palette=True)


def plot_tracks(ax, run: Run, variant: str, title: str, t_max: float | None = None):
    sc = run.sc
    for tid, pts in sorted(run.tracks_xt[variant].items()):
        a = np.array(pts)
        if t_max is not None:
            a = a[a[:, 0] <= t_max]
        if len(a) < 2:
            continue
        b, g, r = id_color(tid)
        col = (r / 255 * 0.8, g / 255 * 0.8, b / 255 * 0.8)
        ax.plot(a[:, 0], a[:, 1], ".", ms=2.5, color=col)
        ax.text(a[0, 0], a[0, 1] - 0.06, str(tid), fontsize=7, color=col)
    for t in sorted(run.drop_frames):
        if t_max is None or t / FPS <= t_max:
            ax.axvspan((t + 0.5) / FPS, (t + 1.5) / FPS, color="0.85", lw=0)
    ax.axhline(0.0, color="k", lw=0.8, ls="--")
    ax.axhline(sc.commit_x, color="orange", lw=0.8, ls="--")
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("x sobre la cinta (m)")
    ax.set_ylim(-0.9, 0.9)
    ax.grid(alpha=0.3)


def fig_tracks(dense: Run, fast: Run):
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.4), sharey=True)
    plot_tracks(ax[0], dense, "kalman", f"dense 0,15 m/s, húngaro + Kalman ({id_switches(dense, 'kalman')} cambios de id)",
                t_max=25)
    plot_tracks(ax[1], fast, "centroid",
                f"fast_drops 0,30 m/s, CentroidTracker ({id_switches(fast, 'centroid')} cambios de id)", t_max=14)
    plot_tracks(ax[2], fast, "kalman",
                f"fast_drops 0,30 m/s, húngaro + Kalman ({id_switches(fast, 'kalman')} cambios de id)", t_max=14)
    for a in ax[1:]:
        a.set_ylabel("")
    ax[0].text(0.3, 0.02, "línea de conteo", fontsize=8)
    ax[0].text(0.3, dense.sc.commit_x + 0.02, "línea de compromiso", fontsize=8, color="orange")
    fig.suptitle("x de cada track en el tiempo (un color y un número por id). Bandas grises: frames perdidos", fontsize=11)
    fig.tight_layout()
    save(fig, "fig_03_trayectorias.png")


def fig_speed(runs: list[Run], true_v: dict):
    fig, ax = plt.subplots(1, 3, figsize=(15, 3.9))
    for a, run in zip(ax, runs):
        tv = true_v[run.sc.name]
        for v in VARIANTS:
            s = np.array(run.v_series[v])
            if s.size:
                a.plot(s[:, 0], (s[:, 1] - tv) / tv * 100, lw=1.2, label=LABELS[v], **STYLE[v])
        a.axhline(0, color="k", lw=0.8)
        a.set_ylim(-10, 10)
        a.set_title(f"{run.sc.name}, velocidad real {tv * 100:.0f} cm/s", fontsize=10)
        a.set_xlabel("tiempo (s)")
        a.set_ylabel("error de velocidad (%)")
        a.grid(alpha=0.3)
    ax[0].legend(fontsize=8, loc="lower right")
    fig.suptitle("Velocidad de la cinta estimada con un solo ajuste por mínimos cuadrados sobre todos los tracks (ventana de 3 s)", fontsize=11)
    fig.tight_layout()
    save(fig, "fig_04_velocidad.png")


def fig_crossing(runs: list[Run], pm: dict, horizon: np.ndarray):
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.4))
    data, labels, colors = [], [], []
    for run in runs:
        for v in ("kalman", "kalman_now"):
            data.append(pm[(run.sc.name, v)]["errors"])
            labels.append(f"{run.sc.name}\n{'stamp' if v == 'kalman' else 'now()'}")
            colors.append(STYLE[v]["color"])
    bp = ax[0].boxplot(data, labels=labels, patch_artist=True, widths=0.6)
    for patch, c in zip(bp["boxes"], colors):
        patch.set_facecolor(c)
        patch.set_alpha(0.5)
    ax[0].axhline(0, color="k", lw=0.8)
    ax[0].set_ylabel("cruce predicho menos cruce real (ms)")
    ax[0].set_title("Error de cada evento de recogida (decidido en la línea de compromiso)", fontsize=10)
    ax[0].grid(alpha=0.3, axis="y")
    ax[0].tick_params(axis="x", labelsize=8)
    if horizon.size:
        ax[1].plot(horizon[:, 0], horizon[:, 1], ".", ms=2, alpha=0.5, color="#1f77b4")
        bins = np.arange(0, horizon[:, 0].max() + 1, 1.0)
        idx = np.digitize(horizon[:, 0], bins)
        med = [(bins[i - 1] + 0.5, np.percentile(np.abs(horizon[idx == i, 1]), 95)) for i in range(1, len(bins))
               if np.sum(idx == i) > 5]
        if med:
            m = np.array(med)
            ax[1].plot(m[:, 0], m[:, 1], "k-", lw=1.5, label="percentil 95 de |error|")
            ax[1].plot(m[:, 0], -m[:, 1], "k-", lw=1.5)
            ax[1].legend(fontsize=8)
    ax[1].axhline(0, color="k", lw=0.5)
    ax[1].set_xlabel("tiempo que falta para que la pieza cruce la línea de recogida (s)")
    ax[1].set_ylabel("error de la predicción (ms)")
    ax[1].set_title("dense con stamp, predicción de cada track en cada frame", fontsize=10)
    ax[1].grid(alpha=0.3)
    ax[1].invert_xaxis()
    save(fig, "fig_05_prediccion_cruce.png")


def fig_counts(runs: list[Run], gtc: dict):
    fig, ax = plt.subplots(1, len(runs), figsize=(15, 3.8))
    colors = ("red", "green", "blue", "yellow")
    w = 0.27
    for a, run in zip(ax, runs):
        x = np.arange(len(colors))
        g = gtc[run.sc.name]
        a.bar(x - w, [g.get(c, 0) for c in colors], w, label="verdad del simulador", color="0.6")
        a.bar(x, [run.counts["kalman"].get(c, 0) for c in colors], w, label=LABELS["kalman"], color="#1f77b4")
        a.bar(x + w, [run.counts["centroid"].get(c, 0) for c in colors], w, label=LABELS["centroid"],
              color="#d62728")
        a.set_xticks(x)
        a.set_xticklabels([COLOR_ES[c] for c in colors])
        a.set_ylabel("piezas contadas")
        tot = (sum(g.values()), sum(run.counts["kalman"].values()), sum(run.counts["centroid"].values()))
        a.set_title(f"{run.sc.name}, total real {tot[0]}, Kalman {tot[1]}, Centroid {tot[2]}", fontsize=10)
        a.grid(alpha=0.3, axis="y")
    h, lab = ax[0].get_legend_handles_labels()
    fig.legend(h, lab, loc="lower center", ncol=3, fontsize=9, bbox_to_anchor=(0.5, -0.06))
    fig.suptitle("Conteo por color en la línea de conteo (cada id una vez, histéresis de 2 cm)", fontsize=11)
    fig.tight_layout()
    save(fig, "fig_06_conteo.png")


def make_gif(frames_dir: str):
    out = os.path.join(IMG, "cinta.gif")
    cmd = ["ffmpeg", "-loglevel", "error", "-y", "-framerate", "7.5", "-i", os.path.join(frames_dir, "%04d.png"),
           "-vf", "fps=7.5,scale=400:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=48[p];"
           "[s1][p]paletteuse=dither=none", out]
    subprocess.run(cmd, check=True)
    print(f"  wrote img/cinta.gif ({os.path.getsize(out) // 1024} KB)")


def find_swap_frame(run: Run) -> int:
    """First frame right after a burst of lost frames where the CentroidTracker changed an id."""
    changes = set()
    for name in run.gt_traj:
        s = run.seq.get(("centroid", name), [])
        for (t0, i0, x0), (t1, i1, x1) in zip(s[:-1], s[1:]):
            if x1 >= x0 - 0.5 and i1 != i0:
                changes.add(int(round(t1 * FPS)) - 1)
    after_drop = sorted(k for k in changes if k - 1 in run.drop_frames)
    return after_drop[0] if after_drop else sorted(changes)[0]


# ----------------------------------------------------------------- main


def main():
    os.makedirs(IMG, exist_ok=True)
    print("Step 1: detection in meters")
    det_stats = fig_detection()

    frames_dir = tempfile.mkdtemp(prefix="p05_frames_")
    runs = []
    true_v = {}
    try:
        for sc in SCENARIOS:
            print(f"Scenario {sc.name}: {sc.duration:.0f} s at {FPS:.0f} fps")
            w = load_world(sc)
            true_v[sc.name] = w.objects[0].vx
            if sc.name == "fast_drops":
                probe = run_scenario(sc)                     # first pass: find a swap to show
                sc._swap_frame = find_swap_frame(probe)
                ks = {sc._swap_frame, sc._swap_frame - sc.drop_len - 1}
                runs.append(run_scenario(sc, snapshot_frames=ks))
            elif sc.name == "dense":
                runs.append(run_scenario(sc, gif_dir=frames_dir, snapshot_frames={150}))
            else:
                runs.append(run_scenario(sc))
        conveyor, dense, fast = runs
        make_gif(frames_dir)
    finally:
        shutil.rmtree(frames_dir, ignore_errors=True)

    write_png("hero.png", dense.snapshots[("kalman", 150)])
    print("Figures")
    fig_id_swap(fast)
    fig_tracks(dense, fast)
    fig_speed(runs, true_v)
    pm = {(r.sc.name, v): pick_metrics(r, v) for r in runs for v in VARIANTS}
    fig_crossing(runs, pm, prediction_vs_horizon(dense))
    cfg = PipelineConfig()
    gtc = {r.sc.name: gt_counts(r, cfg.count_line_x, cfg.count_hysteresis, r.sc.duration) for r in runs}
    fig_counts(runs, gtc)

    # ------------------------------------------------------------ report
    print("\n== Detection (dense world, 60 frames)")
    for label, mean, mx, n, vis in det_stats:
        print(f"  {label:28s} mean {mean:.2f} cm  max {mx:.2f} cm  detections {n} (pieces in view {vis})")
    all_ms = np.concatenate([r.ms_per_frame for r in runs])
    print(f"\n== Processing time per frame (kalman pipeline, offline): mean {all_ms.mean():.1f} ms, "
          f"p95 {np.percentile(all_ms, 95):.1f} ms")
    lat = np.concatenate([r.latencies for r in runs])
    print(f"== Simulated latency (capture to arrival): mean {lat.mean() * 1000:.0f} ms, "
          f"p95 {np.percentile(lat, 95) * 1000:.0f} ms")
    for r in runs:
        print(f"\n== Scenario {r.sc.name} (true speed {true_v[r.sc.name] * 100:.0f} cm/s, "
              f"pick line x = {r.sc.pick_x} m, lost frames {len(r.drop_frames)})")
        print(f"  counts GT {dict(sorted(gtc[r.sc.name].items()))} total {sum(gtc[r.sc.name].values())}")
        for v in VARIANTS:
            sm = speed_metrics(r, v, true_v[r.sc.name])
            p = pm[(r.sc.name, v)]
            c = r.counts[v]
            print(f"  {LABELS[v]:28s} id changes {id_switches(r, v):3d} | speed err mean {sm['mean_err_pct']:.2f}% "
                  f"max {sm['max_err_pct']:.2f}% bias {sm['bias_pct']:+.2f}% | picks {p['events']} "
                  f"(unique {p['unique']}, dup {p['duplicates']}, expected {p['expected']}) "
                  f"t_cross err mean {p['mean_ms']:+.1f} ms std {p['std_ms']:.1f} max|.| {p['max_abs_ms']:.1f} ms "
                  f"y MAE {p['y_mae_cm']:.2f} cm | counts {dict(sorted(c.items()))} total {sum(c.values())}")
    print(f"\nid swap figure: frame {fast.sc._swap_frame}")


if __name__ == "__main__":
    main()
