"""Project 06 without ROS: measure the boxes, plan the pallet, compare strategies, make every figure.

    python3 projects/06_paletizado/solve_offline.py

Deterministic (fixed seeds). Times depend on the machine. Writes PNGs and one GIF to img/.
"""

from __future__ import annotations

import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
PKG = ROOT / "pipeline_ws/src/projects/bootcamp_p06_palletizing"
sys.path[:0] = [str(ROOT / "snippets"), str(ROOT / "pipeline_ws/src/bootcamp_sim"), str(PKG)]

from bootcamp_sim.sim_core import optical_to_world, render, world_from_dict  # noqa: E402
from bootcamp_p06_palletizing.logic import (STRATEGIES, approach_conflicts, arm_sequence,  # noqa: E402
                                            calibrate_bias_px, check_plan, draw_measurements, draw_plan,
                                            measure_boxes, min_gap, parallax_factor, plan_pallet,
                                            upper_bound, Placement, _segment_hits_rect)

IMG = HERE / "img"
WORLD = PKG / "worlds/palletizing.yaml"
PALLET = (1.2, 0.8)
ARM = (0.6, -0.45)
MARGIN = 0.01
SAFETY = 0.003                  # m added to every measured side: covers the measurement error (max ~3 mm)
ITER = 200
CAMERA_HEIGHT = 2.0
REFERENCE_SIZE = (0.25, 0.20, 0.10)   # box of known size used to calibrate the size bias
REFERENCE_POSES = [(0.6, -0.8, 0.0), (1.4, 0.8, 0.5), (1.0, 0.0, 1.1), (0.5, 0.9, -0.4), (1.5, -0.7, 0.9)]
NAMES = {"fifo": "orden de llegada", "greedy": "voraz (mayor primero)", "bottom_left": "bottom-left",
         "random_search": f"búsqueda aleatoria ({ITER} órdenes)"}

plt.rcParams.update({"font.size": 10, "axes.titlesize": 11, "figure.dpi": 100})


def save(fig, name: str, dpi: int = 100):
    path = IMG / name
    fig.savefig(path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    print(f"  wrote img/{name} ({path.stat().st_size // 1024} KB)")


def load_world():
    return world_from_dict(yaml.safe_load(WORLD.read_text()))


def calibrate_reference() -> float:
    """Size bias in pixels: a box of known size measured at several poses, averaged.

    One pose is not enough: the pixel grid cuts each edge differently, so the bias of a
    single measurement is mostly noise. The average over poses is the systematic part.
    """
    biases = []
    for x, y, yaw in REFERENCE_POSES:
        world = load_world()
        world.objects = [world.objects[0]]
        o = world.objects[0]
        o.x, o.y, o.yaw, o.size = x, y, yaw, REFERENCE_SIZE
        cam = world.camera
        bgr, depth = render(world)
        m = measure_boxes(bgr, depth, cam.fx, cam.fy, cam.cx, cam.cy, CAMERA_HEIGHT, "corrected")[0]
        biases.append(calibrate_bias_px(m, REFERENCE_SIZE[0], REFERENCE_SIZE[1], cam.fx, CAMERA_HEIGHT))
    print("  reference box bias per pose (px): " + ", ".join(f"{b:.2f}" for b in biases))
    return float(np.mean(biases))


def match_truth(world, boxes):
    """Measurement id -> sim object, by nearest center on the floor."""
    out = {}
    for m in boxes:
        p = optical_to_world(world, np.array([m.center_opt]))[0]
        out[m.id] = min(world.objects, key=lambda o: math.hypot(o.x - p[0], o.y - p[1]))
    return out


# ----------------------------------------------------------------- 1. measurement


def step_measure():
    print("\n[1] Measuring the boxes")
    world = load_world()
    cam = world.camera
    bgr, depth = render(world)
    K = (cam.fx, cam.fy, cam.cx, cam.cy)
    results = {}
    for method in ("silhouette", "top_floor", "corrected"):
        t0 = time.perf_counter()
        boxes = measure_boxes(bgr, depth, *K, CAMERA_HEIGHT, method)
        results[method] = (boxes, (time.perf_counter() - t0) * 1000)
    boxes = results["corrected"][0]
    truth = match_truth(world, boxes)

    bias = calibrate_reference()
    calibrated = measure_boxes(bgr, depth, *K, CAMERA_HEIGHT, "corrected", bias_px=bias)
    print(f"  size bias from the reference box at {len(REFERENCE_POSES)} poses: {bias:.2f} px")

    def errors(bs):
        tr = match_truth(world, bs)
        return {m.id: ((m.length - tr[m.id].size[0]) * 1000, (m.width - tr[m.id].size[1]) * 1000,
                       (m.height - tr[m.id].size[2]) * 1000) for m in bs}

    err = {k: errors(v[0]) for k, v in results.items()}
    err["calibrated"] = errors(calibrated)
    pos_err = []
    for m in calibrated:
        p = optical_to_world(world, np.array([m.center_opt]))[0]
        o = truth[m.id]
        pos_err.append(math.hypot(p[0] - o.x, p[1] - o.y) * 1000)

    print("  id  name  true LxWxH (mm)    measured (calibrated)   err L  err W  err H | silhouette  top_floor")
    rows = []
    for m in calibrated:
        o = truth[m.id]
        eL, eW, eH = err["calibrated"][m.id]
        s, t = err["silhouette"][m.id], err["top_floor"][m.id]
        rows.append((m.id, o.name, o.size, (m.length, m.width, m.height), (eL, eW, eH), s, t,
                     err["corrected"][m.id]))
        print(f"  B{m.id + 1:02d} {o.name}  {o.size[0]*1000:4.0f}x{o.size[1]*1000:4.0f}x{o.size[2]*1000:4.0f}"
              f"   {m.length*1000:6.1f}x{m.width*1000:6.1f}x{m.height*1000:5.0f}   {eL:+5.1f}  {eW:+5.1f}  {eH:+4.0f}"
              f" | {s[0]:+6.1f}/{s[1]:+6.1f}  {t[0]:+5.1f}/{t[1]:+5.1f}")
    for name in ("silhouette", "top_floor", "corrected", "calibrated"):
        e = np.array([v[:2] for v in err[name].values()])
        print(f"  {name:11s}: mean |err| {np.abs(e).mean():6.1f} mm, max |err| {np.abs(e).max():6.1f} mm, "
              f"mean signed {e.mean():+6.1f} mm")
    print(f"  center position error: mean {np.mean(pos_err):.1f} mm, max {np.max(pos_err):.1f} mm")
    print(f"  measuring time (corrected): {results['corrected'][1]:.1f} ms for {len(boxes)} boxes")

    # figure: annotated camera image (calibrated measurement, error against the truth)
    tr = {m.id: truth[m.id].size[:2] for m in calibrated}
    ann = draw_measurements(bgr, calibrated, tr)
    cv2.putText(ann, "verde: cara superior medida   texto: id, LxAxH mm, error L/A mm", (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 20), 2, cv2.LINE_AA)
    cv2.imwrite(str(IMG / "medicion_anotada.png"), ann, [cv2.IMWRITE_PNG_COMPRESSION, 9])
    print(f"  wrote img/medicion_anotada.png ({(IMG / 'medicion_anotada.png').stat().st_size // 1024} KB)")

    # figure: error per box and method
    ids = [m.id for m in calibrated]
    labels = [f"B{i + 1:02d}\n{truth[i].size[2] * 100:.0f}\ncm" for i in ids]
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.6))
    x = np.arange(len(ids))
    wbar = 0.27
    for k, (name, lab, col) in enumerate([("silhouette", "silueta completa, escala del suelo", "#d62728"),
                                          ("top_floor", "cara superior, escala del suelo", "#ff7f0e"),
                                          ("corrected", "cara superior, escala de su profundidad", "#2ca02c")]):
        vals = [np.mean(np.abs(err[name][i][:2])) for i in ids]
        axes[0].bar(x + (k - 1) * wbar, vals, wbar, label=lab, color=col)
    axes[0].set_yscale("log")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, fontsize=8)
    axes[0].set_ylabel("error medio |largo|, |ancho| (mm, escala log)")
    axes[0].set_title("Error de medida por caja con cada método")
    axes[0].legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3)
    axes[0].set_xlabel("caja (y su alto)")
    axes[0].grid(axis="y", alpha=0.3, which="both")
    for k, (name, lab, col) in enumerate([("corrected", "sin calibrar el sesgo", "#2ca02c"),
                                          ("calibrated", f"sesgo calibrado ({bias:.2f} px)",
                                           "#1f77b4")]):
        axes[1].bar(x + (k - 0.5) * 0.38, [err[name][i][0] for i in ids], 0.19, color=col, label=f"largo, {lab}")
        axes[1].bar(x + (k - 0.5) * 0.38 + 0.19, [err[name][i][1] for i in ids], 0.19, color=col, alpha=0.5,
                    label=f"ancho, {lab}")
    axes[1].axhline(0, color="k", lw=0.8)
    axes[1].set_xticks(x + 0.1)
    axes[1].set_xticklabels(labels, fontsize=8)
    axes[1].set_ylabel("error con signo (mm)")
    axes[1].set_title("Método corregido: error con signo antes y después de calibrar")
    axes[1].legend(fontsize=8, ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.16))
    axes[1].set_xlabel("caja (y su alto)")
    axes[1].set_ylim(-6, 9)
    axes[1].grid(axis="y", alpha=0.3)
    save(fig, "error_medida.png")
    return world, calibrated, truth, bias, err


def step_parallax(bias: float):
    """Same 30 x 20 cm box, off center, with growing height: how each method degrades."""
    print("\n[2] Parallax: error versus box height")
    heights = np.round(np.arange(0.05, 0.65, 0.05), 2)
    rows = []
    for h in heights:
        world = load_world()
        world.objects = [o for o in world.objects if o.name == "b01"]
        o = world.objects[0]
        o.x, o.y, o.yaw, o.size = 1.70, 0.90, 0.25, (0.30, 0.20, float(h))
        cam = world.camera
        bgr, depth = render(world)
        row = [h]
        for method in ("silhouette", "top_floor", "corrected"):
            m = measure_boxes(bgr, depth, cam.fx, cam.fy, cam.cx, cam.cy, CAMERA_HEIGHT, method,
                              bias_px=bias if method == "corrected" else 0.0)[0]
            row.append((m.length - 0.30) * 1000)
        rows.append(row)
    rows = np.array(rows)
    theory = (np.array([parallax_factor(CAMERA_HEIGHT, h) for h in heights]) - 1) * 300
    for r, t in zip(rows, theory):
        print(f"  h={r[0]:.2f} m  silhouette {r[1]:+6.1f}  top_floor {r[2]:+6.1f} (theory {t:+6.1f})  "
              f"corrected {r[3]:+5.1f} mm")

    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6), gridspec_kw={"width_ratios": [1, 1.4]})
    ax = axes[0]
    H, h, half = 2.0, 0.6, 0.15
    xc = 0.9
    ax.add_patch(plt.Rectangle((xc - half, 0), 2 * half, h, color="#ff7f0e", alpha=0.8, label="caja (alto h)"))
    ax.plot([-0.2, 1.4], [0, 0], "k", lw=2)
    ax.plot(0, H, "ks", ms=10)
    ax.text(0.05, H, "cámara", va="center")
    for xe in (xc - half, xc + half):
        k = H / (H - h)
        ax.plot([0, xe * k], [H, 0], "--", color="#1f77b4", lw=1)
    ax.annotate("", xy=((xc - half) * H / (H - h), -0.06), xytext=((xc + half) * H / (H - h), -0.06),
                arrowprops=dict(arrowstyle="<->", color="#d62728"))
    ax.text(xc * H / (H - h), -0.17, "lo que mides si supones Z = H", color="#d62728", ha="center", fontsize=9)
    ax.annotate("", xy=(xc - half, h + 0.06), xytext=(xc + half, h + 0.06),
                arrowprops=dict(arrowstyle="<->", color="#2ca02c"))
    ax.text(xc, h + 0.1, "real, a Z = H - h", color="#2ca02c", ha="center", fontsize=9)
    ax.text(-0.15, 1.0, "H = 2 m", rotation=90, va="center")
    ax.set_xlim(-0.2, 1.65)
    ax.set_ylim(-0.25, 2.15)
    ax.set_aspect("equal")
    ax.set_xlabel("distancia horizontal (m)")
    ax.set_ylabel("altura (m)")
    ax.set_title("Paralaje: la cara superior está más cerca y se ve más grande")
    ax.legend(loc="upper right", fontsize=8)

    ax = axes[1]
    ax.plot(rows[:, 0] * 100, rows[:, 1], "o-", color="#d62728", label="silueta completa, escala del suelo")
    ax.plot(rows[:, 0] * 100, rows[:, 2], "s-", color="#ff7f0e", label="cara superior, escala del suelo")
    ax.plot(rows[:, 0] * 100, theory, "k--", lw=1, label="teoría: L·(H/(H-h) - 1)")
    ax.plot(rows[:, 0] * 100, rows[:, 3], "^-", color="#2ca02c", label="cara superior, Z = profundidad medida")
    ax.set_xlabel("alto de la caja h (cm)")
    ax.set_ylabel("error en el largo (mm), caja de 300 mm")
    ax.set_title("Error de medida frente al alto de la caja (caja fuera del centro)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "paralaje.png")
    return rows


# ----------------------------------------------------------------- 2. planning


def plan_figure(ax, result, title, sequence=None, labels=None, arm=None):
    img, view = draw_plan(result.placements if result is not None else [], PALLET, 400, sequence, arm,
                          labels=labels, unplaced_count=len(result.unplaced) if result is not None else 0)
    ax.imshow(img[:, :, ::-1], extent=view)
    ax.set_title(title)
    ax.set_xlabel("x en el palé (m)")
    ax.set_ylabel("y en el palé (m)")


def step_strategies(boxes, truth):
    print("\n[3] Planning the measured boxes with each strategy")
    sizes = [(m.length + SAFETY, m.width + SAFETY) for m in boxes]
    labels = [f"B{m.id + 1:02d}" for m in boxes]
    print(f"  boxes: {len(sizes)}, total area {sum(a * b for a, b in sizes):.3f} m2 "
          f"({sum(a * b for a, b in sizes) / (PALLET[0] * PALLET[1]) * 100:.0f} % of the pallet), "
          f"upper bound {upper_bound(sizes, PALLET) * 100:.0f} %")
    table = {}
    for rot in (True, False):
        for s in STRATEGIES:
            times = []
            for _ in range(5 if s != "random_search" else 1):
                r = plan_pallet(sizes, PALLET, s, rot, MARGIN, ITER, seed=0)
                times.append(r.elapsed_ms)
            r.elapsed_ms = float(np.median(times))
            assert not check_plan(r.placements, PALLET, MARGIN), check_plan(r.placements, PALLET, MARGIN)
            table[(s, rot)] = r
            print(f"  rotation={rot!s:5s} {s:13s} occupancy {r.occupancy * 100:5.1f} %  placed {len(r.placements):2d}"
                  f"  do not fit {len(r.unplaced)}  time {r.elapsed_ms:7.1f} ms  tries {r.tries}")

    fig, axes = plt.subplots(2, 2, figsize=(13, 9.4))
    for ax, s in zip(axes.ravel(), STRATEGIES):
        r = table[(s, True)]
        seq = r.placements                           # numbers = order in which the algorithm placed them
        plan_figure(ax, r, f"{NAMES[s]}\nocupación {r.occupancy * 100:.1f} %, no caben {len(r.unplaced)}, "
                    f"{r.elapsed_ms:.1f} ms", seq, labels)
    fig.suptitle("Mismas 12 cajas medidas, palé 1,20 x 0,80 m, margen 10 mm, rotación permitida.\n"
                 "Número grande: orden en que el algoritmo coloca la caja. Texto pequeño: id de la caja.", y=1.0)
    fig.tight_layout()
    save(fig, "estrategias.png", dpi=80)

    # the chosen plan checked with the TRUE sizes: same centers and orientation
    best = table[("random_search", True)]
    real = []
    for p in best.placements:
        L, W = truth[boxes[p.index].id].size[:2]
        lx, wy = (W, L) if p.rotated else (L, W)
        cx, cy = p.center
        real.append(Placement(p.index, cx - lx / 2, cy - wy / 2, lx, wy, p.rotated))
    problems = check_plan(real, PALLET, 0.0)
    for pr in problems:
        print("   ", pr)
    print(f"  plan built with measured sizes, checked with true sizes: {len(problems)} problems, "
          f"min gap {min_gap(real) * 1000:.1f} mm (planned min gap {min_gap(best.placements) * 1000:.1f} mm)")
    return table, labels


def random_instance(rng, n: int, scale: float = 1.0):
    """n boxes with sides in cm, like a mixed shipment."""
    out = []
    for _ in range(n):
        a = rng.uniform(0.15, 0.50) * scale
        b = rng.uniform(0.10 * scale, min(a, 0.40 * scale))
        out.append((round(a, 2) if scale == 1 else a, round(b, 2) if scale == 1 else b))
    return out


def step_benchmark():
    print("\n[4] Benchmark on 60 random shipments (12 to 24 boxes each), rotation allowed, margin 10 mm")
    rng = np.random.default_rng(6)
    inst = [random_instance(rng, int(rng.integers(12, 25))) for _ in range(60)]
    occ = {s: [] for s in STRATEGIES}
    unp = {s: [] for s in STRATEGIES}
    tms = {s: [] for s in STRATEGIES}
    ub = []
    wins = {s: 0 for s in STRATEGIES}
    for sizes in inst:
        ub.append(upper_bound(sizes, PALLET))
        res = {s: plan_pallet(sizes, PALLET, s, True, MARGIN, 100, seed=0) for s in STRATEGIES}
        best = max(r.occupancy for r in res.values())
        for s, r in res.items():
            occ[s].append(r.occupancy * 100)
            unp[s].append(len(r.unplaced))
            tms[s].append(r.elapsed_ms)
            wins[s] += r.occupancy >= best - 1e-9
    stats = {}
    for s in STRATEGIES:
        stats[s] = (np.mean(occ[s]), np.min(occ[s]), np.mean(unp[s]), np.mean(tms[s]), wins[s])
        print(f"  {s:13s} occupancy mean {stats[s][0]:5.1f} % (min {stats[s][1]:5.1f})  do not fit {stats[s][2]:4.1f}"
              f"  time {stats[s][3]:7.1f} ms  best or tied in {wins[s]}/60")
    print(f"  upper bound mean {np.mean(ub) * 100:.1f} %")

    print("\n[5] Time versus number of boxes (box size scaled so they fill ~110 % of the pallet)")
    ns = [5, 10, 20, 40, 80]
    tvn = {s: [] for s in STRATEGIES}
    for n in ns:
        rng2 = np.random.default_rng(100 + n)
        scale = math.sqrt(1.1 * PALLET[0] * PALLET[1] / (n * 0.3 * 0.2))
        sizes = random_instance(rng2, n, scale=min(scale, 1.5))
        for s in STRATEGIES:
            if s == "random_search" and n > 40:
                tvn[s].append(np.nan)
                continue
            reps = 3 if s != "random_search" else 1
            tvn[s].append(np.median([plan_pallet(sizes, PALLET, s, True, MARGIN, 20, seed=0).elapsed_ms
                                     for _ in range(reps)]))
        print("  n=%3d  " % n + "  ".join(f"{s} {tvn[s][-1]:8.1f} ms" for s in STRATEGIES))

    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
    ax = axes[0]
    data = [occ[s] for s in STRATEGIES]
    ax.boxplot(data, labels=[NAMES[s].replace(" (", "\n(") if s != "random_search" else "búsqueda aleatoria\n(100 órdenes)"
                             for s in STRATEGIES], showmeans=True)
    ax.axhline(np.mean(ub) * 100, color="gray", ls=":", label=f"cota superior media ({np.mean(ub) * 100:.0f} %)")
    ax.set_ylabel("ocupación del palé (%)")
    ax.set_title("60 envíos aleatorios: ocupación por estrategia (triángulo = media)")
    ax.grid(axis="y", alpha=0.3)
    ax.legend(loc="lower right", fontsize=8)
    ax = axes[1]
    for s, mk in zip(STRATEGIES, "osd^"):
        ax.loglog(ns, tvn[s], mk + "-", label=NAMES[s] if s != "random_search" else "búsqueda aleatoria (20 órdenes)")
    nn = np.array(ns, float)
    ax.loglog(nn, tvn["bottom_left"][2] * (nn / 20) ** 2, "k:", lw=1, label="pendiente n² (referencia)")
    ax.set_xlabel("número de cajas n")
    ax.set_ylabel("tiempo de planificación (ms)")
    ax.set_title("Coste frente al número de cajas (escala log-log)")
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=8)
    save(fig, "benchmark.png")
    return stats, ns, tvn


def step_margin(boxes):
    print("\n[6] Effect of the margin between boxes (measured boxes, rotation allowed)")
    sizes = [(m.length + SAFETY, m.width + SAFETY) for m in boxes]
    margins = [0.0, 0.005, 0.01, 0.02, 0.03, 0.05]
    res = {s: [] for s in STRATEGIES}
    for g in margins:
        for s in STRATEGIES:
            r = plan_pallet(sizes, PALLET, s, True, g, ITER, seed=0)
            res[s].append((r.occupancy * 100, len(r.unplaced)))
        print(f"  margin {g * 1000:3.0f} mm  " + "  ".join(f"{s} {res[s][-1][0]:5.1f}% ({res[s][-1][1]})"
                                                       for s in STRATEGIES))
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    for s, mk in zip(STRATEGIES, "osd^"):
        ax.plot([g * 1000 for g in margins], [v[0] for v in res[s]], mk + "-", label=NAMES[s])
    ax.set_xlabel("margen mínimo entre cajas (mm)")
    ax.set_ylabel("ocupación del palé (%)")
    ax.set_title("Más margen, menos ocupación (12 cajas medidas)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, "margen.png")
    return res


def step_sequence(table, labels):
    print("\n[7] Order for the arm")
    r = table[("random_search", True)]
    planner_order = list(r.placements)
    far_first = arm_sequence(r.placements, ARM)
    near_first = far_first[::-1]
    out = {}
    for name, seq in (("planner order", planner_order), ("far first", far_first), ("near first", near_first)):
        out[name] = approach_conflicts(seq, ARM)
        print(f"  {name:13s}: {out[name]} placements with a placed box between the arm and the target")

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2))
    for ax, (title, seq) in zip(axes, ((f"orden del planificador: {out['planner order']} aproximaciones "
                                        f"bloqueadas", planner_order),
                                       (f"la más lejana primero: {out['far first']} aproximaciones bloqueadas",
                                        far_first))):
        plan_figure(ax, r, title, seq, labels, ARM)
        for k, p in enumerate(seq):
            blocked = any(_segment_hits_rect(ARM, p.center, q.rect) for q in seq[:k])
            ax.plot([ARM[0], p.center[0]], [ARM[1], p.center[1]], color="#d62728" if blocked else "#999999",
                    lw=2 if blocked else 0.8, ls="-" if blocked else ":")
    fig.suptitle("Secuencia de colocación con el brazo delante del palé. Número = paso. "
                 "Línea roja: el camino del brazo cruza una caja ya colocada.", y=1.0)
    fig.tight_layout()
    save(fig, "secuencia_brazo.png", dpi=85)

    # GIF: the pallet filling up in the far-first order
    tmp = Path(tempfile.mkdtemp(prefix="p06_frames_"))
    try:
        for k in range(len(far_first) + 1):
            img, _ = draw_plan(far_first[:k], PALLET, 400, far_first[:k], ARM, labels=labels)
            cv2.putText(img, f"paso {k}/{len(far_first)}  (primero lo mas lejano al brazo)", (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (30, 30, 30), 1, cv2.LINE_AA)
            for rep in range(6 if k < len(far_first) else 20):
                cv2.imwrite(str(tmp / f"{k * 20 + rep:04d}.png"), img)
        frames = sorted(tmp.glob("*.png"))
        for i, f in enumerate(frames):
            f.rename(tmp / f"f{i:04d}.png")
        gif = IMG / "colocacion.gif"
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-framerate", "10", "-i", str(tmp / "f%04d.png"),
                        "-vf", "fps=10,scale=480:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96[p];"
                        "[s1][p]paletteuse=dither=bayer", str(gif)], check=True)
        print(f"  wrote img/colocacion.gif ({gif.stat().st_size // 1024} KB)")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return out, far_first


def step_main_figure(world, boxes, truth, table, labels, far_first):
    bgr, _ = render(world)
    ann = draw_measurements(bgr, boxes)
    r = table[("random_search", True)]
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.9), gridspec_kw={"width_ratios": [1.15, 1]})
    axes[0].imshow(ann[:, :, ::-1])
    axes[0].set_title("1. Cámara cenital: cada caja medida (id, largo x ancho x alto en mm)")
    axes[0].axis("off")
    plan_figure(axes[1], r, f"2. Plan en el palé: ocupación {r.occupancy * 100:.1f} %, "
                f"{len(r.placements)} de {len(boxes)} cajas.\nNúmero = paso del brazo (la más lejana primero)",
                far_first, labels, ARM)
    fig.tight_layout()
    save(fig, "principal.png", dpi=115)


def main():
    IMG.mkdir(exist_ok=True)
    t0 = time.time()
    world, boxes, truth, bias, _ = step_measure()
    step_parallax(bias)
    table, labels = step_strategies(boxes, truth)
    step_benchmark()
    step_margin(boxes)
    _, far_first = step_sequence(table, labels)
    step_main_figure(world, boxes, truth, table, labels, far_first)
    print(f"\nDone in {time.time() - t0:.1f} s")


if __name__ == "__main__":
    main()
