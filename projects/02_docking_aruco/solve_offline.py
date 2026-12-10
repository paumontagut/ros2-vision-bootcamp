"""Project 02, docking to an ArUco marker, run end to end without ROS.

Closed loop with the simulator core: render -> detect -> PnP -> odom -> filter ->
state machine -> (v, w) -> robot. Generates every figure of the README in img/.

    python3 projects/02_docking_aruco/solve_offline.py

Deterministic: the simulator has no noise here and there is no randomness.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")       # small arrays: threads only add overhead
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import cv2
import numpy as np
import yaml

cv2.setNumThreads(1)
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PKG = ROOT / "pipeline_ws" / "src" / "projects" / "bootcamp_p02_docking"
for p in (ROOT / "snippets", ROOT / "pipeline_ws" / "src" / "bootcamp_sim", PKG):
    sys.path.insert(0, str(p))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrow, Polygon, Rectangle  # noqa: E402

from bootcamp_p02_docking.logic import (  # noqa: E402
    DockingLogic, DockingParams, MarkerFilter, Pose2D, T_base_optical, T_from_pose2d, detect_markers,
    direct_command, docking_errors, draw_debug, marker_in_odom, select_target, standoff_goal)
from bootcamp_sim.sim_core import box_corners, render, top_view, world_from_dict  # noqa: E402

WORLD_FILE = PKG / "worlds" / "docking.yaml"
IMG = HERE / "img"
DT = 0.025            # physics step (40 Hz)
CAM_EVERY = 3         # camera at 13.3 Hz
CTRL_EVERY = 2        # control at 20 Hz
EXTENT = (-0.8, 5.0, -3.0, 3.0)

CASES = {             # name: (x, y, yaw in degrees). The dock is out of the image at t = 0 in all of them.
    "A": (0.5, 0.0, 180.0),
    "B": (1.0, -1.8, -90.0),
    "C": (1.5, 1.8, 20.0),
    "D": (2.8, -1.8, -90.0),
    "E": (0.0, 1.5, 135.0),
    "F": (3.0, -1.6, 0.0),
}
OCCLUSION = (9.0, 15.0)   # case G = case A with the dock hidden in this time window


def load_world():
    with open(WORLD_FILE) as f:
        return world_from_dict(yaml.safe_load(f))


@dataclass
class Run:
    """Everything logged during one closed loop run."""

    name: str
    t: list = field(default_factory=list)
    state: list = field(default_factory=list)
    pose: list = field(default_factory=list)       # (x, y, yaw) at each control step
    cmd: list = field(default_factory=list)        # (v, w)
    goal: list = field(default_factory=list)       # (x, y) or None
    meas_t: list = field(default_factory=list)     # raw target measurements in odom
    meas: list = field(default_factory=list)       # (x, y, yaw, range)
    filt: list = field(default_factory=list)       # filtered (x, y, yaw) after each measurement
    frames: list = field(default_factory=list)     # (t, composite image) when recording
    snapshots: dict = field(default_factory=dict)  # name -> debug image
    events: list = field(default_factory=list)
    final: dict = field(default_factory=dict)
    final_state: str = ""
    duration: float = 0.0
    world: object = None


def run_case(name: str, start, strategy: str = "dock", hide=None, record: bool = False,
             max_time: float = 90.0) -> Run:
    """One closed loop run. strategy: "dock" (state machine) or "direct" (naive, for comparison)."""
    world = load_world()
    r = world.robot
    r.x, r.y, r.yaw = start[0], start[1], math.radians(start[2])
    r.trail = []
    dock = world.find("dock")
    gt = Pose2D(dock.x, dock.y, dock.yaw)
    cam = world.camera
    K = cam.K
    T_bo = T_base_optical(cam.mount_x, cam.mount_y, cam.mount_z, cam.pitch)
    params = DockingParams(mount_x=cam.mount_x, half_fov=math.atan2(cam.width / 2, cam.fx))
    logic = DockingLogic(params)
    direct_filter, direct_done = MarkerFilter(params.ema_alpha, params.gate), False
    run = Run(name)
    pending, state, info = None, "SEARCH", ""
    last_debug = None
    stop_at = None

    for k in range(int(max_time / DT)):
        t = k * DT
        robot = Pose2D(r.x, r.y, r.yaw)
        if k % CAM_EVERY == 0:
            hidden = hide is not None and hide[0] <= t < hide[1]
            objects = world.objects
            if hidden:      # occlusion: the simulator cannot do it, so we remove the marker here
                world.objects = [o for o in objects if o.name != "dock"]
            bgr, _ = render(world)
            world.objects = objects
            dets = detect_markers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), K, None, params.marker_size)
            target, ignored = select_target(dets, params.target_id, params.min_side_px)
            if target is not None:
                # Same chain TF does in ROS: odom <- base_link <- camera_link <- camera_optical_frame <- marker
                T_odom_opt = T_from_pose2d(robot) @ T_bo
                pending = marker_in_odom(T_odom_opt, target.rvec, target.tvec, target.side_px)
                run.meas_t.append(t)
                run.meas.append((pending.x, pending.y, pending.yaw, pending.range_m))
            last_debug = draw_debug(bgr, target, ignored, K, None, params.marker_size, state, info)
            if hidden:
                cv2.putText(last_debug, "estacion oculta (oclusion)", (8, 466), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (0, 0, 220), 2)
            if record and (k // CAM_EVERY) % 2 == 0:
                run.frames.append((t, composite(world, last_debug, logic.goal)))
            if target is not None and ignored and "both" not in run.snapshots:
                run.snapshots["both"] = last_debug
            if ignored and target is None and "distractor_only" not in run.snapshots:
                run.snapshots["distractor_only"] = last_debug
            if (state == "APPROACH" and "approach" not in run.snapshots and target is not None
                    and np.linalg.norm(target.tvec) < 1.4):
                run.snapshots["approach"] = last_debug
                run.snapshots["approach_top"] = composite(world, last_debug, logic.goal)

        if k % CTRL_EVERY == 0:
            if strategy == "dock":
                out = logic.step(t, robot, pending)
                state, info, v, w = out.state, out.info, out.v, out.w
                goal = out.goal
                if out.marker is not None and pending is not None:
                    run.filt.append((out.marker.x, out.marker.y, out.marker.yaw))
            else:
                if pending is not None:
                    direct_filter.update(pending)
                m = direct_filter.pose()
                if m is None:
                    v, w, state, info = 0.0, params.search_speed, "SEARCH", "turning"
                elif not direct_done:
                    v, w, direct_done = direct_command(robot, m, params.standoff)
                    state, info = ("DONE", "0.40 m from the marker") if direct_done else ("APPROACH", "straight at it")
                else:
                    v, w = 0.0, 0.0
                goal = None
            pending = None
            r.command(v, w)
            run.t.append(t)
            run.state.append(state)
            run.pose.append((r.x, r.y, r.yaw))
            run.cmd.append((v, w))
            run.goal.append(None if goal is None else (goal.x, goal.y))
            if state in ("DONE", "FAILED") and stop_at is None:
                stop_at = t + 1.0          # keep rendering 1 s so the last frames show the result
            if stop_at is not None and t >= stop_at:
                break
        world.step(DT)

    run.snapshots["final"] = last_debug
    run.final_state = state
    run.duration = run.t[[i for i, s in enumerate(run.state) if s in ("DONE", "FAILED")][0]] \
        if state in ("DONE", "FAILED") else run.t[-1]
    run.final = docking_errors(Pose2D(r.x, r.y, r.yaw), gt, params.standoff)
    run.events = logic.events
    run.world = world
    return run


def composite(world, debug_bgr, goal) -> np.ndarray:
    """Top view (left) and camera debug view (right), same height."""
    extra = [] if goal is None else [(goal.x, goal.y, (200, 0, 200), "objetivo")]
    top = top_view(world, extent=EXTENT, px_per_m=80, extra_points=extra)
    h = 360
    top = cv2.resize(top, (int(top.shape[1] * h / top.shape[0]), h), interpolation=cv2.INTER_AREA)
    cam = cv2.resize(debug_bgr, (480, h), interpolation=cv2.INTER_AREA)
    return np.hstack([top, np.full((h, 6, 3), 255, np.uint8), cam])


# ----------------------------------------------------------------- figure helpers


def draw_world(ax, world, zoom=None):
    """Walls, markers with their normal, standoff point. Matplotlib, odom axes in meters."""
    for o in world.objects:
        if o.kind == "box":
            ax.add_patch(Polygon(box_corners(o)[:4, :2], closed=True, color="0.55"))
    for o in world.objects:
        if o.kind != "aruco":
            continue
        dock = o.name == "dock"
        c, s = math.cos(o.yaw), math.sin(o.yaw)
        h = o.size[0] / 2
        ax.plot([o.x + s * h, o.x - s * h], [o.y - c * h, o.y + c * h], color="k" if dock else "0.3", lw=4)
        ax.add_patch(FancyArrow(o.x, o.y, 0.3 * c, 0.3 * s, width=0.01, head_width=0.06, color="k"))
        label = f"id {o.marker_id} (estación)" if dock else f"id {o.marker_id} (distractor)"
        ax.text(o.x + 0.35 * c - 0.1, o.y + 0.35 * s + 0.12, label, fontsize=9, ha="right" if c < 0 else "left",
                clip_on=True)
        if dock:
            g = standoff_goal(Pose2D(o.x, o.y, o.yaw), 0.40)
            ax.plot(g.x, g.y, "o", mfc="none", mec="tab:green", ms=10, mew=2, label="punto de standoff (0,40 m)")
    if zoom:
        ax.set_xlim(zoom[0], zoom[1])
        ax.set_ylim(zoom[2], zoom[3])
    else:
        ax.set_xlim(EXTENT[0], EXTENT[1])
        ax.set_ylim(EXTENT[2], EXTENT[3])
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x odom (m)")
    ax.set_ylabel("y odom (m)")


def robot_patch(ax, x, y, yaw, color, size=0.18, alpha=1.0):
    tri = np.array([[size, 0], [-0.6 * size, 0.55 * size], [-0.6 * size, -0.55 * size]])
    c, s = math.cos(yaw), math.sin(yaw)
    pts = tri @ np.array([[c, s], [-s, c]]) + [x, y]
    ax.add_patch(Polygon(pts, closed=True, color=color, alpha=alpha))


STATE_MPL = {"SEARCH": "#f5a623", "APPROACH": "#1f77b4", "ALIGN": "#c03ac0", "DONE": "#2ca02c", "FAILED": "#d62728"}


def shade_states(ax, run: Run, labels: bool = True):
    """Background bands colored by state."""
    t, st = run.t, run.state
    i0 = 0
    seen = set()
    for i in range(1, len(t) + 1):
        if i == len(t) or st[i] != st[i0]:
            lab = st[i0] if labels and st[i0] not in seen else None
            seen.add(st[i0])
            ax.axvspan(t[i0], t[min(i, len(t) - 1)], color=STATE_MPL[st[i0]], alpha=0.15, lw=0, label=lab)
            i0 = i


def save(fig, name):
    fig.savefig(IMG / name, dpi=100, bbox_inches="tight")
    plt.close(fig)


# ----------------------------------------------------------------- figures


def fig_world(runs):
    fig, ax = plt.subplots(figsize=(7.5, 7.2))
    world = load_world()
    draw_world(ax, world)
    for name, (x, y, yaw) in CASES.items():
        robot_patch(ax, x, y, math.radians(yaw), "tab:purple")
        ax.text(x + 0.12, y - 0.28, name, fontsize=12, weight="bold", color="tab:purple")
    ax.set_title("Mundo docking.yaml: estación (id 7), distractores y poses iniciales A a F")
    ax.legend(loc="lower left", fontsize=9)
    save(fig, "world_cases.png")


def fig_detection(run_f: Run):
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    for ax, key, title in ((axs[0], "distractor_only", "t = 0: solo se ve el id 3 (ignorado), sigue en SEARCH"),
                           (axs[1], "both", "El id 7 aparece: pose PnP (ejes) y el id 3 sigue ignorado")):
        ax.imshow(cv2.cvtColor(run_f.snapshots[key], cv2.COLOR_BGR2RGB))
        ax.set_title(title, fontsize=11)
        ax.axis("off")
    fig.suptitle("Caso F: detección, PnP y rechazo de ids equivocados (imagen de debug del nodo)", fontsize=12)
    fig.tight_layout()
    save(fig, "detection.png")


def fig_filter(run: Run, world):
    dock = world.find("dock")
    mt = np.array(run.meas_t)
    m = np.array(run.meas)
    f = np.array(run.filt)
    n = min(len(m), len(f))
    mt, m, f = mt[:n], m[:n], f[:n]

    def pos_err(a):
        return np.hypot(a[:, 0] - dock.x, a[:, 1] - dock.y) * 100

    def yaw_err(a):
        return np.degrees(np.abs((a[:, 2] - dock.yaw + np.pi) % (2 * np.pi) - np.pi))

    fig, axs = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True)
    axs[0].plot(mt, m[:, 3], ".-", color="0.3", ms=3)
    axs[0].set_ylabel("distancia cámara\na marcador (m)")
    axs[1].plot(mt, pos_err(m), ".", color="tab:orange", ms=4, label="medida cruda (PnP de un frame)")
    axs[1].plot(mt, pos_err(f), "-", color="tab:blue", lw=2, label="filtrada (EMA alpha 0,3)")
    axs[1].set_ylabel("error de posición\nen odom (cm)")
    axs[2].plot(mt, yaw_err(m), ".", color="tab:orange", ms=4, label="medida cruda")
    axs[2].plot(mt, yaw_err(f), "-", color="tab:blue", lw=2, label="filtrada")
    axs[2].set_ylabel("error de orientación\nde la normal (°)")
    axs[2].set_xlabel("tiempo (s)")
    for ax in axs[1:]:
        ax.legend(fontsize=9)
    for ax in axs:
        ax.grid(alpha=0.3)
    axs[0].set_title("Caso A: pose del marcador en odom contra la verdad del simulador (solo frames con el id 7)")
    fig.tight_layout()
    save(fig, "pose_filter.png")


def fig_direct_vs_standoff(direct: Run, dock_run: Run):
    fig = plt.figure(figsize=(12, 9.6))
    zoom = (2.4, 4.8, -2.1, 1.2)
    for col, (run, title) in enumerate(((direct, "Ir directo al marcador y parar a 0,40 m"),
                                        (dock_run, "Ir al punto de standoff y luego alinear"))):
        ax = fig.add_subplot(2, 2, col + 1)
        draw_world(ax, run.world, zoom=zoom)
        p = np.array(run.pose)
        ax.plot(p[:, 0], p[:, 1], color="tab:purple", lw=2, label="trayectoria")
        robot_patch(ax, *p[0], "0.6", alpha=0.6)
        robot_patch(ax, *p[-1], "tab:purple")
        dock = run.world.find("dock")
        ax.plot([dock.x, dock.x - 2.0], [dock.y, dock.y], "--", color="tab:green", lw=1, label="normal del marcador")
        e = run.final
        ax.set_title(f"{title}\nfinal: lateral {e['lateral'] * 100:+.1f} cm, "
                     f"yaw {math.degrees(e['yaw']):+.1f}°", fontsize=11)
        ax.legend(loc="lower right", fontsize=8)
        ax2 = fig.add_subplot(2, 2, col + 3)
        ax2.imshow(cv2.cvtColor(run.snapshots["final"], cv2.COLOR_BGR2RGB))
        ax2.set_title("Vista de la cámara al terminar", fontsize=11)
        ax2.axis("off")
    fig.suptitle("Por qué no ir directo: llegas a 0,40 m pero de lado y torcido (caso D)", fontsize=13)
    fig.tight_layout()
    save(fig, "direct_vs_standoff.png")


def fig_timeseries(run: Run, name: str, title: str, hide=None):
    t = np.array(run.t)
    p = np.array(run.pose)
    c = np.array(run.cmd)
    dock = run.world.find("dock")
    errs = [docking_errors(Pose2D(*q), Pose2D(dock.x, dock.y, dock.yaw), 0.40) for q in p]
    fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axs[0].plot(t, [e["distance"] for e in errs], color="k", lw=2, label="distancia al plano del marcador")
    axs[0].plot(t, [e["lateral"] for e in errs], color="tab:blue", lw=1.5, label="desvío lateral de la normal")
    axs[0].axhline(0.40, color="tab:green", ls="--", lw=1, label="objetivo 0,40 m")
    axs[0].set_ylabel("metros")
    axs[1].plot(t, [math.degrees(e["yaw"]) for e in errs], color="tab:red", lw=2,
                label="error angular (rumbo menos rumbo de frente al marcador)")
    axs[1].axhline(0, color="0.4", lw=1)
    axs[1].set_yscale("symlog", linthresh=2.0)
    axs[1].set_ylabel("grados (escala symlog,\nlineal entre -2 y 2)")
    e = run.final
    axs[0].text(0.01, 0.06, f"final: distancia {e['distance']:.3f} m, lateral {e['lateral'] * 100:+.1f} cm",
                transform=axs[0].transAxes, fontsize=10, bbox=dict(fc="white", ec="0.7"))
    axs[1].text(0.01, 0.06, f"final: {math.degrees(e['yaw']):+.2f}°", transform=axs[1].transAxes,
                fontsize=10, bbox=dict(fc="white", ec="0.7"))
    axs[2].plot(t, c[:, 0], color="tab:blue", label="v (m/s)")
    axs[2].plot(t, c[:, 1], color="tab:orange", label="w (rad/s)")
    axs[2].set_ylabel("cmd_vel")
    axs[2].set_xlabel("tiempo (s)")
    for i, ax in enumerate(axs):
        shade_states(ax, run, labels=(i == 2))
        if hide is not None:
            ax.axvspan(*hide, fill=False, hatch="//", ec="0.3", lw=0)
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=8, loc="upper right")
    axs[1].legend(fontsize=8, loc="upper right")
    axs[2].legend(fontsize=8, loc="lower left", ncol=6)
    axs[0].set_title(title)
    fig.tight_layout()
    save(fig, name)


def fig_cases(runs):
    fig, axs = plt.subplots(1, 2, figsize=(13, 6.2), gridspec_kw={"width_ratios": [1.15, 1]})
    world = load_world()
    draw_world(axs[0], world)
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    dock = world.find("dock")
    goal = standoff_goal(Pose2D(dock.x, dock.y, dock.yaw), 0.40)
    for i, (name, run) in enumerate(runs.items()):
        p = np.array(run.pose)
        axs[0].plot(p[:, 0], p[:, 1], color=colors[i], lw=1.8, label=name)
        robot_patch(axs[0], *p[0], colors[i], alpha=0.5)
        # zoom: final position relative to the ideal standoff point, in cm
        e = run.final
        axs[1].plot(e["lateral"] * 100, e["along"] * 100, "o", color=colors[i], ms=9, label=name)
        ang = e["yaw"]
        axs[1].annotate("", xy=(e["lateral"] * 100 - 0.8 * math.sin(ang), e["along"] * 100 - 0.8 * math.cos(ang)),
                        xytext=(e["lateral"] * 100, e["along"] * 100),
                        arrowprops=dict(arrowstyle="->", color=colors[i]))
    axs[0].plot(goal.x, goal.y, "o", mfc="none", mec="tab:green", ms=10, mew=2)
    axs[0].set_title("Trayectorias de los 7 casos (G = A con oclusión)")
    axs[0].legend(fontsize=8, loc="lower left", ncol=2)
    axs[1].axhline(0, color="0.5", lw=1)
    axs[1].axvline(0, color="0.5", lw=1)
    axs[1].set_xlim(-2, 2)
    axs[1].set_ylim(-2, 2)
    axs[1].set_aspect("equal")
    axs[1].grid(alpha=0.3)
    axs[1].set_xlabel("error lateral (cm)")
    axs[1].set_ylabel("error de distancia (cm, + = demasiado lejos)")
    axs[1].set_title("Pose final respecto al punto ideal (verdad del simulador)\nla flecha indica hacia dónde mira")
    axs[1].legend(fontsize=8, loc="upper right")
    fig.tight_layout()
    save(fig, "cases.png")


def fig_hero(run: Run):
    img = run.snapshots["approach_top"]
    cv2.imwrite(str(IMG / "hero.png"), img)


def make_gif(run: Run):
    tmp = Path(tempfile.mkdtemp(prefix="p02_frames_"))
    try:
        frames = run.frames[::2]
        for i, (_, im) in enumerate(frames):
            cv2.imwrite(str(tmp / f"{i:04d}.png"), im)
        for j in range(15):   # hold the last frame 1.5 s
            cv2.imwrite(str(tmp / f"{len(frames) + j:04d}.png"), frames[-1][1])
        cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", "10", "-i", str(tmp / "%04d.png"), "-vf",
               "fps=10,scale=640:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96[p];"
               "[s1][p]paletteuse=dither=bayer", str(IMG / "docking.gif")]
        subprocess.run(cmd, check=True)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ----------------------------------------------------------------- main


def main():
    IMG.mkdir(exist_ok=True)
    runs = {}
    for name, start in CASES.items():
        runs[name] = run_case(name, start, record=(name == "A"))
    runs["G"] = run_case("G", CASES["A"], hide=OCCLUSION)
    direct = run_case("D direct", CASES["D"], strategy="direct")

    print("| Caso | Inicio (x, y, yaw) | Estado final | Tiempo (s) | Distancia al plano (m) | "
          "Error distancia (cm) | Error lateral (cm) | Error angular (°) | Vueltas a SEARCH | Replans |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    all_runs = dict(runs)
    all_runs["D directo"] = direct
    for name, run in all_runs.items():
        start = CASES["A"] if name == "G" else CASES[name[0]]
        e = run.final
        n_search = sum(1 for ev in run.events if ev[2] == "SEARCH")
        n_replan = sum(1 for ev in run.events if "replan" in ev[3])
        label = name + (" (oclusión)" if name == "G" else "")
        print(f"| {label} | ({start[0]:.1f}, {start[1]:.1f}, {start[2]:.0f}°) | {run.final_state} | "
              f"{run.duration:.1f} | {e['distance']:.3f} | {e['along'] * 100:+.1f} | {e['lateral'] * 100:+.1f} | "
              f"{math.degrees(e['yaw']):+.1f} | {n_search} | {n_replan} |")
    ok = [r for n, r in runs.items() if r.final_state == "DONE"]
    pos = np.array([r.final["position"] for r in ok]) * 100
    yaw = np.abs([math.degrees(r.final["yaw"]) for r in ok])
    print(f"\ndocked {len(ok)}/{len(runs)}  position error mean {pos.mean():.2f} cm max {pos.max():.2f} cm  "
          f"yaw error mean {yaw.mean():.2f} deg max {yaw.max():.2f} deg")
    for name in ("A", "G"):
        print(f"\nevents {name}:")
        for ev in runs[name].events:
            print(f"  t={ev[0]:5.2f}  {ev[1]:>8} -> {ev[2]:<8} {ev[3]}")

    fig_world(runs)
    fig_detection(runs["F"])
    fig_filter(runs["A"], runs["A"].world)
    fig_direct_vs_standoff(direct, runs["D"])
    fig_timeseries(runs["A"], "timeseries.png", "Caso A: distancia y error angular contra la verdad del simulador")
    fig_timeseries(runs["G"], "occlusion.png",
                   f"Caso G: el marcador desaparece entre t = {OCCLUSION[0]:.0f} y {OCCLUSION[1]:.0f} s (rayado)",
                   hide=OCCLUSION)
    fig_cases(runs)
    fig_hero(runs["A"])
    make_gif(runs["A"])
    print(f"\nfigures in {IMG}")


if __name__ == "__main__":
    main()
