"""Project 03 without ROS: follow a red box at 1.0 m in the simulator and make every figure.

    python3 projects/03_seguidor_visual/solve_offline.py

Closed loop: sim_core renders the camera, logic.perceive() finds the target,
logic.FollowerCore decides (v, w), the simulated robot moves. Same logic as the
ROS node. Deterministic (no random noise unless NOISE > 0, with fixed seeds).
Writes PNG figures and one GIF into img/ and prints the metrics table.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent.parent / "pipeline_ws" / "src"
for p in ("bootcamp_pipeline", "bootcamp_sim", "projects/bootcamp_p03_follower"):
    sys.path.insert(0, str(SRC / p))

os.environ.setdefault("OMP_NUM_THREADS", "1")       # tiny matrices: BLAS threads only add overhead
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import cv2  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from bootcamp_pipeline.vision import color_mask  # noqa: E402
from bootcamp_sim.sim_core import project, render, top_view, world_from_dict, world_to_optical  # noqa: E402

from bootcamp_p03_follower.logic import (  # noqa: E402
    PREDICT, CameraModel, FollowerConfig, FollowerCore, TargetSpec, camera_in_odom, draw_debug, perceive)

WORLD = SRC / "projects" / "bootcamp_p03_follower" / "worlds" / "follow.yaml"
IMG = HERE / "img"
FRAMES = HERE / "frames_tmp"
DT_PHYS = 1.0 / 45.0          # physics step; the camera renders every 3 steps (15 Hz, like sim_world)
DURATION = 42.0               # s, a bit more than one lap of the target (about 40 s)
NOISE = 3.0                   # pixel noise of the color image (std, 0-255)
EXTENT = (-1.0, 5.5, -1.5, 4.0)
STATE_CODE = {"SEARCH": 0, "STOP": 1, "HOLD": 2, "PREDICT": 3, "TRACK": 4}


def load_world():
    with open(WORLD) as f:
        return world_from_dict(yaml.safe_load(f))


def camera_model(world) -> CameraModel:
    c = world.camera
    return CameraModel(width=c.width, height=c.height, fx=c.fx, fy=c.fy, cx=c.cx, cy=c.cy,
                       mount_x=c.mount_x, mount_z=c.mount_z, pitch=c.pitch)


def true_u_err(world, target) -> float:
    """Ground truth lateral error (px): projection of the target center minus image center."""
    po = world_to_optical(world, np.array([[target.x, target.y, target.size[2] / 2]]))
    if po[0, 2] <= 0.05:
        return float("nan")
    return float(project(world, po)[0, 0] - world.camera.cx)


def run_episode(cfg: FollowerConfig, mode: str = "depth", policy: str = "nearest", colors=("red",),
                duration: float = DURATION, frames_window=None) -> dict:
    """One closed loop run. Returns a log of arrays and, if asked, frames for the GIF."""
    world = load_world()
    cam = camera_model(world)
    spec = TargetSpec(colors=tuple(colors))
    core = FollowerCore(cfg, cam, spec)
    target, distractor = world.find("target"), world.find("distractor")
    log = {k: [] for k in ("t", "rx", "ry", "tx", "ty", "d_true", "u_true", "d_h", "d_a", "d_d", "d_used",
                           "state", "v", "w", "px", "py", "wrong")}
    frames = []
    for k in range(int(duration / DT_PHYS)):
        if k % 3 == 0:
            t, r = world.time, world.robot
            pose = (r.x, r.y, r.yaw)
            bgr, depth = render(world, noise=NOISE, seed=k)
            pu = core.predicted_u(t, pose) if policy == "nearest" else None
            obs = perceive(bgr, depth, cam, spec, mode, policy=policy, predicted_u=pu)
            core.on_frame(obs, t, pose)
            cmd = core.command(t, pose)
            r.command(cmd.v, cmd.w)
            ccx, ccy = camera_in_odom(pose, cam)
            u_true = true_u_err(world, target)
            # following the wrong object: the chosen blob is closer (in px) to the distractor
            wrong = False
            if obs is not None:
                pd = world_to_optical(world, np.array([[distractor.x, distractor.y, 0.5]]))
                if pd[0, 2] > 0.05:
                    ud = project(world, pd)[0, 0] - cam.cx
                    wrong = abs(obs.u_err - ud) < abs(obs.u_err - u_true) if not math.isnan(u_true) else True
            pred = cmd.predicted if cmd.predicted is not None else (np.nan, np.nan)
            for key, val in (("t", t), ("rx", r.x), ("ry", r.y), ("tx", target.x), ("ty", target.y),
                             ("d_true", math.hypot(target.x - ccx, target.y - ccy)), ("u_true", u_true),
                             ("d_h", obs.d_height if obs else np.nan), ("d_a", obs.d_area if obs else np.nan),
                             ("d_d", obs.d_depth if obs and obs.d_depth else np.nan),
                             ("d_used", obs.distance if obs else np.nan), ("state", STATE_CODE[cmd.state]),
                             ("v", cmd.v), ("w", cmd.w), ("px", pred[0]), ("py", pred[1]), ("wrong", wrong)):
                log[key].append(val)
            if frames_window and frames_window[0] <= t <= frames_window[1]:
                dbg = draw_debug(bgr, obs, cmd, cam, pu if cmd.state == PREDICT else None, cfg.goal_distance)
                extra = [(pred[0], pred[1], (255, 140, 0), "Kalman")] if cmd.state == PREDICT else None
                frames.append(compose(dbg, top_view(world, extent=EXTENT, px_per_m=80, extra_points=extra)))
        world.step(DT_PHYS)
    out = {k: np.array(v, float) for k, v in log.items()}
    out["losses"], out["frames"], out["world"] = core.losses, frames, world
    return out


def compose(debug_bgr: np.ndarray, top_bgr: np.ndarray) -> np.ndarray:
    """Camera debug image and top view side by side, same height."""
    h = debug_bgr.shape[0]
    top = cv2.resize(top_bgr, (int(top_bgr.shape[1] * h / top_bgr.shape[0]), h))
    return np.hstack([debug_bgr, top])


def metrics(log: dict) -> dict:
    """Mean errors against the truth, losses, time without target and on the distractor.

    The first 0.5 s are left out of the times: the follower starts in SEARCH
    and needs confirm_frames detections before TRACK.
    """
    w = log["w"]
    late = log["t"] >= 0.5
    return {"dist": float(np.nanmean(np.abs(log["d_true"] - 1.0))),
            "lat": float(np.nanmean(np.abs(log["u_true"]))),
            "losses": int(log["losses"]),
            "lost_s": float(np.sum(late & (log["state"] <= STATE_CODE["STOP"])) / 15.0),
            "wrong_s": float(np.sum(late & (log["wrong"] > 0)) / 15.0),
            "flips": int(np.sum(np.sign(w[1:]) * np.sign(w[:-1]) < 0))}


# ----------------------------------------------------------------- figures


def save(fig, name: str):
    fig.savefig(IMG / name, dpi=90, bbox_inches="tight")
    plt.close(fig)


def fig_turn_sign():
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 4.2))
    a.set_title("Imagen (frame óptico): u crece hacia la derecha")
    a.add_patch(plt.Rectangle((0, 0), 640, 480, fill=False, lw=2))
    a.add_patch(plt.Rectangle((430, 150), 90, 140, color="#c0302a"))
    a.axvline(320, color="gray", ls="--")
    a.annotate("", xy=(475, 220), xytext=(320, 220), arrowprops=dict(arrowstyle="->", lw=2, color="#e0a000"))
    a.text(30, 120, "error = u - cx = 475 - 320 = +155 px", fontsize=10)
    a.text(250, 460, "cx = 320", color="gray")
    a.set_xlim(-10, 650)
    a.set_ylim(490, -10)
    a.set_xlabel("u (px)")
    a.set_ylabel("v (px)")
    b.set_title("base_link visto desde arriba (REP 103)")
    b.annotate("", xy=(0, 1.0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=2, color="red"))
    b.annotate("", xy=(0.6, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="->", lw=2, color="green"))
    b.text(0.08, 1.05, "x (delante)", color="red")
    b.text(0.85, 0.06, "y (izquierda)", color="green")
    b.add_patch(plt.Rectangle((-0.46, 0.8), 0.18, 0.14, color="#c0302a"))
    b.text(-0.2, 1.0, "objetivo: y < 0", fontsize=10)
    b.annotate("", xy=(-0.3, 0.3), xytext=(0.05, 0.45),
               arrowprops=dict(arrowstyle="->", lw=2, color="#1f6fb4", connectionstyle="arc3,rad=-0.4"))
    b.text(-0.12, 0.1, "angular.z < 0\n(horario: gira a la derecha)", color="#1f6fb4", fontsize=10)
    b.set_xlim(-0.9, 0.9)
    b.set_ylim(-0.2, 1.25)
    b.set_aspect("equal")
    b.invert_xaxis()
    b.set_xlabel("y (m), positivo a la izquierda")
    b.set_ylabel("x (m)")
    fig.suptitle("Objetivo a la derecha en la imagen  =>  y negativa en base_link  =>  w = -k * error")
    save(fig, "signo_giro.png")


def fig_distractor(frame_t: float = 10.0):
    """Wide red+orange mask merges target and cabinet. Tight red mask does not."""
    world = load_world()
    cam = camera_model(world)
    # place the robot where the naive follower jumped to the cabinet (its pose at frame_t in the PI run)
    log = RUNS["PI"]
    i = int(np.argmin(np.abs(log["t"] - frame_t)))
    world.robot.x, world.robot.y = log["rx"][i], log["ry"][i]
    world.robot.yaw = math.atan2(log["ty"][i] - log["ry"][i], log["tx"][i] - log["rx"][i])
    tgt = world.find("target")
    tgt.x, tgt.y = log["tx"][i], log["ty"][i]
    bgr, _ = render(world, noise=NOISE, seed=1)
    wide = color_mask(bgr, "red") | color_mask(bgr, "orange")
    tight = color_mask(bgr, "red")
    o_wide = perceive(bgr, None, cam, TargetSpec(colors=("red", "orange")), "size", policy="largest",
                      reject_partial=False)
    o_tight = perceive(bgr, None, cam, TargetSpec(), "size")
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.7))
    ax[0].imshow(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    ax[0].set_title(f"Cámara en t = {frame_t:.0f} s")
    for a, m, o, title in ((ax[1], wide, o_wide, "HSV ancho (rojo + naranja), el mayor blob"),
                           (ax[2], tight, o_tight, "HSV solo rojo + puerta alrededor de la predicción")):
        a.imshow(m, cmap="gray")
        if o is not None:
            x, y, w, h = o.det.bbox
            a.add_patch(plt.Rectangle((x, y), w, h, fill=False, ec="lime", lw=2))
            a.plot(o.det.cx, o.det.cy, "r+", ms=14, mew=2)
        a.set_title(title, fontsize=10)
    for a in ax:
        a.set_xticks([])
        a.set_yticks([])
    fig.suptitle("Distractor naranja: con un rango ancho el armario gana por tamaño y el robot se va a por él")
    save(fig, "distractor_mascara.png")


def distance_sweep():
    """Open loop: target alone at known distances and yaws, error of each estimator."""
    dists = np.arange(0.6, 4.01, 0.2)
    res = {}
    for yaw_deg in (0, 60):
        rows = []
        for d in dists:
            world = load_world()
            world.objects = [world.find("target")]
            o = world.objects[0]
            o.path, o.speed = None, 0.0
            o.x, o.y, o.yaw = world.camera.mount_x + d, 0.0, math.radians(yaw_deg)
            cam = camera_model(world)
            bgr, depth = render(world, noise=NOISE, seed=int(d * 100))
            ob = perceive(bgr, depth, cam, TargetSpec(), "depth", reject_partial=False)
            wrong_h = perceive(bgr, depth, cam, TargetSpec(height=0.45), "size", reject_partial=False)
            rows.append((ob.d_height - d, ob.d_area - d, ob.d_depth - d, wrong_h.d_height - d))
        res[yaw_deg] = np.array(rows)
    return dists, res


def fig_distance(final: dict):
    dists, res = distance_sweep()
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.4))
    colors = {"altura (pinhole)": "#1f6fb4", "área (pinhole)": "#2a9d5a", "profundidad (mediana)": "#c0302a",
              "altura con H supuesta 10% menor": "#999999"}
    for j, (name, col) in enumerate(colors.items()):
        ax[0].plot(dists, res[0][:, j] * 100, "-o", ms=3, color=col, label=f"{name}, de espaldas")
        if j < 3:
            ax[0].plot(dists, res[60][:, j] * 100, "--", color=col, label=f"{name}, girado 60°")
    ax[0].axhline(0, color="k", lw=0.8)
    ax[0].set_xlabel("distancia real cámara-centro del objetivo (m)")
    ax[0].set_ylabel("error de la estimación (cm)")
    ax[0].set_title("Barrido estático: error contra la verdad")
    ax[0].legend(fontsize=7.5, loc="lower left")
    ax[0].grid(alpha=0.3)
    t = final["t"]
    ax[1].plot(t, final["d_true"], "k", lw=2, label="verdad (simulador)")
    ax[1].plot(t, final["d_h"], color=colors["altura (pinhole)"], lw=1, label="altura")
    ax[1].plot(t, final["d_a"], color=colors["área (pinhole)"], lw=1, label="área")
    ax[1].plot(t, final["d_d"], color=colors["profundidad (mediana)"], lw=1, label="profundidad")
    ax[1].set_xlabel("tiempo (s)")
    ax[1].set_ylabel("distancia (m)")
    ax[1].set_title("En lazo cerrado (controlador PI, modo depth). Huecos = sin detección")
    ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)
    save(fig, "distancia_estimacion.png")
    err = {k: float(np.nanmean(np.abs(final[k] - final["d_true"]))) for k in ("d_h", "d_a", "d_d")}
    p95 = {k: float(np.nanpercentile(np.abs(final[k] - final["d_true"]), 95)) for k in ("d_h", "d_a", "d_d")}
    return err, p95, dists, res


def fig_controllers(runs: dict):
    names = ["P", "PI", "P + zona muerta + sat"]
    cols = ["#c0302a", "#1f6fb4", "#2a9d5a"]
    fig, ax = plt.subplots(2, 1, figsize=(12, 6.5), sharex=True)
    for n, c in zip(names, cols):
        lg = runs[n]
        ax[0].plot(lg["t"], lg["u_true"], color=c, lw=1.2, label=n)
        ax[1].plot(lg["t"], lg["d_true"] - 1.0, color=c, lw=1.2, label=n)
    for a in ax:
        a.axhline(0, color="k", lw=0.8)
        a.axvspan(22.7, 24.0, color="#cccccc", alpha=0.6)
        a.grid(alpha=0.3)
    ax[0].set_ylabel("error lateral (px)")
    ax[1].set_ylabel("error de distancia (m)")
    ax[1].set_xlabel("tiempo (s)")
    ax[0].legend(ncol=3)
    ax[0].set_title("Error contra la verdad. Gris: oclusión. Curvas en t = 6 a 12 s, 14 a 19 s y 25 a 39 s")
    save(fig, "controladores_errores.png")

    fig, ax = plt.subplots(1, 3, figsize=(15, 5.2), sharey=True)
    for a, n, c in zip(ax, names, cols):
        lg = runs[n]
        a.plot(lg["tx"], lg["ty"], color="#555555", lw=2, ls="--", label="objetivo (caja roja)")
        a.plot(lg["rx"], lg["ry"], color=c, lw=2, label="robot")
        for k in range(0, len(lg["t"]), 75):          # every 5 s: robot-target pairs
            a.plot([lg["rx"][k], lg["tx"][k]], [lg["ry"][k], lg["ty"][k]], color="#999999", lw=0.8)
            a.text(lg["tx"][k] + 0.05, lg["ty"][k] + 0.05, f"{lg['t'][k]:.0f}s", fontsize=7)
        a.add_patch(plt.Rectangle((4.6, -0.4), 0.3, 1.2, color="#f08c1e", label="armario naranja"))
        a.plot([2.1, 2.1], [1.4, 3.8], color="#1f50c8", lw=6, alpha=0.3, label="recorrido del oclusor")
        a.set_title(f"{n}: error medio {np.nanmean(np.abs(lg['d_true'] - 1)):.2f} m")
        a.set_aspect("equal")
        a.set_xlabel("x odom (m)")
        a.grid(alpha=0.3)
    ax[0].set_ylabel("y odom (m)")
    fig.legend(*ax[0].get_legend_handles_labels(), loc="upper center", bbox_to_anchor=(0.5, 0.02),
               ncol=4, fontsize=9)
    save(fig, "controladores_trayectoria.png")


def fig_occlusion(kal: dict, nok: dict):
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.6), gridspec_kw={"width_ratios": [1.5, 1]})
    win = (20.0, 28.0)
    for lg, n, c in ((kal, "con Kalman", "#1f6fb4"), (nok, "sin Kalman (watchdog)", "#c0302a")):
        m = (lg["t"] >= win[0]) & (lg["t"] <= win[1])
        ax[0].plot(lg["t"][m], lg["d_true"][m] - 1.0, color=c, lw=2, label=f"error de distancia, {n}")
        ax[0].step(lg["t"][m], lg["state"][m] * 0.1 - 0.75, color=c, lw=1.2, ls=":", where="post")
    ax[0].set_yticks([-0.75, -0.65, -0.55, -0.45, -0.35, 0, 0.2, 0.4])
    ax[0].set_yticklabels(["SEARCH", "STOP", "HOLD", "PREDICT", "TRACK", "0", "0.2", "0.4"], fontsize=8)
    ax[0].axvspan(22.7, 24.0, color="#cccccc", alpha=0.6, label="objetivo oculto")
    ax[0].set_xlabel("tiempo (s)")
    ax[0].set_ylabel("estado (abajo) y error de distancia en m (arriba)")
    ax[0].set_title("Oclusión de 1,2 s: el Kalman la cruza, el watchdog solo para y busca")
    ax[0].legend(fontsize=8, loc="upper left")
    ax[0].grid(alpha=0.3)
    m = (kal["t"] >= 21.5) & (kal["t"] <= 25.0)
    pr = m & (kal["state"] == STATE_CODE["PREDICT"])
    ax[1].plot(kal["tx"][m], kal["ty"][m], "k-", lw=2, label="objetivo real")
    ax[1].plot(kal["px"][pr], kal["py"][pr], "o", color="#ff8c00", ms=4, label="predicción Kalman (oculto)")
    ax[1].plot(kal["rx"][m], kal["ry"][m], color="#1f6fb4", lw=2, label="robot")
    ax[1].add_patch(plt.Rectangle((1.875, 2.0), 0.45, 0.45, color="#1f50c8", alpha=0.25))
    ax[1].text(1.9, 2.05, "oclusor\n(cruzando)", fontsize=8)
    err = np.hypot(kal["px"][pr] - kal["tx"][pr], kal["py"][pr] - kal["ty"][pr])
    ax[1].set_title(f"Vista cenital. Error de la predicción: medio {np.mean(err) * 100:.0f} cm, "
                    f"máx {np.max(err) * 100:.0f} cm", fontsize=10)
    ax[1].set_aspect("equal")
    ax[1].set_xlabel("x odom (m)")
    ax[1].set_ylabel("y odom (m)")
    ax[1].legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.32), ncol=3)
    ax[1].grid(alpha=0.3)
    save(fig, "robustez_oclusion.png")
    return float(np.mean(err)), float(np.max(err))


def make_gif(frames: list):
    FRAMES.mkdir(exist_ok=True)
    for i, f in enumerate(frames[::2]):                   # 15 Hz -> 7.5 fps of real time
        cv2.imwrite(str(FRAMES / f"{i:04d}.png"), f)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "7.5", "-i", str(FRAMES / "%04d.png"),
                    "-vf", "fps=7.5,scale=560:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96[p];"
                    "[s1][p]paletteuse=dither=bayer", str(IMG / "seguidor.gif")], check=True)
    shutil.rmtree(FRAMES)


RUNS: dict = {}


def main():
    IMG.mkdir(exist_ok=True)
    pi = FollowerConfig()
    variants = [
        ("P", FollowerConfig(controller="p"), {}),
        ("PI", pi, {"frames_window": (20.5, 27.0)}),
        ("P + zona muerta + sat", FollowerConfig(controller="p_dz_sat"), {}),
        ("PI, distancia por altura", pi, {"mode": "size"}),
        ("PI sin Kalman (watchdog)", FollowerConfig(use_kalman=False), {}),
        ("PI, HSV ancho + mayor blob", pi, {"policy": "largest", "colors": ("red", "orange")}),
    ]
    rows = []
    for name, cfg, kw in variants:
        RUNS[name] = run_episode(cfg, **kw)
        rows.append((name, metrics(RUNS[name])))
        print(f"run {name}: done")

    # hero: PI run at t = 8 s (debug image + top view)
    final = RUNS["PI"]
    cv2.imwrite(str(IMG / "seguidor_portada.png"), cv2.resize(final["frames"][0], None, fx=0.75, fy=0.75,
                                                             interpolation=cv2.INTER_AREA))
    fig_turn_sign()
    fig_distractor()
    est_err, est_p95, dists, res = fig_distance(final)
    fig_controllers(RUNS)
    pred_mean, pred_max = fig_occlusion(RUNS["PI"], RUNS["PI sin Kalman (watchdog)"])
    make_gif(final["frames"])

    print("\n| Variante | Error medio de distancia (m) | Error lateral medio (px) | Pérdidas | "
          "Tiempo sin objetivo (s) | Tiempo siguiendo al distractor (s) | Cambios de signo de w |")
    print("| --- | --- | --- | --- | --- | --- | --- |")
    for name, m in rows:
        print(f"| {name} | {m['dist']:.3f} | {m['lat']:.1f} | {m['losses']} | {m['lost_s']:.1f} | "
              f"{m['wrong_s']:.1f} | {m['flips']} |")
    print("\nDistance estimators in the PI closed loop, mean |error| (m) and 95th percentile:")
    for k, n in (("d_h", "height"), ("d_a", "area"), ("d_d", "depth")):
        print(f"  {n:7s} mean {est_err[k]:.3f}  p95 {est_p95[k]:.3f}")
    for yaw in (0, 60):
        r = np.abs(res[yaw])
        print(f"Static sweep yaw {yaw}: mean |err| height {r[:, 0].mean():.3f} area {r[:, 1].mean():.3f} "
              f"depth {r[:, 2].mean():.3f} height(H wrong 10%) {r[:, 3].mean():.3f}  "
              f"at 4 m: h {res[yaw][-1, 0]:+.3f} a {res[yaw][-1, 1]:+.3f} d {res[yaw][-1, 2]:+.3f}")
    print(f"Kalman prediction error during occlusion: mean {pred_mean:.3f} m, max {pred_max:.3f} m")
    print(f"Figures in {IMG}")


if __name__ == "__main__":
    os.environ.setdefault("PYTHONNOUSERSITE", "1")
    main()
