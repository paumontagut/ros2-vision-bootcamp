"""Generate the figures of docs/10_fundamentos.md (and a few used by other guides).

Run from anywhere:   PYTHONNOUSERSITE=1 python3 docs/img/make_figures.py
Needs matplotlib, OpenCV, NumPy and graphviz (dot). No ROS.
"""

import dataclasses
import math
import os
import subprocess
import sys

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "snippets"))
sys.path.insert(0, os.path.join(ROOT, "pipeline_ws", "src", "bootcamp_sim"))

import control_utils as C  # noqa: E402
import vision_utils as V  # noqa: E402
from bootcamp_sim.sim_core import (Camera, SimObject, World, optical_to_world, render,  # noqa: E402
                                   world_to_optical)

plt.rcParams.update({"font.size": 11, "axes.titlesize": 13, "axes.titleweight": "bold",
                     "figure.dpi": 110, "savefig.bbox": "tight"})
RED, GREEN, BLUE, GRAY = "#d62728", "#2ca02c", "#1f77b4", "#555555"


def save(fig, name):
    path = os.path.join(HERE, name)
    fig.savefig(path)
    plt.close(fig)
    print("wrote", os.path.relpath(path, ROOT))


# ------------------------------------------------------------------ frames


def draw_axes3d(ax, origin, R, label, length=0.25, alpha=1.0, style="-", label_dz=-0.07):
    for i, (c, n) in enumerate(zip((RED, GREEN, BLUE), "xyz")):
        d = R[:, i] * length
        ax.quiver(*origin, *d, color=c, linewidth=2.2, arrow_length_ratio=0.18, alpha=alpha, linestyle=style)
        ax.text(*(origin + d * 1.15), n, color=c, fontsize=11, fontweight="bold")
    ax.text(*(origin + np.array([0, 0, label_dz])), label, fontsize=10, color="black", ha="center")


def fig_frames():
    fig = plt.figure(figsize=(13, 5.2))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    I = np.eye(3)
    draw_axes3d(ax, np.zeros(3), I, "base_link", 0.3)
    pitch = 0.3
    Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    cam_o = np.array([0.15, 0, 0.45])
    draw_axes3d(ax, cam_o, Ry, "camera_link", 0.22)
    R_opt = Ry @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])  # optical axes in base: x=-y_link, y=-z_link, z=x_link
    draw_axes3d(ax, cam_o + np.array([0.5, 0, 0.05]), R_opt, "camera_optical_frame", 0.22, label_dz=0.16)
    ax.set_xlim(-0.1, 0.9)
    ax.set_ylim(-0.4, 0.4)
    ax.set_zlim(0, 0.7)
    ax.set_xticks([0.0, 0.4, 0.8])
    ax.set_yticks([-0.4, 0.0, 0.4])
    ax.set_zticks([0.0, 0.3, 0.6])
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.view_init(elev=20, azim=-60)
    ax.set_title("Mismo sensor, dos convenciones")

    ax2 = fig.add_subplot(1, 2, 2)
    ax2.axis("off")
    ax2.set_title("Qué eje es qué")
    rows = [["", "x", "y", "z"],
            ["base_link\ncamera_link", "delante", "izquierda", "arriba"],
            ["camera_optical\n_frame", "derecha\nen la imagen", "abajo\nen la imagen", "delante\n(eje óptico)"],
            ["giro sobre el eje", "roll", "pitch", "yaw"]]
    tab = ax2.table(cellText=rows, loc="center", cellLoc="center", colWidths=[0.34, 0.22, 0.22, 0.22])
    tab.scale(1, 3.0)
    tab.auto_set_font_size(False)
    tab.set_fontsize(10)
    for (r, c), cell in tab.get_celld().items():
        if r == 0 or c == 0:
            cell.set_text_props(fontweight="bold")
        if c in (1, 2, 3) and r == 0:
            cell.set_text_props(color=(RED, GREEN, BLUE)[c - 1])
    ax2.text(0.5, 0.08, "camera_link → camera_optical_frame: roll = -90°, yaw = -90°\n"
             "PnP, profundidad y CameraInfo trabajan en el frame óptico",
             ha="center", fontsize=10, transform=ax2.transAxes)
    save(fig, "fig_frames_rep103.png")


def fig_transform_chain():
    fig, ax = plt.subplots(figsize=(7.5, 6))
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlim(-0.5, 4)
    ax.set_ylim(-0.5, 3.2)

    def frame(o, yaw, name, c="k", L=0.6):
        for ang, col, n in ((yaw, RED, "x"), (yaw + math.pi / 2, GREEN, "y")):
            d = np.array([math.cos(ang), math.sin(ang)]) * L
            ax.annotate("", o + d, o, arrowprops=dict(arrowstyle="-|>", color=col, lw=2.2))
            ax.text(*(o + d * 1.12), n, color=col, fontweight="bold")
        ax.text(o[0] - 0.1, o[1] - 0.28, name, fontsize=11, color=c, fontweight="bold")

    frame(np.zeros(2), 0.0, "odom (mundo)")
    robot = np.array([1.5, 1.0])
    yaw = math.radians(35)
    frame(robot, yaw, "base_link")
    p_base = np.array([1.2, 0.4])                     # object seen by the robot
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    p_world = R @ p_base + robot
    ax.plot(*p_world, "s", color=BLUE, ms=12)
    ax.annotate("", p_world, robot, arrowprops=dict(arrowstyle="->", color=BLUE, lw=1.5, ls="--"))
    ax.annotate("", p_world, (0, 0), arrowprops=dict(arrowstyle="->", color=GRAY, lw=1.2, ls=":"))
    ax.text(p_world[0] + 0.1, p_world[1] + 0.1,
            f"objeto\nen base_link: ({p_base[0]:.2f}, {p_base[1]:.2f})\nen odom: ({p_world[0]:.2f}, {p_world[1]:.2f})",
            fontsize=10, color=BLUE)
    ax.text(-0.4, 2.9, r"$p_{odom} = R(\theta)\,p_{base} + t$" + f"\n" + r"$\theta$ = 35°,  t = (1.5, 1.0)", fontsize=12)
    ax.set_xlabel("x odom (m)")
    ax.set_ylabel("y odom (m)")
    ax.set_title("El mismo punto en dos frames")
    save(fig, "fig_transform_chain.png")


def fig_tf_tree():
    dot = """digraph G {
  rankdir=TB; bgcolor="white"; node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=12];
  edge [fontname="Helvetica", fontsize=10, color="#555555"];
  map -> odom [label="localización (AMCL, SLAM)\\nsalta, sin deriva"];
  odom -> base_link [label="odometría\\ncontinua, con deriva"];
  base_link -> camera_link [label="estático\\n(montaje)"];
  camera_link -> camera_optical_frame [label="estático\\nroll -90°, yaw -90°"];
  camera_optical_frame -> aruco_7 [label="dinámico\\n(tu nodo, PnP)"];
  base_link -> laser [label="estático"];
  base_link -> gripper [label="dinámico\\n(joint_states)"];
}"""
    path = os.path.join(HERE, "fig_tf_tree.png")
    subprocess.run(["dot", "-Tpng", "-Gdpi=110", "-o", path], input=dot.encode(), check=True)
    print("wrote", os.path.relpath(path, ROOT))


def fig_ros_graph():
    dot = """digraph G {
  rankdir=LR; bgcolor="white"; node [fontname="Helvetica", fontsize=11];
  edge [fontname="Helvetica", fontsize=9, color="#555555"];
  cam [label="driver de cámara", shape=ellipse, style=filled, fillcolor="#dde8f7"];
  vis [label="visión\\n(detector)", shape=ellipse, style=filled, fillcolor="#dff0d8"];
  geo [label="geometría\\n(píxel → 3D, TF)", shape=ellipse, style=filled, fillcolor="#dff0d8"];
  dec [label="decisión\\n(estado, filtro)", shape=ellipse, style=filled, fillcolor="#fcf3d9"];
  ctl [label="control", shape=ellipse, style=filled, fillcolor="#fcf3d9"];
  rob [label="robot / sim", shape=ellipse, style=filled, fillcolor="#dde8f7"];
  dbg [label="rqt_image_view\\nRViz", shape=box, style="rounded,dashed"];
  cam -> vis [label="/camera/image_raw\\nsensor_msgs/Image"];
  cam -> geo [label="/camera/camera_info"];
  vis -> geo [label="/detections\\n(u, v, caja)"];
  geo -> dec [label="/object/pose\\nPoseStamped"];
  dec -> ctl [label="objetivo"];
  ctl -> rob [label="/cmd_vel\\nTwist"];
  rob -> geo [label="TF", style=dashed];
  vis -> dbg [label="/debug_image", style=dashed];
  geo -> dbg [label="Marker", style=dashed];
}"""
    path = os.path.join(HERE, "fig_ros_graph.png")
    subprocess.run(["dot", "-Tpng", "-Gdpi=110", "-o", path], input=dot.encode(), check=True)
    print("wrote", os.path.relpath(path, ROOT))


# ------------------------------------------------------------------ camera


def fig_pinhole():
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.8))
    ax = axes[0]
    f, Z, Y = 1.0, 4.0, 1.2
    ax.plot([0, Z], [0, Y], color=GRAY, ls="--")
    ax.plot([0, 0], [-1.6, 1.6], color="k", lw=2)
    ax.plot([f, f], [-0.8, 0.8], color=BLUE, lw=3)
    ax.plot(Z, Y, "o", color=RED, ms=10)
    ax.plot(f, f * Y / Z, "o", color=RED, ms=7)
    ax.annotate("", (f, -1.0), (0, -1.0), arrowprops=dict(arrowstyle="<->"))
    ax.text(f / 2, -1.2, "f (focal)", ha="center")
    ax.annotate("", (Z, -1.5), (0, -1.5), arrowprops=dict(arrowstyle="<->"))
    ax.text(Z / 2, -1.7, "Z (profundidad)", ha="center")
    ax.text(Z + 0.1, Y, "punto 3D\n(X, Y, Z)", color=RED, va="center")
    ax.text(f + 0.08, f * Y / Z + 0.12, "y = f·Y/Z", color=RED)
    ax.text(-0.1, 1.7, "centro óptico", ha="center")
    ax.text(f, 0.9, "plano imagen", color=BLUE, ha="center")
    ax.set_xlim(-0.6, 5.3)
    ax.set_ylim(-2.0, 2.0)
    ax.axis("off")
    ax.set_title("Triángulos semejantes (vista lateral)")

    ax = axes[1]
    ax.axis("off")
    ax.set_title("Las 4 fórmulas que necesitas")
    txt = (r"$u = f_x \frac{X}{Z} + c_x \qquad v = f_y \frac{Y}{Z} + c_y$" + "\n\n"
           r"$X = \frac{(u - c_x)\,Z}{f_x} \qquad Y = \frac{(v - c_y)\,Z}{f_y}$" + "\n\n"
           "K = | fx   0  cx |\n"
           "      |  0  fy  cy |\n"
           "      |  0   0   1 |\n\n"
           "CameraInfo.k = [fx, 0, cx, 0, fy, cy, 0, 0, 1]\n"
           "Proyectar: 3D → píxel (siempre se puede)\n"
           "Retroproyectar: píxel → 3D (necesitas Z:\n"
           "profundidad, un plano conocido o un tamaño conocido)")
    ax.text(0.02, 0.5, txt, fontsize=13, va="center", family="DejaVu Sans Mono")
    save(fig, "fig_pinhole.png")


def fig_backprojection():
    w = World(objects=[SimObject("r", "box", 1.6, 0.35, 0.3, (0.2, 0.2, 0.25), "red"),
                       SimObject("b", "box", 2.4, -0.5, 0.0, (0.3, 0.2, 0.15), "blue"),
                       SimObject("g", "box", 1.1, -0.15, 0.4, (0.12, 0.12, 0.12), "green")])
    img, depth = render(w)
    dets = V.detect_colors(img, ["red", "blue", "green"], 200)
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6), gridspec_kw={"wspace": 0.5})
    es = {"red": "rojo", "blue": "azul", "green": "verde"}          # labels drawn in Spanish
    vis = V.draw_detections(img, [dataclasses.replace(d, label=es.get(d.label, d.label)) for d in dets])
    axes[0].imshow(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))
    axes[0].set_title("1. Color: detección (u, v)")
    axes[0].axis("off")
    d = depth.astype(float) / 1000.0
    d[d == 0] = np.nan
    im = axes[1].imshow(d, cmap="viridis")
    fig.colorbar(im, ax=axes[1], fraction=0.035, label="Z (m)")
    for det in dets:
        axes[1].plot(det.cx, det.cy, "w+", ms=14, mew=2)
    axes[1].set_title("2. Profundidad alineada: Z en (u, v)")
    axes[1].axis("off")
    ax = axes[2]
    cam = w.camera
    for det in dets:
        z = V.median_depth(depth, det.bbox, (1, 20000)) / 1000.0
        p_o = V.pixel_to_3d(det.cx, det.cy, z, cam.fx, cam.fy, cam.cx, cam.cy)
        p_w = optical_to_world(w, p_o[None])[0]
        truth = w.find({"red": "r", "blue": "b", "green": "g"}[det.label])
        col = {"red": RED, "blue": BLUE, "green": GREEN}[det.label]
        ax.plot(p_w[0], p_w[1], "x", color=col, ms=12, mew=3, label=f"{det.label} estimado")
        ax.plot(truth.x, truth.y, "o", color=col, ms=10, mfc="none", mew=2)
        ax.text(p_w[0] + 0.05, p_w[1] + 0.06, f"({p_w[0]:.2f}, {p_w[1]:.2f})", color=col, fontsize=9)
    ax.plot(0, 0, ">", color="k", ms=14)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlim(-0.2, 2.9)
    ax.set_ylim(-1.1, 1.0)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("3. Píxel + Z → 3D (x) vs centro real (o)")
    ax.text(0.02, 0.03, "La x cae en la cara visible,\nno en el centro: es lo correcto", transform=ax.transAxes, fontsize=9)
    save(fig, "fig_backprojection.png")


def fig_homography():
    w = World(objects=[SimObject("a", "box", 1.4, 0.0, 0.5, (0.15, 0.15, 0.02), "red"),
                       SimObject("b", "box", 1.8, 0.4, 0.0, (0.2, 0.1, 0.02), "blue"),
                       SimObject("c", "box", 2.2, -0.35, 0.9, (0.12, 0.12, 0.02), "green")],
              camera=Camera(pitch=0.45, mount_z=0.6), floor="checker")
    img, _ = render(w)
    # 4 floor points with known world coordinates (the corners of a 1 x 1 m square)
    world_pts = np.array([[1.0, 0.5], [2.5, 0.5], [2.5, -0.5], [1.0, -0.5]])
    o = world_to_optical(w, np.column_stack([world_pts, np.zeros(4)]))
    px = np.column_stack([w.camera.fx * o[:, 0] / o[:, 2] + w.camera.cx, w.camera.fy * o[:, 1] / o[:, 2] + w.camera.cy])
    vis = img.copy()
    for (u, v), (X, Y) in zip(px, world_pts):
        cv2.circle(vis, (int(u), int(v)), 7, (0, 200, 255), -1)
        cv2.putText(vis, f"({X:.1f},{Y:.1f})", (int(u) + 8, int(v) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
    cv2.polylines(vis, [px.astype(np.int32)], True, (0, 200, 255), 2)
    # rectified bird view: 1 px = 5 mm, x forward goes up in the picture
    scale = 200.0
    dst = np.array([[(0.5 - Y) * scale, (2.5 - X) * scale] for X, Y in world_pts], np.float32)
    H = cv2.getPerspectiveTransform(px.astype(np.float32), dst)
    top = cv2.warpPerspective(img, H, (int(1.0 * scale), int(1.5 * scale)))
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), gridspec_kw={"width_ratios": [1.45, 1]})
    axes[0].imshow(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))
    axes[0].set_title("Imagen: 4 puntos del suelo con coordenadas conocidas")
    axes[0].axis("off")
    axes[1].imshow(cv2.cvtColor(top, cv2.COLOR_BGR2RGB), extent=[0.5, -0.5, 1.0, 2.5])
    axes[1].set_title("warpPerspective: vista cenital en metros")
    axes[1].set_xlabel("y (m)")
    axes[1].set_ylabel("x (m)")
    save(fig, "fig_homography.png")


# ------------------------------------------------------------------ image basics


def fig_hsv():
    fig, axes = plt.subplots(2, 1, figsize=(12, 5.2), gridspec_kw={"height_ratios": [1, 1.4], "hspace": 0.55})
    h = np.tile(np.arange(180, dtype=np.uint8), (30, 1))
    hsv = np.dstack([h, np.full_like(h, 255), np.full_like(h, 230)])
    axes[0].imshow(cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB), aspect="auto", extent=[0, 180, 0, 1])
    axes[0].set_yticks([])
    axes[0].set_xticks(range(0, 181, 20))
    axes[0].set_title("Tono (H) en OpenCV: 0 a 179 (la mitad de los grados)")
    ax = axes[1]
    colors = {"red": RED, "orange": "#ff7f0e", "yellow": "#e3c800", "green": GREEN, "blue": BLUE}
    for i, (name, ranges) in enumerate(V.HSV_RANGES.items()):
        for low, high in ranges:
            ax.barh(i, high[0] - low[0], left=low[0], color=colors[name], alpha=0.85)
        ax.text(182, i, f"{name}: " + "  +  ".join(f"H {lo[0]}-{hi[0]}, S≥{lo[1]}, V≥{lo[2]}" for lo, hi in ranges),
                va="center", fontsize=9)
    ax.set_yticks([])
    ax.set_xlim(0, 300)
    ax.set_xticks(range(0, 181, 20))
    ax.set_xlabel("H")
    ax.set_title("HSV_RANGES de snippets/vision_utils.py: el rojo necesita DOS rangos")
    save(fig, "fig_hsv.png")


def fig_morphology():
    rng = np.random.default_rng(3)
    mask = np.zeros((160, 220), np.uint8)
    cv2.rectangle(mask, (40, 40), (120, 120), 255, -1)
    cv2.circle(mask, (170, 80), 28, 255, -1)
    noisy = mask.copy()
    noisy[rng.random(mask.shape) < 0.02] = 255          # salt (false positives)
    holes = (rng.random(mask.shape) < 0.05) & (mask > 0)
    noisy[holes] = 0                                     # pepper inside objects
    k = np.ones((5, 5), np.uint8)
    opened = cv2.morphologyEx(noisy, cv2.MORPH_OPEN, k)
    closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, k)
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.4))
    for ax, im, t in zip(axes, (noisy, opened, closed),
                         ("inRange con ruido", "OPEN: quita puntos sueltos", "OPEN + CLOSE: rellena huecos")):
        ax.imshow(im, cmap="gray")
        n = len(cv2.findContours(im, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0])
        ax.set_title(f"{t}\n{n} contornos")
        ax.axis("off")
    save(fig, "fig_morphology.png")


# ------------------------------------------------------------------ rotations and control


def fig_quaternion():
    yaw = np.linspace(-math.pi, math.pi, 400)
    q = np.array([C.yaw_to_quaternion(a) for a in yaw])
    fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
    axes[0].plot(np.degrees(yaw), q[:, 2], label="z = sin(yaw/2)", color=BLUE)
    axes[0].plot(np.degrees(yaw), q[:, 3], label="w = cos(yaw/2)", color=RED)
    axes[0].axhline(0, color="k", lw=0.5)
    axes[0].set_xlabel("yaw (grados)")
    axes[0].set_title("Cuaternión de un giro solo en z (robot en el suelo)")
    axes[0].legend()
    axes[0].grid(alpha=0.3)
    axes[1].axis("off")
    axes[1].set_title("Valores que conviene reconocer a simple vista")
    rows = [["giro", "(x, y, z, w)"], ["ninguno", "(0, 0, 0, 1)"], ["yaw 90°", "(0, 0, 0.707, 0.707)"],
            ["yaw 180°", "(0, 0, 1, 0)"], ["yaw -90°", "(0, 0, -0.707, 0.707)"], ["roll 180°", "(1, 0, 0, 0)"],
            ["(0, 0, 0, 0)", "NO es una rotación"]]
    tab = axes[1].table(cellText=rows, loc="center", cellLoc="center")
    tab.scale(1, 1.8)
    tab.auto_set_font_size(False)
    tab.set_fontsize(11)
    save(fig, "fig_quaternion.png")


def fig_pid():
    def simulate(pid, T=6.0, dt=0.02, tau=0.6, disturbance=0.4):
        y, ys, ts = 0.0, [], []
        for i in range(int(T / dt)):
            t = i * dt
            u = pid.update(1.0 - y, dt)
            y += dt * (-y + u - (disturbance if t > 3.0 else 0.0)) / tau
            ys.append(y)
            ts.append(t)
        return np.array(ts), np.array(ys)

    fig, ax = plt.subplots(figsize=(10, 4.2))
    cases = [("P (kp=1)", C.PID(1.0), GRAY), ("P (kp=4)", C.PID(4.0), "#ff7f0e"),
             ("PI (kp=2, ki=3)", C.PID(2.0, 3.0), BLUE), ("PID (kp=4, ki=4, kd=0.3)", C.PID(4.0, 4.0, 0.3), GREEN)]
    for name, pid, col in cases:
        t, y = simulate(pid)
        ax.plot(t, y, label=name, color=col, lw=2)
    ax.axhline(1.0, color="k", ls="--", lw=1, label="referencia")
    ax.axvline(3.0, color=RED, ls=":", lw=1)
    ax.text(3.05, 0.55, "perturbación\n(por ejemplo, una cuesta)", color=RED, fontsize=9)
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel("salida")
    ax.set_title("P se queda corto (error fijo). La I lo elimina, también tras una perturbación")
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=9)
    ax.grid(alpha=0.3)
    save(fig, "fig_pid.png")


def fig_noise():
    rng = np.random.default_rng(1)
    true = 1.0
    meas = true + rng.normal(0, 0.03, 60)
    meas[[7, 23, 41]] = [0.0, 1.6, 0.0]                 # depth dropouts and outliers
    fig, ax = plt.subplots(figsize=(10, 3.6))
    ax.plot(meas, "o", color=GRAY, ms=4, label="medidas (con ceros y atípicos)")
    ax.axhline(true, color="k", ls="--", lw=1, label="real")
    ax.axhline(meas.mean(), color=RED, lw=2, label=f"media = {meas.mean():.3f}")
    ax.axhline(np.median(meas), color=GREEN, lw=2, label=f"mediana = {np.median(meas):.3f}")
    valid = meas[meas > 0.05]
    ax.axhline(np.median(valid), color=BLUE, lw=2, ls="-.", label=f"mediana sin ceros = {np.median(valid):.3f}")
    ax.set_xlabel("muestra")
    ax.set_ylabel("Z (m)")
    ax.set_title("Profundidad real: quita ceros y usa la mediana, no la media")
    ax.legend(fontsize=9, loc="lower right")
    ax.grid(alpha=0.3)
    save(fig, "fig_noise_median.png")


if __name__ == "__main__":
    fig_frames()
    fig_transform_chain()
    fig_tf_tree()
    fig_ros_graph()
    fig_pinhole()
    fig_backprojection()
    fig_homography()
    fig_hsv()
    fig_morphology()
    fig_quaternion()
    fig_pid()
    fig_noise()
