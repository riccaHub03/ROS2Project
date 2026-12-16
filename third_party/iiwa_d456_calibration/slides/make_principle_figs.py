#!/usr/bin/env python3
"""Figures for the three principle slides -> slides/assets/principle_*.png (run with a Python that has matplotlib
and OpenCV, e.g. /usr/bin/python3). Sizes match their slots on the slides, so 15 pt here is 15 pt on the slide."""
import json
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Polygon  # noqa: E402
from PIL import Image  # noqa: E402

HERE = Path(__file__).resolve().parent
A = HERE / "assets"
NAVY, RED, TEAL, CYAN, GREY, INK = "#3C5488", "#E64B35", "#00A087", "#4DBBD5", "#8491B4", "#1A1A1A"
plt.rcParams.update({"font.family": "Liberation Sans", "font.size": 15, "text.color": INK, "axes.labelcolor": INK,
                     "xtick.color": INK, "ytick.color": INK, "axes.edgecolor": "#5A5A5A", "mathtext.fontset": "custom",
                     "mathtext.rm": "Liberation Sans", "mathtext.it": "Liberation Sans:italic"})


def save(fig, name):
    """Opaque RGB PNG (no alpha channel), white background."""
    f = A / name
    fig.savefig(f, dpi=200, facecolor="white")
    plt.close(fig)
    Image.open(f).convert("RGB").save(f)


def arrow(ax, p, q, color=INK, lw=2.0, style="-|>", ms=16, **kw):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=ms, color=color, lw=lw, **kw))


# ------------------------------------------------------------------------------------------- 1 intrinsics
def fig_intrinsics():
    rep = json.loads((A / "intrinsics_report.json").read_text())
    K, D = np.array(rep["factory"]["K"]), np.array(rep["factory"]["D"])
    w, h = rep["image_size"]
    fig = plt.figure(figsize=(6.1, 4.9), dpi=200)
    # (a) pinhole, side view
    ax = fig.add_axes([0.0, 0.52, 1.0, 0.48])
    ax.set_xlim(-1.4, 10.6), ax.set_ylim(-1.75, 3.6), ax.axis("off")
    ax.add_patch(Polygon([[-0.6, -0.45], [-0.6, 0.45], [0, 0]], closed=True, color=GREY))
    ax.plot([0, 10.3], [0, 0], ls="--", color="#5A5A5A", lw=1.2)
    ax.plot([2.2, 2.2], [-1.45, 1.75], color=NAVY, lw=3)
    P = np.array([8.6, 2.75])
    yi = P[1] * 2.2 / P[0]
    ax.plot([0, P[0]], [0, P[1]], color=RED, lw=2)
    ax.plot(*P, "o", color=RED, ms=9)
    ax.plot(2.2, yi, "o", color=RED, ms=9)
    ax.plot(2.2, 0, "o", color=NAVY, ms=8)
    ax.text(P[0] + 0.1, P[1] - 0.3, "point (x, y, z)", ha="center", va="top")
    ax.text(2.45, 0.12, "pixel (u, v)", ha="left", va="bottom", color=RED)
    ax.text(2.45, -0.18, "principal point (cx, cy)", ha="left", va="top", color=NAVY)
    ax.text(2.2, 1.95, "image", ha="center", va="bottom", color=NAVY)
    arrow(ax, (0, -1.25), (2.2, -1.25), style="<|-|>", ms=12, lw=1.5)
    ax.text(1.1, -1.42, "f = 644 px", ha="center", va="top")
    ax.text(-0.3, 0.62, "camera", ha="center", va="bottom")
    ax.text(10.4, 0.15, "z", ha="right", va="bottom", color="#5A5A5A")
    # (b) distortion displacement of the real D456 factory model
    u, v = np.meshgrid(np.linspace(0, w - 1, 161), np.linspace(0, h - 1, 91))
    pts = np.stack([u.ravel(), v.ravel()], 1)
    xn = (pts - K[:2, 2]) / np.diag(K)[:2]
    dist, _ = cv2.projectPoints(np.hstack([xn, np.ones((len(xn), 1))]), np.zeros(3), np.zeros(3), K, D)
    disp = np.linalg.norm(dist.reshape(-1, 2) - pts, axis=1).reshape(u.shape)
    ax2 = fig.add_axes([0.13, 0.08, 0.66, 0.36])
    im = ax2.imshow(disp, extent=[0, w, h, 0], cmap="Blues", vmin=0, vmax=10, aspect="equal")
    cs = ax2.contour(u, v, disp, levels=[2, 4, 6, 8], colors=INK, linewidths=1.0)
    ax2.clabel(cs, fmt="%d px", fontsize=14, inline=True)
    ax2.set_xticks([0, 640, 1280]), ax2.set_yticks([0, 360, 720])
    ax2.tick_params(labelsize=14)
    ax2.set_title("D456 lens distortion: shift of each pixel", fontsize=15, pad=6)
    cax = fig.add_axes([0.82, 0.08, 0.03, 0.36])
    cb = fig.colorbar(im, cax=cax)
    cb.set_label("px", fontsize=14), cb.ax.tick_params(labelsize=14)
    save(fig, "principle_intrinsics.png")
    return float(disp.max())


# ------------------------------------------------------------------------------------------- 2 depth (stereo)
def fig_depth():
    fig = plt.figure(figsize=(6.0, 3.3), dpi=200)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-3.3, 3.3), ax.set_ylim(-0.55, 2.95), ax.axis("off")
    cams = {"left IR": -1.6, "right IR": 1.6}
    P = np.array([0.55, 2.55])
    ax.plot([-3.1, 3.1], [2.55, 2.55], color=GREY, lw=4, solid_capstyle="butt")
    ax.text(3.1, 2.68, "surface", ha="right", va="bottom", color="#5A5A5A")
    ax.plot(*P, "o", color=RED, ms=10, zorder=5)
    ax.text(P[0] + 0.12, P[1] + 0.12, "dot", ha="left", va="bottom", color=RED)
    for name, x in cams.items():
        ax.add_patch(Polygon([[x - 0.32, -0.05], [x + 0.32, -0.05], [x, 0.35]], closed=True, color=NAVY))
        ax.plot([x - 0.55, x + 0.55], [0.75, 0.75], color=NAVY, lw=3)          # image line
        ax.plot([x, P[0]], [0.35, P[1]], color=RED, lw=1.8)
        xi = x + (P[0] - x) * (0.75 - 0.35) / (P[1] - 0.35)
        ax.plot(xi, 0.75, "o", color=RED, ms=7)
        ax.plot([x, x], [0.35, 0.95], color="#5A5A5A", lw=1, ls="--")
        ax.text(x, -0.12, name, ha="center", va="top")
    ax.add_patch(Polygon([[-0.22, -0.05], [0.22, -0.05], [0.22, 0.25], [-0.22, 0.25]], closed=True, color=TEAL))
    for dx in (-1.3, -0.6, 0.6, 1.3):
        ax.plot([0, dx * 1.4], [0.25, 2.55], color=TEAL, lw=1, ls=":")
    ax.text(0, -0.12, "projector", ha="center", va="top", color=TEAL)
    arrow(ax, (-1.6, 0.52), (1.6, 0.52), style="<|-|>", ms=12, lw=1.4)
    ax.text(-0.9, 0.42, "B = 95 mm", ha="center", va="top")
    arrow(ax, (-2.9, 0.35), (-2.9, 2.55), style="<|-|>", ms=12, lw=1.4)
    ax.text(-2.8, 1.45, "z", ha="left", va="center")
    save(fig, "principle_depth.png")


# ------------------------------------------------------------------------------------------- 3 hand-eye axes
def fig_handeye():
    def proj(v, o):
        c, s = np.cos(np.radians(30)), np.sin(np.radians(30))
        return np.array([o[0] + (v[0] - v[1]) * c, o[1] + v[2] + (v[0] + v[1]) * s * 0.6])

    def rot(axis, ang):
        axis = np.asarray(axis, float) / np.linalg.norm(axis)
        Kx = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        return np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx

    fig = plt.figure(figsize=(5.6, 4.7), dpi=200)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-0.3, 6.3), ax.set_ylim(-0.75, 5.3), ax.axis("off"), ax.set_aspect("equal")
    RX = rot([0.25, 0.35, 1.0], np.radians(150))
    b = [np.array([0.95, 0.15, 0.85]), np.array([-0.2, 0.95, 0.7])]
    frames = [("robot base", (1.3, 1.7), np.eye(3), "b"), ("camera", (4.7, 1.7), RX, "a")]
    for name, o, R, sym in frames:
        for k, e in enumerate(np.eye(3)):
            arrow(ax, proj(np.zeros(3), o), proj(R @ e * 0.55, o), color="#7F7F7F", lw=1.3, ms=10)
        for vec, col, idx in zip(b, (RED, TEAL), ("1", "2")):
            tip = proj(R @ vec * 1.35, o)
            arrow(ax, proj(np.zeros(3), o), tip, color=col, lw=3, ms=18)
            ax.text(*(tip + np.array([0.08, 0.06])), f"${sym}_{idx}$", color=col, fontsize=18, ha="left", va="bottom")
        ax.text(o[0], 0.55, name, ha="center", va="top", fontsize=16, fontweight="bold")
    ax.text(1.3, 0.1, "flange turns\nabout $b_1$, then $b_2$", ha="center", va="top", linespacing=1.3)
    ax.text(4.7, 0.1, "board turns\nabout $a_i = R_X\\, b_i$", ha="center", va="top", linespacing=1.3)
    ax.add_patch(FancyArrowPatch((1.7, 3.85), (4.3, 3.85), connectionstyle="arc3,rad=-0.35", arrowstyle="-|>",
                                 mutation_scale=22, color=NAVY, lw=2.5))
    ax.text(3.0, 4.75, "$R_X$ turns the robot's axes onto the camera's", ha="center", va="bottom", color=NAVY)
    save(fig, "principle_handeye.png")


if __name__ == "__main__":
    mx = fig_intrinsics()
    fig_depth()
    fig_handeye()
    (A / "principle_numbers.json").write_text(json.dumps({"distortion_max_shift_px": round(mx, 2)}, indent=1) + "\n")
    print(f"wrote principle_intrinsics/depth/handeye.png; max distortion shift {mx:.2f} px")
