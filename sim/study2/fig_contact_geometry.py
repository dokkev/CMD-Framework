"""SiT Study 2 Figure 1 (R1): what contact geometry does the solver receive? Top view of the force-bearing contacts
(dot area ~ normal force) when a ball, a cylinder across the pad and a cube are pressed with 5 N on each pad,
with the equilibrium depth. Pad features drawn from the SSoT's collision shapes. Data:
report/SiT/data/study2_contact_geometry_mj41.json.

    uv run python study2/fig_contact_geometry.py report/SiT/figures/study2/fig1_contact_geometry.png"""
import json, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa
from core.contact_surface import collision_shapes, pad

ROOT = Path(__file__).resolve().parents[2]
G = json.loads((ROOT / "report/SiT/data/study2_contact_geometry_mj41.json").read_text())
ROWS = [("C", 0, "C half-ellipse\n1 contact (multi-CCD off)"), ("C", 1, "C half-ellipse\nmulti-CCD on"), ("F", 0, "F rounded flat\n1 contact (multi-CCD off)"),
        ("F", 1, "F rounded flat\nmulti-CCD on"), ("flat", 0, "flat box\n(primitive)"), ("W", 0, "W sine wave\n(crest hulls)"), ("bump", 0, "bump\n(sphere primitives)")]
COLS = [("sphere", "ball R10"), ("cylinder_across", "cylinder R5 x 16 across"), ("cube", "cube 10 mm")]
FOOT = {"sphere": ("circle", 10), "cylinder_across": ("rect", (5, 8)), "cube": ("rect", (5, 5))}
INK, MUTED, DOT, FEAT = "#1f2328", "#6e7781", "#0969da", "#d0d7de"
fig, axs = plt.subplots(len(ROWS), len(COLS), figsize=(8.2, 13.5))
for i, (p, mc, label) in enumerate(ROWS):
    shapes = collision_shapes(pad(p))
    for j, (o, title) in enumerate(COLS):
        ax = axs[i, j]; r = G[f"{p}|mccd{mc}|{o}"]
        ax.add_patch(Rectangle((-20, -9.5), 40, 19, fill=False, ec=FEAT, lw=1))
        for s in shapes:
            if s.kind == "sphere":
                ax.add_patch(Circle((s.pos[0] * 1e3, s.pos[1] * 1e3), 1.17, fc=FEAT, ec="none"))  # exposed cap radius sqrt(2 R e - e^2)
            elif s.kind == "hull" and p == "W":
                v = np.asarray(s.vertices) * 1e3; x0, y0 = s.pos[0] * 1e3, s.pos[1] * 1e3
                ax.add_patch(Rectangle((x0 + v[:, 0].min(), y0 + v[:, 1].min()), np.ptp(v[:, 0]), np.ptp(v[:, 1]), fc=FEAT, ec="none"))
        kind, sz = FOOT[o]
        if kind == "circle":
            ax.add_patch(Circle((0, 0), sz, fill=False, ec=MUTED, lw=0.8, ls="--"))
        else:
            ax.add_patch(Rectangle((-sz[0], -sz[1]), 2 * sz[0], 2 * sz[1], fill=False, ec=MUTED, lw=0.8, ls="--"))
        act = [c for c in r["contacts"] if c["active"]]
        if act:
            P = np.array([c["pos_mm"] for c in act]); f = np.array([c["fn_N"] for c in act])
            ax.scatter(P[:, 0], P[:, 1], s=20 + 120 * f / 5.0, c=DOT, edgecolors="white", linewidths=0.6, zorder=3)
        ax.text(0.03, 0.04, f"{r['n_active']} contact{'s' if r['n_active'] != 1 else ''}, depth {r['depth_mm']:.2f} mm", transform=ax.transAxes, fontsize=7.5, color=INK)
        ax.set_xlim(-13, 13); ax.set_ylim(-11, 11); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
        for s_ in ax.spines.values():
            s_.set_visible(False)
        if i == 0:
            ax.set_title(title, fontsize=9.5, color=INK)
        if j == 0:
            ax.set_ylabel(label, fontsize=8.5, color=INK, rotation=0, ha="right", va="center")
fig.text(0.01, 0.004, "Top view, pad 40 x 19 mm (outline), features grey, object footprint dashed. Blue: force-bearing contacts the solver "
         "generates at 5 N\n(area ~ normal force), native MuJoCo 4.1, each pad's calibrated stiffness (S2-20). Depth: object below the pad's top.",
         fontsize=7.5, color=MUTED)
fig.tight_layout(rect=(0.04, 0.03, 1, 1))
fig.savefig(sys.argv[1], dpi=160); print("wrote", sys.argv[1])
