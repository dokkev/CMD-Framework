"""Fig. 6 of the Stage 2 paper: the hardware results (paper-rss/writing-rules.md §6.1, user 2026-12-08).

DUMMY until measured: every hardware value below is a placeholder, and each panel carries a DUMMY mark. Replace the
values in HW with the bench and hand measurements and drop the marks; the simulated pull-out values (SIM) are the
paper's Table I numbers for the 7 mm hold.

    uv run --project design python paper-rss/figures/fig6_hardware.py

Panels: (a) bench and exchanged finger modules (photo placeholder); (b) tracked contact motion c(q) of O, CoDe and
Skeleton fingers, measured (markers) over the model (lines); (c) pull-out effect distortion E per finger, hardware
beside simulation; (d) a policy learned on O run on the redesigned hand, task deviation per finger.
"""
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "paper-rss" / "figures"))
from pngout import register_fonts, save_figure  # noqa: E402

DEST = ROOT.parent / "ContactCentricDesign-RSS2027" / "figures"
W, H = 7.16, 1.75
INK, INK2, LIGHT = "#111111", "#55534f", "#d9d9d6"
BLUE, TEAL, GREY, RED = "#0F4D92", "#42949E", "#767676", "#c62828"
HANDS = [("$O$", GREY), ("CoDe", BLUE), ("Skeleton", TEAL)]

# ---- placeholders (DUMMY): replace with measurements -----------------------------------------------------------------
SIM = {"CoDe": 10.0, "Skeleton": 222.0}                    # Table I, 7 mm hold (simulation, real)
HW = {"CoDe": 15.0, "Skeleton": 160.0}                     # DUMMY: pull-out E on the bench
HW_NOISE = 5.0                                             # DUMMY: O against O (repeat trials)
POLICY = {"$O$": 3.0, "CoDe": 12.0, "Skeleton": 45.0}      # DUMMY: task deviation of pi_O on the hand (O: repeat runs)
OFFSET = {"$O$": (0.0, 0.0), "CoDe": (0.4, 0.3), "Skeleton": (5.0, 2.5)}   # DUMMY: path change in F_prox (mm)

register_fonts()
plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Helvetica Light", "Nimbus Sans", "DejaVu Sans"],
                     "mathtext.fontset": "custom", "mathtext.rm": "Helvetica Light", "mathtext.it": "Nimbus Sans:italic",
                     "mathtext.bf": "Nimbus Sans:bold", "font.size": 7, "font.weight": "light", "axes.linewidth": 0.6,
                     "xtick.major.width": 0.6, "ytick.major.width": 0.6, "xtick.major.size": 2,
                     "ytick.major.size": 2, "axes.labelsize": 7, "xtick.labelsize": 6.3, "ytick.labelsize": 6.3})


def clean(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def dummy(ax):
    ax.text(0.5, 0.5, "DUMMY", transform=ax.transAxes, fontsize=16, color=RED, alpha=0.28, rotation=25,
            ha="center", va="center", family="Nimbus Sans", fontweight="bold", zorder=20)


fig = plt.figure(figsize=(W, H))
gs = fig.add_gridspec(1, 4, left=0.01, right=0.995, bottom=0.2, top=0.86, wspace=0.42, width_ratios=[1.25, 1, 1, 1])

# (a) photo placeholder
ax = fig.add_subplot(gs[0])
ax.add_patch(Rectangle((0, 0), 1, 1, transform=ax.transAxes, fc="#f2f2f0", ec=LIGHT, lw=0.6))
ax.text(0.5, 0.55, "bench photo:\nfinger on the slide,\nforce gauge, markers", transform=ax.transAxes, ha="center",
        va="center", fontsize=6.3, color=INK2)
ax.text(0.5, 0.15, "exchanged modules: $O$ | CoDe | Skeleton", transform=ax.transAxes, ha="center", fontsize=5.8,
        color=INK2)
ax.axis("off"); dummy(ax)
ax.set_title("(a) Bench and finger modules", fontsize=7, loc="left", pad=3)

# (b) contact motion: model line, tracked markers
ax = fig.add_subplot(gs[1])
q = np.radians(np.linspace(0, 120, 60))
base = np.stack([28 * np.cos(q) - 2 * np.sin(q), -28 * np.sin(q) - 2 * np.cos(q)], 1)
rng = np.random.default_rng(0)
for name, col in HANDS:
    dx, dz = OFFSET[name]
    path = base + np.outer(np.sin(q / 2), [dx, dz])
    ax.plot(*path.T, color=col, lw=1.0, label=name)
    k = slice(0, None, 6)
    ax.plot(*(path[k] + rng.normal(0, 0.3, path[k].shape)).T, ls="none", marker="o", ms=2.2, mfc="white", mec=col,
            mew=0.6)
ax.set_aspect("equal", adjustable="datalim"); clean(ax)
ax.set_xlabel(r"$x$ from the proximal pad (mm)"); ax.set_ylabel(r"$z$ (mm)")
ax.legend(fontsize=5.8, frameon=False, loc="upper left", handlelength=1.2, borderaxespad=0)
dummy(ax)
ax.set_title(r"(b) Contact motion $\mathbf{c}(q)$", fontsize=7, loc="left", pad=3)

# (c) pull-out effect distortion: hardware beside simulation
ax = fig.add_subplot(gs[2])
xs = np.arange(2)
names = ["CoDe", "Skeleton"]
cols = [BLUE, TEAL]
ax.bar(xs - 0.19, [SIM[n] for n in names], 0.36, color=cols, alpha=0.35, label="simulation")
ax.bar(xs + 0.19, [HW[n] for n in names], 0.36, color=cols, label="hardware")
ax.axhline(HW_NOISE, color=GREY, lw=0.6, ls=(0, (2, 2)))
ax.text(-0.45, HW_NOISE + 3, "$O$ repeat", fontsize=5.6, color=GREY, va="bottom", ha="left")
ax.set_xticks(xs, names); ax.set_ylabel("effect distortion, $E$ (%)"); clean(ax)
ax.legend(fontsize=5.8, frameon=False, loc="upper left", handlelength=1.0, borderaxespad=0)
dummy(ax)
ax.set_title("(c) Pull-out, two interfaces", fontsize=7, loc="left", pad=3)

# (d) learned policy on the hand
ax = fig.add_subplot(gs[3])
xs = np.arange(3)
ax.bar(xs, [POLICY[n] for n, _ in HANDS], 0.55, color=[c for _, c in HANDS])
ax.set_xticks(xs, [n for n, _ in HANDS]); ax.set_ylabel("task deviation (%)"); clean(ax)
dummy(ax)
ax.set_title(r"(d) Policy learned on $O$", fontsize=7, loc="left", pad=3)

save_figure(fig, DEST / "fig6.pdf")
print("fig6 ->", DEST / "fig6.pdf")
