"""SiT Study 2 Figure 2 (R2): what contact wrench can the solver represent? CoP against tilt for representative point
representations (calibrated) against the Drake hydroelastic reference, and the force-bearing contacts at +1 deg.
Data: report/SiT/data/study2_tilt_wrench_mj41.json, study2_drake_tilt_wrench.json. Output: PNG.

    uv run python study2/fig_tilt_wrench.py report/SiT/figures/study2/fig2_tilt_wrench.png"""
import json, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
P = json.loads((ROOT / "report/SiT/data/study2_tilt_wrench_drakecal_ramp_mj41.json").read_text())  # Drake-calibrated, load ramped (S2-35)
D = json.loads((ROOT / "report/SiT/data/study2_drake_tilt_wrench.json").read_text())
T = [-4, -2, -1, -0.5, -0.25, 0, 0.25, 0.5, 1, 2, 4]
RELIEF = {"W": 0.8, "bump": 0.8}
INK, MUTED = "#1f2328", "#6e7781"
COL = {"single point": "#cf222e", "multi-CCD": "#0969da", "structured": "#1a7f37", "reference": "#1f2328"}


def ok(p, r):
    if not r["settled"] or r["cop_mm"] != r["cop_mm"] or abs(r["cop_mm"]) > 8.0:
        return False
    return not (p in RELIEF and r["indentation_mm"] > RELIEF[p] + 0.05)


panels = [("F", "rounded flat F", [("F", 0, "single point", "-"), ("F", 1, "multi-CCD", "-")]),
          ("flat", "flat box (control)", [("flat", 0, "multi-CCD", "-"), ("split4", 0, "multi-CCD", "--")]),
          ("W", "sine wave W", [("W", 0, "structured", "-"), ("W", 1, "multi-CCD", "--")]),
          ("bump", "bump", [("bump", 0, "structured", "-")])]
fig, axs = plt.subplots(2, 4, figsize=(13, 6.2), sharex=True, sharey=True)
for col, (ref, title, series) in enumerate(panels):
    for row, F in enumerate((2, 5)):
        ax = axs[row, col]
        rr = "1" if ref == "bump" else "0.5"
        ax.plot(T, [D[f"{ref}|res{rr}|x|F{F}|t{t:g}"]["cop_y_mm"] for t in T], color=COL["reference"], lw=2, label="hydroelastic (Drake)")
        for p, mc, kind, ls in series:
            rs = [P[f"{p}|mccd{mc}|calibrated|x|F{F}|t{t:g}"] for t in T]
            y = [r["cop_mm"] if ok(p, r) else np.nan for r in rs]
            lab = {"F": "1 contact (multi-CCD off)" if mc == 0 else "multi-CCD on", "flat": "box", "split4": "box split in 4 (numerical)",
                   "W": "point, multi-CCD off" if mc == 0 else "point, multi-CCD on", "bump": "point (spheres)"}[p]
            ax.plot(T, y, color=COL[kind], lw=2, ls=ls, marker="o", ms=3, label=lab)
            bad = [t for t, r in zip(T, rs) if not ok(p, r)]
            if bad:
                ax.plot(bad, [0] * len(bad), "x", color=COL[kind], ms=8, mew=2)
        ax.axhline(0, color="#d0d7de", lw=0.8); ax.axhline(-8, color="#d0d7de", lw=0.8, ls=":"); ax.axhline(8, color="#d0d7de", lw=0.8, ls=":")
        ax.set_ylim(-9, 9); ax.grid(False)
        if row == 0:
            ax.set_title(title, color=INK, fontsize=11)
        if col == 0:
            ax.set_ylabel(f"F = {F} N\ncentre of pressure y (mm)", color=INK)
        if row == 1:
            ax.set_xlabel("block tilt about the pad's length (deg)", color=INK)
        if row == 0:
            ax.legend(fontsize=7.5, frameon=False, loc="upper right")
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
fig.text(0.01, 0.005, "Block 16 x 16 x 8 mm, pose held, free in height; point contact calibrated against Drake (S2-33), load ramped (S2-35). "
         "x on the zero line: no valid equilibrium (lodged in the features or not settled). Dotted: the block's edges (+-8 mm).",
         fontsize=8, color=MUTED)
fig.tight_layout(rect=(0, 0.03, 1, 1))
fig.savefig(sys.argv[1], dpi=160)
print("wrote", sys.argv[1])
