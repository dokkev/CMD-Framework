"""SiT Study 2 Experiment A figure: representation error against feature count, and against the reference's own
support travel (utility). Data report/SiT/data/study2_analysis/expA_screen.json.

    uv run python scripts/stay_in_touch/study2_expA_figure.py"""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[3]
d = json.loads((ROOT / "report/SiT/data/study2_analysis/expA_screen.json").read_text())
INK, MUTED = "#1f2328", "#6e7781"
def kind(n):
    if n in ("F", "C", "flat", "F+mccd", "C+mccd"): return "smooth", "#cf222e"
    if n == "W": return "W", "#8250df"
    if "base" in n: return "bumps on a curved base", "#0969da"
    if "staggered" in n: return "staggered bumps", "#1a7f37"
    return "bump grid", "#bf8700"
label = {"bump_p6_R1.5_e0.8_staggered": "stagg. p6", "bump_p6_R1.5_e0.8_grid_base3.2": "curved p6", "bump_p4_R1.5_e0.8_grid_base3.2": "curved p4",
         "bump_p8_R1.5_e0.8_grid": "p8", "bump_p4_R1.5_e0.8_grid": "p4 (current)", "bump_p2_R1.5_e0.8_grid": "p2", "bump_p3_R1.5_e0.8_grid": "p3",
         "bump_p6_R1.5_e0.8_grid": "p6", "W": "W", "F": "F", "C": "C", "flat": "flat", "F+mccd": "F+mCCD", "C+mccd": "C+mCCD"}
fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
seen = set()
for n, r in d.items():
    if n.startswith("_"): continue
    b = r["objects"]["block16"]; k, c = kind(n)
    for ax, x in ((axs[0], max(r["features"], 1)), (axs[1], b["ref_cop_shift_4deg_mm"])):
        ax.errorbar(x, b["cop_rms_mean_mm"], yerr=[[0], [b["cop_rms_worst_mm"] - b["cop_rms_mean_mm"]]], fmt="o", color=c, ms=6, capsize=2,
                    label=k if (k not in seen and ax is axs[0]) else None)
        if n in label:
            ax.annotate(label[n], (x, b["cop_rms_mean_mm"]), xytext=(4, 3), textcoords="offset points", fontsize=7.5, color=INK)
    seen.add(k)
axs[0].set_xscale("log"); axs[0].set_xlabel("collision shapes on the pad (log)", color=INK)
axs[1].set_xlabel("reference CoP travel at 4 deg (mm): how far the support can move (utility)", color=INK)
for ax in axs:
    ax.set_ylabel("CoP error vs own surface, mean over positions (mm)\nbar: worst position", color=INK)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
axs[0].legend(fontsize=8, frameon=False)
axs[0].set_title("representation error vs feature count", color=INK, fontsize=10); axs[1].set_title("representation error vs mechanical utility", color=INK, fontsize=10)
fig.text(0.01, 0.005, "Analytical screen: 16 x 16 mm block, 2 and 5 N, +-0.25-4 deg about both axes, 5 positions in a feature cell; reference = Winkler foundation on each pad's own surface; "
         "sparse = one equal-stiffness spring per collision shape.", fontsize=7.5, color=MUTED)
fig.tight_layout(rect=(0, 0.04, 1, 1)); out = ROOT / "report/SiT/figures/study2/figB_expA_screen.png"; fig.savefig(out, dpi=160); print("wrote", out)
