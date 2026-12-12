"""SiT Study 4B figure: failures found per pad under the same search budget (2,048 episodes; held cube; MuJoCo-Warp 4.1),
random and learning-based (CEM) search, seed 0-2 runs pooled as mean; hatch = share reproduced on the CPU (of 20)."""
import glob
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

D = Path(__file__).resolve().parents[2] / "report/SiT/data/study4b/search41"
OUT = Path(__file__).resolve().parents[2] / "report/SiT/figures/study4b/fig_search_failures.png"
PADS = [("F", "F"), ("C", "C"), ("flat", "flat (box)"), ("W", "W"), ("bump_s6", "S6")]
BLUE, ORANGE = "#257de0", "#f47230"
agg = {}
for f in glob.glob(str(D / "*.json")):
    if f.endswith("_replay.json"):
        continue
    d = json.loads(Path(f).read_text())
    if d.get("multiccd"):
        continue
    r = Path(f.replace(".json", "_replay.json")); rep = None
    if r.exists():
        rr = json.loads(r.read_text()); rep = sum(x["reproduced"] for x in rr) / max(1, len(rr))
    agg.setdefault((d["pad"], d["method"]), []).append((d["failures"], rep))
fig, ax = plt.subplots(figsize=(7.5, 3.6))
x = np.arange(len(PADS)); w = 0.36
for j, (m, col, lab) in enumerate((("random", BLUE, "random search"), ("cem", ORANGE, "learning-based search (CEM)"))):
    vals = [np.mean([v[0] for v in agg.get((p, m), [(np.nan, None)])]) for p, _ in PADS]
    reps = [np.nanmean([v[1] for v in agg.get((p, m), []) if v[1] is not None] or [np.nan]) for p, _ in PADS]
    bars = ax.bar(x + (j - 0.5) * w, vals, w - 0.04, color=col, label=lab, edgecolor="white", linewidth=2)
    for b, v, rp in zip(bars, vals, reps):
        if np.isfinite(v):
            ax.text(b.get_x() + b.get_width() / 2, v + 25, f"{v:.0f}" + (f"\n{rp * 100:.0f}% CPU" if np.isfinite(rp) else ""), ha="center", va="bottom", fontsize=7.5, color="#444444")
ax.set_xticks(x); ax.set_xticklabels([n for _, n in PADS]); ax.set_ylabel("failures found in 2,048 episodes", color="#666666")
ax.set_ylim(0, 2300); ax.grid(axis="y", color="#e6e6e6"); ax.set_axisbelow(True)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
ax.legend(frameon=False, fontsize=8, loc="upper right")
ax.set_title("Held-cube failure search per pad (failure: > 2 mm penetration or pass-through while over the pad)", fontsize=9)
fig.tight_layout(); OUT.parent.mkdir(parents=True, exist_ok=True); fig.savefig(OUT, dpi=160); print(OUT)
