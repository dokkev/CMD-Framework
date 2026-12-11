"""Figure for docs/experimental/contact_penetration.md: contact_press.py's sink and force angle against where the
contact sits on the pad, per object, point / hydro / FEM.

    uv run python contact_figure.py logs/contact_press_rigid.json logs/contact_press_fem.json \
        --out ../../docs/experimental/figures/contact_penetration.png
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

COLORS = {"point": "#2a6fdb", "hydro": "#e07b00", "fem": "#222222"}
LABELS = {"point": "point", "hydro": "hydroelastic", "fem": "FEM (reference)"}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rows = [r for p in args.logs if p.exists() for r in json.loads(p.read_text())]
    objs = [o for o in ("sphere", "cylinder", "cube") if any(r["obj"] == o for r in rows)]
    fig, axes = plt.subplots(2, len(objs), figsize=(3.4 * len(objs), 5.0), squeeze=False)
    for j, obj in enumerate(objs):
        for model in ("point", "hydro", "fem"):
            rs = sorted((r for r in rows if r["obj"] == obj and r["model"] == model and "sink_mm" in r),
                        key=lambda r: r["s"])
            if not rs:
                continue
            s = [r["s"] for r in rs]
            kw = dict(color=COLORS[model], lw=1.6, marker="o", ms=3.5, label=LABELS[model])
            axes[0, j].plot(s, [min(r["sink_mm"], 4.0) for r in rs], **kw)
            axes[1, j].plot(s, [abs(r["angle_deg"]) for r in rs], **kw)
            lost = [r for r in rs if r["lost"]]
            axes[0, j].scatter([r["s"] for r in lost], [4.0] * len(lost), marker="x", color=COLORS[model], s=30, zorder=5)
        for i in range(2):
            ax = axes[i, j]
            ax.grid(alpha=0.3, lw=0.5)
            if obj == "cube":
                ax.set_xlabel("face tilt (deg) on the pad corner")
            else:
                ax.axvline(0.0, color="0.5", lw=0.8, ls="--")
                ax.axvline(2.0, color="0.5", lw=0.8, ls="--")
                ax.set_xlabel("face (mm) | corner | side")
        axes[0, j].set_title(obj)
        axes[0, j].set_ylim(0, 4.2)
    axes[0, 0].set_ylabel("sink at 1 N (mm)\n(x: pushed through, clipped)")
    axes[1, 0].set_ylabel("force direction error (deg)")
    axes[0, 0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=160)
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
