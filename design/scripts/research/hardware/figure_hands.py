#!/usr/bin/env python3
"""Research joint design: one front design's O, CoDe and Skeleton fingers, drawn like Study 3's ``figure_hands``.

    python scripts/research/hardware/figure_hands.py [--front ma_convergence] [--seed 2] [--pick code] [--to 5 7 9]

Per pad thickness ``h``, top row: O (3 mm), CoDe (h mm) and Skeleton (h mm) in the proximal link frame at flexions
0, 40, 80 and 120 deg with the fingertip path; bottom row: (d) fingertip paths (skeleton motion), (e) contact paths
in the proximal contact face's frame, (f) distance from O at each flexion (contact point and fingertip). The design
is the one ``study3_hands.py`` picks (the seed's best ``<pick>_score``), so the figure shows Study 3's research hands.

Writes ``report/research/figures/research_hands_<front>_s<seed>_h3to<h>.png``.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
for p in (ROOT, HERE, ROOT / "scripts" / "study", ROOT / "scripts" / "study" / "study3_trajectory",
          ROOT / "scripts" / "study" / "exploratory"):
    sys.path.insert(0, str(p))
import joint  # noqa: E402
from figure_hands import draw_finger  # noqa: E402
from core.optimization.analysis.contact_kinematics import paths  # noqa: E402

COLORS = {"O": "#5f6368", "CoDe": "#1f6fd1", "Skeleton": "#d9640f"}
KEYS = {"O": "o", "CoDe": "code_{h}", "Skeleton": "skeleton_{h}"}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--front", default="ma_convergence")
    ap.add_argument("--seed", default="2")
    ap.add_argument("--pick", choices=("code", "skeleton"), default="code")
    ap.add_argument("--to", type=int, nargs="+")
    args = ap.parse_args(argv)
    settings = yaml.safe_load((HERE / "joint.yaml").read_text())
    base, cfg = joint.joint_config(settings, settings["thickness_mm"])
    front = ROOT / settings["output"] / args.front / "front.csv"
    row = min((r for r in csv.DictReader(front.open()) if r["seed"] == args.seed),
              key=lambda r: float(r[f"{args.pick}_score"]))
    q_req = math.radians(120.0)
    plt.rcParams.update({"font.size": 8, "axes.spines.top": False, "axes.spines.right": False})
    for h in args.to or [int(t) for t in settings["thickness_mm"]]:
        hands = {}
        for name, key in KEYS.items():
            k = key.format(h=h)
            hands[name] = (tuple(float(v) for v in row[f"x_{k}"].split(";")), cfg.of(k), 3.0 if k == "o" else float(h),
                           float(row[f"c_pad_{k}"]), float(row[f"ma_{k}"]))
        traj = {k: paths(base, x, c, samples=241) for k, (x, c, *_) in hands.items()}
        d_c = {k: np.linalg.norm(np.asarray(traj[k]["contact"]) - np.asarray(traj["O"]["contact"]), axis=1) for k in hands}
        d_s = {k: np.linalg.norm(np.asarray(traj[k]["tip"]) - np.asarray(traj["O"]["tip"]), axis=1) for k in hands}
        qdeg = np.degrees(np.asarray(traj["O"]["q"]))

        fig = plt.figure(figsize=(12, 8.2), constrained_layout=True)
        grid = fig.add_gridspec(2, 3)
        for i, (k, (x, c, t, cov, ma)) in enumerate(hands.items()):
            ax = fig.add_subplot(grid[0, i])
            draw_finger(ax, x, c, t, COLORS[k], q_req)
            ax.set_title(f"({'abc'[i]}) {k}, {t:g} mm pads\nC̄_pad {cov:.3f}, MA_wc {ma:.2f}", loc="left", color=COLORS[k])
            ax.set_aspect("equal")
            ax.set_xlim(-5, 105)
            ax.set_ylim(-65, 30)
            ax.axhline(0, color="#bbb", lw=0.5)
            ax.set_xlabel("x from the MCP axis (mm)")
            if i == 0:
                ax.set_ylabel("z, dorsal up (mm)")

        ax = fig.add_subplot(grid[1, 0])
        for k in hands:
            tip = np.asarray(traj[k]["tip"])
            ax.plot(tip[:, 0], tip[:, 1], color=COLORS[k], lw=1.6, label=k)
        ax.set_title("(d) fingertip over 0-120° (skeleton motion)", loc="left")
        ax.set_aspect("equal")
        ax.set_xlabel("x (mm)")
        ax.set_ylabel("z (mm)")
        ax.legend(frameon=False)

        ax = fig.add_subplot(grid[1, 1])
        for k in hands:
            cp = np.asarray(traj[k]["contact"])
            ax.plot(cp[:, 0], cp[:, 1], color=COLORS[k], lw=1.6, label=k)
            for qd in (0, 40, 80, 120):
                j = int(np.argmin(np.abs(qdeg - qd)))
                ax.plot(*cp[j], "o", ms=3, color=COLORS[k])
                if k == "O":
                    ax.annotate(f"{qd}°", cp[j], textcoords="offset points", xytext=(5, -2), fontsize=7, color="#444")
        ax.set_title("(e) contact path in the proximal contact face's frame", loc="left")
        ax.set_aspect("equal")
        ax.set_xlabel("along the proximal face (mm)")
        ax.set_ylabel("off the proximal face (mm)")
        ax.legend(frameon=False)

        ax = fig.add_subplot(grid[1, 2])
        for k in ("CoDe", "Skeleton"):
            ax.plot(qdeg, d_c[k], color=COLORS[k], lw=1.8, label=f"{k}: contact (Δ_prox {d_c[k].max():.2f} mm)")
            ax.plot(qdeg, d_s[k], color=COLORS[k], lw=1.2, ls="--", label=f"{k}: fingertip (Δ_skel {d_s[k].max():.2f} mm)")
        ax.set_title("(f) distance from O at the same flexion", loc="left")
        ax.set_xlabel("flexion q (deg)")
        ax.set_ylabel("mm")
        ax.set_xlim(0, 120)
        ax.set_ylim(bottom=0)
        ax.legend(frameon=False, fontsize=7)
        ax.grid(alpha=0.3)

        fig.suptitle(f"Research joint design ({args.front}, seed {args.seed}, best {args.pick}): "
                     f"O (3 mm) and its CoDe and Skeleton redesigns for {h} mm pads", x=0.01, ha="left", fontsize=10)
        out = ROOT.parent / "report" / "research" / "figures" / f"research_hands_{args.front}_s{args.seed}_h3to{h}.png"
        out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out, dpi=170)
        plt.close(fig)
        print(out, {k: (round(d_c[k].max(), 2), round(d_s[k].max(), 2)) for k in ("CoDe", "Skeleton")})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
