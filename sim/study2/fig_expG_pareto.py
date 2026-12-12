"""SiT Study 2 Figure (G): tilt fidelity against the FEA vs cost, point contact vs tuned Newton hydroelastic.
Error: tilt CoP RMS against the FEA (E0) on G1's 13 conditions (5 N). Cost: simulated seconds per wall second and peak
memory of the run (point: E6 coupon, flat block, 4,096 worlds; hydroelastic: G, tilted blocks, its own batch).
Hollow markers: failed the tilted-rim test in the corresponding reliability battery, or not all 13 conditions valid.
Two panels, no connecting lines (different workloads are not a frontier).
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

D = Path(__file__).resolve().parents[2] / "report/SiT/data"
OUT = Path(__file__).resolve().parents[2] / "report/SiT/figures/study2/figG_fidelity_cost.png"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
MARK = {"C": "o", "F": "s", "W": "^", "bump_s6": "D"}
T = [("x", t) for t in (0.0, 0.5, 1.0, 2.0, 4.0, -1.0, -4.0)] + [("y", t) for t in (0.5, 1.0, 2.0, 4.0, -1.0, -4.0)]


def fea():
    out = {}
    for f in sorted((D / "study2_fea").glob("f2_tilt*.json")):
        for k, v in json.loads(f.read_text()).items():
            p = k.split("|")
            if len(p) == 11 and p[6] == "E1" and p[10] == "xy0,0" and p[4] == "F5" and v.get("valid"):
                out[(p[1], p[3], float(p[5]))] = v
    return out


def main():
    ref = fea(); nom = json.loads((D / "study2_expE_tilt_nominal.json").read_text()); cost = json.loads((D / "study2_expE_cost.json").read_text())
    rel = {**json.loads((D / "study2_expE5_reliability.json").read_text()), **json.loads((D / "study2_expC_sensitivity.json").read_text())}
    pts = []
    for p, mc in (("C", 0), ("C", 1), ("F", 0), ("F", 1), ("W", 0), ("bump_s6", 0)):
        e = []
        for ax, th in T:
            m = nom.get(f"mujoco|{p}|{mc}|{ax}|5.0|{th}"); r = ref.get((p, ax, th))
            if m and r:
                i = 1 if ax == "x" else 0; e.append(m["cop_vertical_mm"][i] - r["cop_vertical_mm"][i])
        c = cost[f"point|{p}|mccd{mc}|n4096"]
        rr = rel.get(f"{p}|mccd{mc}|nominal") or rel.get(f"{p}|mccd{mc}|train12ms")
        ok = rr is not None and all(s == "held" for _, s, _ in rr["reliability"]["rim"]) and rr["reliability"]["squeeze_max_spin"] < 20
        pts.append(("point + MCCD" if mc else "point", p, float(np.sqrt(np.mean(np.square(e)))), c["sim_s_per_wall_s"], c["mempool_high_MiB"], ok and len(e) == 13))
    for f in ("study2_expG1_newton_hydro_summary.json", "study2_expG_seq_summary.json"):
        for k, v in json.loads((D / f).read_text()).items():
            if v["cop_rms_vs_fea_mm"] is None or v["of"] < 13:  # fewer than 13 worlds cannot hold the 13 conditions
                continue
            ok = v["valid"] == v["of"] == 13 and v["reduce"] and v["substeps"] == 4 and not v["hydro_config"]  # rim held only at the base setting
            pts.append(("Newton hydroelastic", v["pad"], v["cop_rms_vs_fea_mm"], v["sim_s_per_wall_s"], v["mempool_MiB"], ok))
    fig, axs = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    col = {"point": BLUE, "point + MCCD": ORANGE, "Newton hydroelastic": AQUA}
    for ax, idx, lab in ((axs[0], 3, "Simulated seconds per wall-clock second (log)"), (axs[1], 4, "Peak GPU memory of the run [MiB] (log)")):
        for kind, p, err, sps, mem, ok in pts:
            x = sps if idx == 3 else mem
            ax.scatter(x, err, s=46, marker=MARK[p], facecolor=col[kind] if ok else "white", edgecolor=col[kind], linewidth=1.6, zorder=3)
        ax.set_xscale("log"); ax.set_xlabel(lab, color="#666666")
        ax.grid(True, which="major", color="#e6e6e6", linewidth=0.8); ax.set_axisbelow(True)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    axs[0].set_ylabel("Tilt CoP RMS vs FEA, 5 N [mm]", color="#666666")
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker="o", ls="", color=c, label=k) for k, c in col.items()]
    h += [Line2D([], [], marker=m, ls="", color="#666666", mfc="none", label={"bump_s6": "S6"}.get(p, p)) for p, m in MARK.items()]
    h += [Line2D([], [], marker="o", ls="", color="#666666", mfc="white", label="hollow: failed rim / squeeze or < 13 valid")]
    axs[1].legend(handles=h, frameon=False, fontsize=8, loc="upper right")
    fig.suptitle("Point contact on designed surfaces vs tuned hydroelastic: fidelity and cost (different workloads; no frontier drawn)", fontsize=10)
    fig.tight_layout(); OUT.parent.mkdir(parents=True, exist_ok=True); fig.savefig(OUT, dpi=160)
    print(OUT)


if __name__ == "__main__":
    main()
