"""SiT Study 2B: how well do ideal sparse contact sets represent a continuous contact under preload and tilt?

Reference: a rigid 16 x 16 mm block on a flat unilateral Winkler foundation, k_a = 1e9 Pa/m (the Newton/Drake pad
stiffness per unit area), tilted by theta about x, preload F = 2 and 5 N; exact (``Foundation``, fine grid).
Ideal discrete sets (independent normal springs, parallel normals, total stiffness equal to the reference's k_a A so
the normal stiffness matches by construction), contacts on the block face across y:
- 1 centre point; 2 at the 2-point Gauss nodes +-L/(2 sqrt 3) (match the second moment in full contact);
- 2 at the edges +-L/2 (where multi-CCD places a flat face's contacts, S2-31); 4, 8, 16 uniform cell centres;
- 2 x 2 grid at the 2D Gauss nodes (separate check of the second-moment rule in 2D).
Per set and preload, over tilts 0..4 deg: CoP across the tilt axis, the moment about the block centre, the
small-tilt rotational stiffness at fixed preload (central difference at 0), and the RMS CoP error against the
reference over tilts 0.25..4 deg. Writes JSON and Figure A/B.

    uv run python scripts/stay_in_touch/study2_sparse_representation.py
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from core.contact_mechanics import discrete as dc
from core.contact_mechanics.foundation import Block, Foundation
from core.contact_surface import PadGeometry

MM = 1e-3
KA = 1e9
L = 16 * MM
A = L * L
TILTS = np.array([0.0, 0.05, 0.1, 0.25, 0.5, 1.0, 2.0, 4.0])
ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "report/SiT/data/study2_analysis/sparse_representation.json"
FIG = ROOT / "report/SiT/figures/study2/figA_sparse_representation.png"


def sets():
    a = dc.two_point_matching(L)
    u = lambda n: (np.arange(n) + 0.5) / n * L - L / 2
    line = lambda ys: np.column_stack([np.zeros(len(ys)), ys])
    g = L / (2 * np.sqrt(3))
    return {"1 centre": line([0.0]), "2 Gauss (+-L/2sqrt3)": line([-a, a]), "2 edges (+-L/2)": line([-L / 2, L / 2]),
            "4 uniform": line(u(4)), "8 uniform": line(u(8)), "16 uniform": line(u(16)),
            "2x2 Gauss": np.array([[sx * g, sy * g] for sx in (-1, 1) for sy in (-1, 1)])}


def main():
    f = Foundation(PadGeometry("flat"), k_a=KA, n=1200)
    blk = Block(L / 2, L / 2)
    out = {"_meta": {"k_a_Pa_per_m": KA, "block_mm": [16, 16], "tilts_deg": TILTS.tolist(), "script": "design/scripts/stay_in_touch/study2_sparse_representation.py",
                     "assumptions": "independent normal springs, parallel normals, fixed positions, small rotation, no friction; equal total stiffness k_a A"}}
    for F in (2.0, 5.0):
        ref = []
        for t in TILTS:
            th = np.radians(t); d = f.equilibrium(blk, F, alpha=(th, 0.0)); Fw, M, area, cop = f.wrench(blk, (d, th, 0.0))
            ref.append({"cop_y_mm": cop[1] / MM, "Mx_Nmm": M[0] / MM, "active_area_frac": area / A})
        Kref = f.stiffness(blk, (f.equilibrium(blk, F), 0.0, 0.0))
        out[f"continuous|F{F:g}"] = {"tilts": ref, "K_rot_full_contact_Nm_per_rad": float(dc.schur_rotational(Kref)[0, 0]),
                                     # lift-off: the edge's compression d0 - theta L/2 reaches 0, with d0 = F / (k_a A)
                                     "liftoff_tilt_deg": float(np.degrees(F / (KA * A) / (L / 2)))}
        for name, xy in sets().items():
            k = np.full(len(xy), KA * A / len(xy)); rows = []
            for t in TILTS:
                th = np.radians(t); d = dc.preload_equilibrium(xy, k, F, (th, 0.0)); fi, act, G = dc.respond(xy, k, (d, th, 0.0))
                rows.append({"cop_y_mm": float((fi * xy[:, 1]).sum() / fi.sum() / MM), "Mx_Nmm": float((xy[:, 1] * fi).sum() / MM), "active": int(act.sum())})
            Kr = dc.schur_rotational(dc.stiffness(xy, k))[0, 0]
            e = [r["cop_y_mm"] - q["cop_y_mm"] for r, q, t in zip(rows, ref, TILTS) if t >= 0.25]
            out[f"{name}|F{F:g}"] = {"tilts": rows, "K_rot_full_contact_Nm_per_rad": float(Kr), "cop_rms_mm_0.25_4deg": float(np.sqrt(np.mean(np.square(e))))}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, indent=1))
    figure(out)
    for k, v in out.items():
        if not k.startswith("_"):
            print(f"{k:28s} K_rot {v['K_rot_full_contact_Nm_per_rad']:8.3f} N m/rad  " + (f"CoP RMS {v['cop_rms_mm_0.25_4deg']:.2f} mm" if "cop_rms_mm_0.25_4deg" in v else f"lift-off at {v['liftoff_tilt_deg']:.3f} deg"))


def figure(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    INK, MUTED = "#1f2328", "#6e7781"
    styles = {"1 centre": ("#cf222e", "-"), "2 edges (+-L/2)": ("#0969da", "-"), "2 Gauss (+-L/2sqrt3)": ("#8250df", "-"),
              "4 uniform": ("#1a7f37", "--"), "16 uniform": ("#1a7f37", "-")}
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.2))
    for j, F in enumerate((2.0, 5.0)):
        ax = axs[j]
        ax.plot(TILTS, [r["cop_y_mm"] for r in out[f"continuous|F{F:g}"]["tilts"]], color=INK, lw=2.5, label="continuous foundation")
        for name, (c, ls) in styles.items():
            ax.plot(TILTS, [r["cop_y_mm"] for r in out[f"{name}|F{F:g}"]["tilts"]], color=c, ls=ls, lw=1.8, marker="o", ms=3, label=name)
        ax.set_xscale("symlog", linthresh=0.05); ax.set_xticks([0, 0.05, 0.1, 0.25, 0.5, 1, 2, 4]); ax.set_xticklabels(["0", ".05", ".1", ".25", ".5", "1", "2", "4"])
        ax.set_title(f"centre of pressure, preload {F:g} N", color=INK, fontsize=10); ax.set_xlabel("block tilt (deg)", color=INK)
        ax.set_ylabel("CoP across the tilt axis (mm)", color=INK); ax.axhline(8, color="#d0d7de", ls=":")
        lo = out[f"continuous|F{F:g}"]["liftoff_tilt_deg"]; ax.axvline(lo, color=MUTED, lw=0.8, ls="--"); ax.text(lo, 0.5, " lift-off", color=MUTED, fontsize=8)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        if j == 0:
            ax.legend(fontsize=7.5, frameon=False)
    ax = axs[2]
    names = ["1 centre", "2 edges (+-L/2)", "2 Gauss (+-L/2sqrt3)", "4 uniform", "8 uniform", "16 uniform"]
    Kc = out["continuous|F2"]["K_rot_full_contact_Nm_per_rad"]
    x = np.arange(len(names))
    ax.bar(x - 0.2, [out[f"{n}|F2"]["K_rot_full_contact_Nm_per_rad"] / Kc for n in names], 0.4, color="#0969da", label="full-contact K_rot / continuous")
    ax.bar(x + 0.2, [out[f"{n}|F2"]["cop_rms_mm_0.25_4deg"] / 8 for n in names], 0.4, color="#bf8700", label="CoP RMS error / half-width (0.25-4 deg, 2 N)")
    ax.axhline(1, color=INK, lw=0.8); ax.set_xticks(x); ax.set_xticklabels([n.replace(" (", "\n(") for n in names], fontsize=7.5)
    ax.set_title("equal normal stiffness, different spatial moments", color=INK, fontsize=10); ax.legend(fontsize=7.5, frameon=False)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    fig.text(0.01, 0.005, "Analytical: rigid 16 x 16 mm block on a unilateral Winkler foundation (k_a 1e9 Pa/m) vs independent normal springs with the same total stiffness. "
             "Lift-off: tilt beyond which part of the face separates.", fontsize=7.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.04, 1, 1)); FIG.parent.mkdir(parents=True, exist_ok=True); fig.savefig(FIG, dpi=160)


if __name__ == "__main__":
    main()
