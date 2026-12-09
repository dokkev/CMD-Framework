"""Stay in Touch: the joint experiments (rev vs cfl vs cfl_cont) against the Drake FEM pad (TPU).
Writes report/stay_in_touch/figures/joint_final.png.

(a) the three designs at q = 0 / 30 / 60 deg (run_004 CFL poses; rev on a fixed axis);
(b) press: share of conditions where the object ends inside the rigid joint structure (housings, bar), per simulator;
(c) press: |force direction - FEM's| at the face vs over the joint (end, quarter, middle), TPU FEM;
(d) traverse: deepest overlap with the rigid joint structure along the path, per simulator;
(e) traverse: z(x) of the sphere at 5 N, q = 0, every simulator, per design.
Rigid overlaps are geometric (joint_geometry.Section.rigid_overlap) from the logged object positions, the same rule
for every simulator."""
import json
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import joint_geometry as J  # noqa: E402

ISAAC = Path(__file__).resolve().parent.parent / "isaaclab" / "logs" / "stay_in_touch"
OUT = Path(__file__).resolve().parents[2] / "report" / "stay_in_touch" / "figures" / "joint_final.png"
DCOL = {"rev": "#8c8c8c", "cfl": "#d1495b", "cfl_cont": "#2e86ab"}
DLAB = {"rev": "Rev (fixed axis)", "cfl": "CFL (discrete pads)", "cfl_cont": "CFL continuous"}
SIMS = ["fem", "point", "hydro", "mjwarp", "newton_mesh"]
CMP = SIMS[1:]
MAT = "tpu"
SLAB = {"fem": "Drake FEM (reference)", "point": "Drake point", "hydro": "Drake hydro", "mjwarp": "MJWarp (training)", "newton_mesh": "Newton mesh"}


def load_press():
    rows = [r for r in json.loads(Path("logs/joint_press.json").read_text()) if r["model"] in ("point", "hydro") or r.get("mat") == MAT]
    rows += json.loads((ISAAC / "mjw_joint_press.json").read_text())
    rows += json.loads((ISAAC / "newton_joint_press_mesh.json").read_text())
    return [r for r in rows if "error" not in r and "sink_mm" in r]


def load_traverse():
    rows = [r for r in json.loads(Path("logs/joint_traverse.json").read_text()) if r["model"] in ("point", "hydro") or r.get("mat") == MAT]
    rows += json.loads((ISAAC / "mjw_joint_traverse.json").read_text())
    rows += json.loads((ISAAC / "newton_joint_traverse_mesh.json").read_text())
    return [r for r in rows if "traj" in r]


def rigid_final(r):
    S = J.section(r["variant"], r["q"])
    z0 = S.touching_z(r["obj"], r["x"])
    return S.rigid_overlap(r["obj"], np.array([r["x"] + r["slide_mm"], z0 - r["sink_mm"]]))


def main():
    press, trav = load_press(), load_traverse()
    fig = plt.figure(figsize=(15, 11))
    gs = fig.add_gridspec(3, 4, height_ratios=[0.75, 1.0, 1.05], hspace=0.45, wspace=0.32)
    # (a) geometry
    for c, q in enumerate(J.QS):
        ax = fig.add_subplot(gs[0, c])
        for d, dz in (("rev", 0.0), ("cfl", 0.0), ("cfl_cont", 0.0)):
            S = J.section(d, q)
            if d == "cfl_cont":
                for _, quad, kind, _ in S.pieces():
                    if kind == "bridge":
                        qq = np.vstack([quad, quad[:1]])
                        ax.fill(qq[:, 0], qq[:, 1], color=DCOL[d], alpha=0.8, lw=0)
                continue
            for _, quad, kind, _ in S.pieces():
                qq = np.vstack([quad, quad[:1]])
                ax.plot(qq[:, 0], qq[:, 1], color=DCOL[d], lw=1.2, ls="-" if d == "cfl" else "--")
            for _, cc, rr in S.circles:
                ax.add_patch(plt.Circle(cc, rr, color=DCOL[d], alpha=0.35, lw=0))
            for _, cc, h, a in S.boxes:
                R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
                co = cc + np.array([[-h[0], -h[1]], [h[0], -h[1]], [h[0], h[1]], [-h[0], h[1]]]) @ R.T
                ax.fill(co[:, 0], co[:, 1], color=DCOL[d], alpha=0.35, lw=0)
        ax.set_aspect("equal")
        ax.set_xlim(20, 82)
        ax.set_ylim(-14, 32)
        ax.set_title(f"(a) q = {q} deg   gap: rev {J.section('rev', q).gap:.1f} / CFL {J.section('cfl', q).gap:.1f} mm",
                     fontsize=9)
        ax.set_xticks([])
        ax.set_yticks([])
    axl = fig.add_subplot(gs[0, 3])
    axl.axis("off")
    for i, d in enumerate(J.DESIGNS):
        axl.plot([0, 0.15], [0.8 - 0.18 * i] * 2, color=DCOL[d], lw=3, ls="--" if d == "rev" else "-")
        axl.text(0.2, 0.8 - 0.18 * i, DLAB[d], va="center", fontsize=10)
    axl.text(0, 0.18, "pads: outlines; rigid housings / bar: shaded;\nbridge (CFL continuous): filled", fontsize=8.5)
    axl.set_xlim(0, 1)
    axl.set_ylim(0, 1)

    # (b) press: rigid contact share
    ax = fig.add_subplot(gs[1, 0:2])
    share = defaultdict(list)
    for r in press:
        share[(r["model"], r["variant"])].append(rigid_final(r) > 0.05)
    w = 0.17
    for i, d in enumerate(J.DESIGNS):
        vals = [100 * np.mean(share[(s, d)]) if share[(s, d)] else np.nan for s in SIMS]
        bars = ax.bar(np.arange(len(SIMS)) + (i - 1) * w, vals, w * 0.92, color=DCOL[d], label=DLAB[d])
        for b_, v in zip(bars, vals):
            ax.text(b_.get_x() + b_.get_width() / 2, v + 1, f"{v:.0f}", ha="center", fontsize=8)
    ax.set_xticks(range(len(SIMS)), [SLAB[s].replace(" (", "\n(") for s in SIMS], fontsize=8.5)
    ax.set_ylabel("press conditions ending in\nthe rigid joint structure (%)")
    ax.set_title("(b) press (90 conditions per design and simulator: q, object, position, 1 / 5 N)", fontsize=9.5)
    ax.legend(fontsize=8, frameon=False)
    ax.spines[["top", "right"]].set_visible(False)

    # (c) error vs FEM, face vs joint positions
    ax = fig.add_subplot(gs[1, 2:4])
    fem = {(r["variant"], r["q"], r["obj"], r["placement"], r["force"]): r["angle_deg"] for r in press if r["model"] == "fem"}
    data, pos, cols = [], [], []
    for zi, (zone, pls) in enumerate((("face", ("face-6", "face-2")), ("joint", ("end", "quarter", "middle")))):
        for si, s_ in enumerate(CMP):
            for di, d in enumerate(J.DESIGNS):
                v = [abs(r["angle_deg"] - fem[k]) for r in press if r["model"] == s_ and r["variant"] == d
                     and r["placement"] in pls and (k := (d, r["q"], r["obj"], r["placement"], r["force"])) in fem]
                data.append(v)
                pos.append(zi * 5.0 + si * 1.15 + (di - 1) * 0.32)
                cols.append(DCOL[d])
    bp = ax.boxplot(data, positions=pos, patch_artist=True, widths=0.28, whis=(10, 90), showfliers=False)
    for patch, c in zip(bp["boxes"], cols):
        patch.set_facecolor(c)
        patch.set_alpha(0.8)
    ax.set_xticks([zi * 5.0 + si * 1.15 for zi in range(2) for si in range(len(CMP))],
                  [SLAB[s_].split(" (")[0].replace(" ", "\n") for _ in range(2) for s_ in CMP], fontsize=7.5)
    for zi, zone in enumerate(("object on the pad face", "object over the joint")):
        ax.text(zi * 5.0 + 1.7, 1.02, zone, transform=ax.get_xaxis_transform(), ha="center", fontsize=9)
    ax.axvline(4.3, color="0.8", lw=1)
    ax.set_ylabel("|force direction - FEM| (deg)\nbox: p25-p75, whisker: p10-p90")
    ax.set_title("(c) press: error against the FEM pad (TPU)", fontsize=9.5, pad=14)
    ax.spines[["top", "right"]].set_visible(False)

    # (d) traverse: deepest rigid overlap
    ax = fig.add_subplot(gs[2, 0:2])
    tr = defaultdict(list)
    for r in trav:
        S = J.section(r["variant"], r["q"])
        a = np.array(r["traj"])
        a = a[a[:, 0] > 0.3]
        tr[(r["model"], r["variant"])].append(max(S.rigid_overlap(r["obj"], np.array([x, z])) for x, z in a[::4, 2:4]))
    for i, d in enumerate(J.DESIGNS):
        for j, s in enumerate(SIMS):
            v = tr.get((s, d), [])
            if not v:
                continue
            xs = j + (i - 1) * w + np.random.default_rng(0).uniform(-0.06, 0.06, len(v))
            ax.scatter(xs, v, s=10, color=DCOL[d], alpha=0.7, lw=0, label=DLAB[d] if j == 0 else None)
            ax.plot([j + (i - 1) * w - 0.1, j + (i - 1) * w + 0.1], [np.median(v)] * 2, color="k", lw=1.2)
    ax.set_xticks(range(len(SIMS)), [SLAB[s].replace(" (", "\n(") for s in SIMS], fontsize=8.5)
    ax.set_ylabel("deepest overlap with the rigid\njoint structure along the path (mm)")
    ax.set_title("(d) traverse across the joint (q, object; FEM at 5 N only): each dot one run, bar = median", fontsize=9.5)
    ax.legend(fontsize=8, frameon=False, markerscale=2)
    ax.spines[["top", "right"]].set_visible(False)

    # (e) z(x) traces
    for k, d in enumerate(("cfl", "cfl_cont")):
        ax = fig.add_subplot(gs[2, 2 + k])
        S = J.section(d, 0)
        xs = np.linspace(S.placements()["face-6"], 2 * S.placements()["middle"] - S.placements()["face-6"], 120)
        ax.plot(xs, [S.touching_z("sphere", x) for x in xs], color="k", lw=2.2, alpha=0.25, label="rigid geometry")
        for s, ls in zip(SIMS, ("-", "-", "--", "-", ":")):
            for r in trav:
                if r["model"] == s and r["variant"] == d and r["q"] == 0 and r["obj"] == "sphere" and r["force"] == 5.0:
                    a = np.array(r["traj"])
                    a = a[a[:, 0] > 0.3]
                    ax.plot(a[:, 2], a[:, 3], ls, lw=2.2 if s == "fem" else 1.1, color="k" if s == "fem" else None,
                            label=SLAB[s])
        ax.set_title(f"(e) {DLAB[d]}: sphere, q = 0, 5 N", fontsize=9.5)
        ax.set_xlabel("x along the finger (mm)")
        ax.set_ylabel("sphere centre z (mm)")
        ax.set_ylim(-2, 12)
        ax.legend(fontsize=7, frameon=False, loc="lower left")
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle("Stay in Touch, joint region: Rev vs CFL vs CFL continuous, against the Drake FEM pad (TPU)",
                 fontsize=12)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT, dpi=130, bbox_inches="tight")
    print(OUT)
    summ = {f"{s}|{d}": {"press_rigid_share": float(np.mean(share[(s, d)])) if share[(s, d)] else None,
                         "trav_rigid_median": float(np.median(tr[(s, d)])) if tr.get((s, d)) else None,
                         "trav_rigid_max": float(np.max(tr[(s, d)])) if tr.get((s, d)) else None}
            for s in SIMS for d in J.DESIGNS}
    print(json.dumps(summ, indent=1))
    (OUT.parent.parent / "data").mkdir(parents=True, exist_ok=True)
    (OUT.parent.parent / "data" / "joint_final.json").write_text(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
