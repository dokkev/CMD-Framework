"""Stay in Touch figures (paper-iros/figure_blueprint.html), from measured data only; panels without data are DUMMY.

Inputs (git-ignored logs, processed into report/stay_in_touch/data/*.json, which are committed):
- Fig. 1: the MuJoCo-Warp audit of the walk policy (sim/isaaclab/logs/stay_in_touch/audit_walk_O_s20_raw*.npz).
- Fig. 2: the object-facing gap (Keep in Touch Eq. 1; the Study 3 hands; the prototype's trajectory.json) and the
  bridge elastica (design/output/stay_in_touch/bridge/elastica.json).
- Fig. 3: the static pad press (sim/drake/logs/contact_press_*.json) and the gap traverse (sit_stage1_classes.json).
- Figs. 4-5: DUMMY (numerical effort; per-morphology RL), not yet run.

    conda run -n cmd python paper-iros/figures/make_figures.py
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "paper-rss" / "figures"))
from pngout import register_fonts, save_figure  # noqa: E402

DEST = ROOT / "paper-iros" / "manuscript" / "figures"
DATA = ROOT / "report" / "stay_in_touch" / "data"
ISAAC = ROOT / "sim" / "isaaclab" / "logs" / "stay_in_touch"
DRAKE = ROOT / "sim" / "drake" / "logs"
BRIDGE = ROOT / "design" / "output" / "stay_in_touch" / "bridge"
INK, INK2, LIGHT = "#111111", "#55534f", "#d9d9d6"
BLUE, TEAL, GREY, RED, ORANGE = "#0F4D92", "#42949E", "#767676", "#c62828", "#D9822B"
W1, W2 = 3.5, 7.16

register_fonts()
plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Helvetica Light", "Nimbus Sans", "DejaVu Sans"],
                     "font.size": 7, "axes.titlesize": 7.5, "axes.labelsize": 7, "xtick.labelsize": 6.5,
                     "ytick.labelsize": 6.5, "legend.fontsize": 6.2, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.linewidth": 0.6, "lines.linewidth": 1.2})


def tag(ax, s):
    ax.text(-0.02, 1.04, s, transform=ax.transAxes, fontsize=8, fontweight="bold", ha="right", va="bottom")


def dummy(ax):
    ax.text(0.5, 0.5, "DUMMY", transform=ax.transAxes, fontsize=16, color=RED, alpha=0.35, ha="center", va="center",
            rotation=20, fontweight="bold")


# ---------------------------------------------------------------------------------------------------------------------
def fig1():
    raw = np.load(ISAAC / "audit_walk_O_s20_raw.npz", allow_pickle=True)
    chk = np.load(ISAAC / "audit_walk_O_s20_raw_check.npz")
    depth, al, labels = chk["depth"], chk["alive"], [str(s) for s in chk["labels"]]
    walked = raw["walked"] * 1e3
    is_pad = np.array([lab.endswith("_pad") for lab in labels])
    bar = np.array(["servo_link" in lab or "driver_link" in lab for lab in labels])
    pad_d = np.where(is_pad[None, None], depth, 0).max(2)
    bar_d = np.where(bar[None, None], depth, 0).max(2)
    regions = {
        "pads": (is_pad, 1.0),
        "PIP four-bar\nlinks": (bar, 0.2),
        "phalanx and\nMCP links": (np.array([lab.endswith("capsule") and not ("servo_link" in lab or "driver_link" in lab)
                                             for lab in labels]), 0.2),
        "palm": (np.array([lab.startswith("palm") for lab in labels]), 0.2),
    }
    share = {k: float((((np.where(m[None, None], depth, 0).max(2)) > eps) & al).sum() / al.sum())
             for k, (m, eps) in regions.items()}
    e = int(np.argmax(((bar_d > 0.2) & al).sum(0)))  # the episode with the most link intrusion
    t = np.arange(depth.shape[0]) / 30.0
    data = {"share_over_allowance": share, "episodes": int(al.shape[1]), "episode_shown": e,
            "walked_mm_median": float(np.median([walked[np.nonzero(al[:, k])[0].max(), k] for k in range(al.shape[1])])),
            "episodes_with_rigid_intrusion": int((((pad_d > 3.0) | (bar_d > 0.2)) & al).any(0).sum()),
            "series": {"t": t.tolist(), "walked_mm": walked[:, e].tolist(), "pad_mm": pad_d[:, e].tolist(),
                       "link_mm": bar_d[:, e].tolist()},
            "source": "sim/isaaclab/logs/stay_in_touch/audit_walk_O_s20_raw*.npz (spec v1)"}
    (DATA / "fig1_audit.json").write_text(json.dumps(data))

    fig = plt.figure(figsize=(W1, 2.6))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1], width_ratios=[1.35, 1], hspace=0.75, wspace=0.45,
                          left=0.24, right=0.86, bottom=0.14, top=0.94)
    ax = fig.add_subplot(gs[0, :])
    ax.plot(t, walked[:, e], color=BLUE, label="distance walked (mm)")
    ax.set_ylabel("walked (mm)", color=BLUE)
    ax.set_xlabel("time (s)")
    ax2 = ax.twinx()
    ax2.spines["right"].set_visible(True)
    ax2.plot(t, pad_d[:, e], color=GREY, lw=0.8, label="into a pad")
    ax2.plot(t, bar_d[:, e], color=RED, lw=0.8, label="into a PIP link")
    ax2.axhline(1.0, color=GREY, ls=":", lw=0.6)
    ax2.set_ylabel("overlap (mm)")
    ax2.legend(loc="upper left", frameon=False, ncol=2)
    tag(ax, "a")
    ax = fig.add_subplot(gs[1, :])
    names = list(share)
    ax.barh(range(len(names)), [100 * share[k] for k in names], color=[GREY, RED, TEAL, TEAL], height=0.6)
    ax.set_yticks(range(len(names)), names)
    ax.invert_yaxis()
    ax.set_xlabel("steps beyond the allowance (%)")
    for i, k in enumerate(names):
        ax.text(100 * share[k] + 1, i, f"{100 * share[k]:.0f}%", va="center", fontsize=6.2)
    tag(ax, "b")
    save_figure(fig, DEST / "fig1.pdf")
    plt.close(fig)
    return data


# ---------------------------------------------------------------------------------------------------------------------
def fig2():
    traj = json.loads((BRIDGE / "trajectory.json").read_text())
    ela = json.loads((BRIDGE / "elastica.json").read_text())
    P = traj["poses"]
    q = np.array([p["q"] for p in P])
    chord = np.array([p["chord_mm"] for p in P])
    data = {"prototype_face_gap_mm": {"q": q.tolist(), "gap": chord.tolist()},
            "fixed_axis_bound_mm": {t: 2 * t * math.tan(math.radians(60)) for t in (3, 5, 7, 9)},
            "elastica": {k: {kk: v[kk] for kk in ("strain_max", "tau_max_Nmm", "bulge_max_mm")} for k, v in ela.items()},
            "reference": traj["reference"]}
    (DATA / "fig2_geometry.json").write_text(json.dumps(data))

    fig, axs = plt.subplots(1, 3, figsize=(W2, 2.05), gridspec_kw={"width_ratios": [1.5, 1, 1.1], "wspace": 0.4})
    fig.subplots_adjust(left=0.07, right=0.99, bottom=0.25, top=0.9)
    ax = axs[0]
    for qq, a in ((0, 1.0), (60, 0.65), (120, 0.4)):
        p = P[qq]
        for rect in (p["prox_pad"], p["dist_pad"]):
            r = np.array(rect + [rect[0]])
            ax.fill(r[:, 0], r[:, 1], color=BLUE, alpha=0.18 * a + 0.05, lw=0)
            ax.plot(r[:, 0], r[:, 1], color=BLUE, lw=0.7, alpha=a)
        for c in ("A", "Ap", "B", "Bp"):
            ax.add_patch(plt.Circle(p[c], 4.0, fill=False, color=GREY, lw=0.5, alpha=a))
        ax.plot([p["A"][0], p["Bp"][0]], [p["A"][1], p["Bp"][1]], color=INK2, lw=1, alpha=a)
        ax.plot([p["Ap"][0], p["B"][0]], [p["Ap"][1], p["B"][1]], color=INK2, lw=1, alpha=a)
        ax.text(p["D_face"][0], p["D_face"][1] - 2.5, f"{qq}°", fontsize=6, color=INK2, ha="center")
    fr = np.array([p["D_face"] for p in P])
    ax.plot(fr[:, 0], fr[:, 1], color=RED, lw=0.9)
    ax.set_aspect("equal")
    ax.set_xlim(5, 95)
    ax.set_xlabel("x (mm), proximal frame")
    ax.set_ylabel("z (mm)")
    tag(ax, "a")
    ax = axs[1]
    ax.plot(q, chord, color=BLUE, label="CoDe prototype\n(pad ends)")
    for t, ls in ((3, ":"), (7, "--")):
        ax.axhline(2 * t * math.tan(math.radians(60)), color=GREY, ls=ls, lw=0.8)
        ax.text(152, 2 * t * math.tan(math.radians(60)) + 0.6, f"fixed axis, {t} mm pads", fontsize=5.8, color=GREY, ha="right")
    ax.set_xlabel("flexion q (deg)")
    ax.set_ylabel("object-facing gap (mm)")
    ax.set_xlim(0, 155)
    ax.legend(frameon=False, loc="lower left", bbox_to_anchor=(0.02, 0.02))
    tag(ax, "b")
    ax = axs[2]
    names = [("P1_h0.8", "flat\nmembrane"), ("P3-u3_h0.8", "fold\n3 mm"), ("P3-u6_h0.8", "fold\n6 mm")]
    x = np.arange(len(names))
    ax.bar(x - 0.18, [100 * ela[k]["strain_max"] for k, _ in names], width=0.36, color=BLUE, label="peak strain (%)")
    ax.bar(x + 0.18, [ela[k]["bulge_max_mm"] for k, _ in names], width=0.36, color=ORANGE, label="bulge (mm)")
    ax.axhline(10, color=GREY, ls=":", lw=0.7)
    ax.set_xticks(x, [n for _, n in names])
    ax.legend(frameon=False, loc="upper right")
    tag(ax, "c")
    save_figure(fig, DEST / "fig2.pdf")
    plt.close(fig)
    return data


# ---------------------------------------------------------------------------------------------------------------------
def fig3():
    press = json.loads((DRAKE / "contact_press_fem.json").read_text()) + json.loads(
        (DRAKE / "contact_press_rigid.json").read_text())
    cls = json.loads((DRAKE / "sit_stage1_classes.json").read_text())
    data = {"press": [r for r in press if "sink_mm" in r],
            "traverse": [r for r in cls if not r.get("error") and r.get("dt") == 1e-3]}
    (DATA / "fig3_benchmark.json").write_text(json.dumps(data))
    fig, axs = plt.subplots(1, 3, figsize=(W2, 1.95), gridspec_kw={"wspace": 0.42})
    fig.subplots_adjust(left=0.07, right=0.99, bottom=0.24, top=0.88)
    col = {"fem": INK, "point": BLUE, "hydro": ORANGE}
    lab = {"fem": "FEM pad (reference)", "point": "point", "hydro": "hydroelastic"}
    for j, (obj, ylab) in enumerate((("sphere", "sink at 1 N (mm)"), ("cylinder", "force direction error (deg)"))):
        ax = axs[j]
        for m in ("fem", "point", "hydro"):
            rs = sorted((r for r in data["press"] if r["obj"] == obj and r["model"] == m), key=lambda r: r["s"])
            y = [min(r["sink_mm"], 2.0) for r in rs] if j == 0 else [abs(r["angle_deg"]) for r in rs]
            ax.plot([r["s"] for r in rs], y, color=col[m], marker="o", ms=2, label=lab[m])
            if j == 0:
                lost = [r["s"] for r in rs if r["lost"]]
                ax.scatter(lost, [2.0] * len(lost), marker="x", color=col[m], s=12, zorder=5)
        ax.axvspan(0, 2, color=LIGHT, alpha=0.6, lw=0)
        ax.set_xlabel("face | edge | side, position (mm)")
        ax.set_ylabel(ylab)
        ax.set_title("sphere on a pad" if j == 0 else "cylinder on a pad", pad=2)
        tag(ax, "ab"[j])
    axs[0].legend(frameon=False, loc="center left", bbox_to_anchor=(0.0, 0.62))
    ax = axs[2]
    tr = data["traverse"]
    for (shape, er, ls, name) in (("cyl", 0.0, "-", "sharp edges"), ("cyl", 1.5, "--", "1.5 mm round")):
        for mode, c in (("roll", BLUE), ("slide", TEAL)):
            rs = sorted((r for r in tr if r["model"] == "point" and r["shape"] == shape and r["edge_r"] == er
                         and r["mode"] == mode), key=lambda r: r["gap"])
            ax.plot([r["gap"] for r in rs], [r["pad_max_mm"] for r in rs], color=c, ls=ls, marker="o", ms=2,
                    label=f"{mode}, {name}")
    ax.axhline(1.0, color=GREY, ls=":", lw=0.7)
    ax.axhline(3.0, color=RED, ls=":", lw=0.7)
    ax.text(24.5, 2.4, "pad thickness", fontsize=5.8, color=RED, ha="right")
    ax.set_xlabel("gap between pads (mm)")
    ax.set_ylabel("deepest overlap (mm)")
    ax.set_title("cylinder crossing the gap (point)", pad=2)
    ax.legend(frameon=False, fontsize=5.4, loc="upper left", bbox_to_anchor=(0.0, 1.0), ncol=1)
    ax.set_ylim(0, 7.5)
    tag(ax, "c")
    save_figure(fig, DEST / "fig3.pdf")
    plt.close(fig)
    return data


def fig_dummy(name, title, w=W1, h=1.6):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_title(title, pad=2)
    ax.set_xticks([])
    ax.set_yticks([])
    dummy(ax)
    save_figure(fig, DEST / f"{name}.pdf")
    plt.close(fig)


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    DATA.mkdir(parents=True, exist_ok=True)
    d1 = fig1()
    fig2()
    fig3()
    fig_dummy("fig4", "violations vs. computational effort (M0-M3)")
    fig_dummy("fig5", "task success vs. penetration-valid success (M0-M3)", w=W2, h=1.5)
    print(json.dumps({k: d1[k] for k in ("share_over_allowance", "walked_mm_median", "episodes_with_rigid_intrusion")}))


if __name__ == "__main__":
    main()
