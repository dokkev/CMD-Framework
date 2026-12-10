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

    stiff = np.load(ISAAC / "audit_walk_O_s20_stiff_raw_check.npz")
    sraw = np.load(ISAAC / "audit_walk_O_s20_stiff_raw.npz", allow_pickle=True)
    sal, sd = stiff["alive"], stiff["depth"]

    def summary(dep, alive, wk):
        pd_ = np.where(is_pad[None, None], dep, 0).max(2)
        bd_ = np.where(bar[None, None], dep, 0).max(2)
        w_ = np.array([wk[np.nonzero(alive[:, k])[0].max(), k] for k in range(alive.shape[1])])
        return {"pad_over": float(((pd_ > 1.0) & alive).sum() / alive.sum()),
                "link_over": float(((bd_ > 0.2) & alive).sum() / alive.sum()), "walked_median_mm": float(np.median(w_))}
    sub = np.load(ISAAC / "audit_walk_O_s20_sub4_raw_check.npz")
    subraw = np.load(ISAAC / "audit_walk_O_s20_sub4_raw.npz", allow_pickle=True)
    data["counterfactual"] = {"baseline": summary(depth, al, walked),
                              "substeps": summary(sub["depth"], sub["alive"], subraw["walked"] * 1e3),
                              "stiff": summary(sd, sal, sraw["walked"] * 1e3),
                              "substeps_setting": "4 physics substeps (from 2), contact unchanged",
                              "stiff_setting": "solref 0.005 s (from 0.012), 4 physics substeps (from 2)"}
    pdd = np.where(is_pad[None, None], depth, 0).max(2)
    data["tolerance"] = {"eps_pad": {e: float(((pdd > e) & al).sum() / al.sum()) for e in (0.5, 1.0, 2.0, 3.0)},
                         "eps_rigid_links": {e: float(((bar_d > e) & al).sum() / al.sum()) for e in (0.1, 0.2, 0.5, 1.0)}}
    (DATA / "fig1_audit.json").write_text(json.dumps(data))
    fig = plt.figure(figsize=(W1, 3.5))
    gs = fig.add_gridspec(3, 2, height_ratios=[1, 0.9, 0.75], width_ratios=[1.35, 1], hspace=0.95, wspace=0.45,
                          left=0.24, right=0.86, bottom=0.1, top=0.95)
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
    cf = data["counterfactual"]
    ax = fig.add_subplot(gs[2, 0])
    xs = np.arange(3)
    ks = ("baseline", "substeps", "stiff")
    ax.bar(xs - 0.2, [100 * cf[k]["pad_over"] for k in ks], 0.38, color=GREY, label="pad")
    ax.bar(xs + 0.2, [100 * cf[k]["link_over"] for k in ks], 0.38, color=RED, label="PIP link")
    ax.set_xticks(xs, ["trained", "2x steps", "stiffer"])
    ax.set_ylabel("steps over (%)")
    ax.legend(frameon=False, fontsize=5.6)
    tag(ax, "c")
    ax = fig.add_subplot(gs[2, 1])
    ax.bar(xs, [cf[k]["walked_median_mm"] for k in ks], 0.5, color=BLUE)
    ax.set_xticks(xs, ["trained", "2x steps", "stiffer"])
    ax.set_ylabel("walked (mm)")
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
    fig, axs = plt.subplots(1, 3, figsize=(W2, 1.95), gridspec_kw={"wspace": 0.45})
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
    mjl = json.loads((ISAAC / "mj_gap_traverse_load.json").read_text())
    data["mujoco_load"] = mjl
    (DATA / "fig3_benchmark.json").write_text(json.dumps(data))
    ax = axs[1]
    ax.cla()
    for er, ls, name in ((0.0, "-", "sharp"), (1.5, "--", "1.5 mm round")):
        for mode, c in (("roll", BLUE), ("slide", TEAL)):
            rs = sorted((r for r in mjl if r["edge_r"] == er and r["mode"] == mode and r["load"] == 3.0),
                        key=lambda r: r["gap"])
            ax.plot([r["gap"] for r in rs], [r["floor_max_mm"] for r in rs], color=c, ls=ls, marker="o", ms=2,
                    label=f"{mode}, {name}")
    ax.axhline(0.2, color=GREY, ls=":", lw=0.7)
    ax.set_xlabel("gap between pads (mm)")
    ax.set_ylabel("intrusion into the joint (mm)")
    ax.set_title("training contact model, 3 N", pad=2)
    ax.legend(frameon=False, fontsize=5.4, loc="upper left")
    tag(ax, "b")
    ax = axs[2]
    for load, c in ((1.0, LIGHT), (3.0, GREY), (6.0, INK)):
        rs = sorted((r for r in mjl if r["edge_r"] == 1.5 and r["mode"] == "roll" and r["load"] == load),
                    key=lambda r: r["gap"])
        ax.plot([r["gap"] for r in rs], [r["pad_max_mm"] for r in rs], color=c, marker="o", ms=2, label=f"{load:g} N")
    ax.axhline(1.0, color=GREY, ls=":", lw=0.7)
    ax.axhline(3.0, color=RED, ls=":", lw=0.7)
    ax.set_xlabel("gap between pads (mm)")
    ax.set_ylabel("overlap with a pad (mm)")
    ax.set_title("pad face under load (rounded)", pad=2)
    ax.legend(frameon=False, fontsize=5.6, loc="center left")
    tag(ax, "c")
    save_figure(fig, DEST / "fig3.pdf")
    plt.close(fig)
    return data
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


def fig4():
    eff = json.loads((ISAAC / "mj_effort.json").read_text())
    cost = {0.0041667: 1, 0.0020833: 2, 0.0010417: 4}
    data = {"effort": eff, "cost": "wall time per simulated second relative to the training step (1/240 s); "
                                  "measured 0.008 / 0.016 / 0.031 s on one scene"}
    (DATA / "fig4_effort.json").write_text(json.dumps(data))
    fig, ax = plt.subplots(figsize=(W1, 1.75))
    fig.subplots_adjust(left=0.15, right=0.98, bottom=0.24, top=0.95)
    for gap, er, c, ls, name in ((8, 1.5, BLUE, "-", "8 mm gap, rounded"), (12, 0.0, TEAL, "-", "12 mm gap, sharp"),
                                 (24, 1.5, GREY, "--", "24 mm gap, rounded"), (24, 0.0, RED, "--", "24 mm gap, sharp")):
        ys = []
        for dt, k in sorted(cost.items(), key=lambda v: v[1]):
            # the least violation time reachable at this cost: the best contact stiffness at this step
            runs = [r for r in eff if r["gap"] == gap and r["edge_r"] == er and abs(r["dt"] - dt) < 1e-6]
            per_sr = {}
            for r in runs:
                per_sr[r["solref"]] = per_sr.get(r["solref"], 0.0) + r["unacceptable_s"]
            ys.append(1e3 * min(per_sr.values()))
        ax.plot([1, 2, 4], ys, color=c, ls=ls, marker="o", ms=2.5, label=name)
    ax.set_xscale("log", base=2)
    ax.set_xticks([1, 2, 4], ["1x (training)", "2x", "4x"])
    ax.set_xlabel("computational effort per simulated second")
    ax.set_ylabel("time beyond allowance (ms)")
    ax.legend(frameon=False, fontsize=5.6)
    save_figure(fig, DEST / "fig4.pdf")
    plt.close(fig)


def fig_dummy(name, title, w=W1, h=1.6):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_title(title, pad=2)
    ax.set_xticks([])
    ax.set_yticks([])
    dummy(ax)
    save_figure(fig, DEST / f"{name}.pdf")
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------------
def fig3_surfaces():
    """Three joint surfaces (SiT Study 1): geometry, press outcome per simulator, force-direction error against the FEM
    pad over the joint, and per-object off-pad contact in the training simulator against the stiff reference."""
    sys.path.insert(0, str(ROOT / "sim" / "drake"))
    import joint_geometry as JG  # noqa: E402
    import joint_kin as JK  # noqa: E402
    fin = json.loads((DATA / "joint_final.json").read_text())
    zone = json.loads((DATA / "joint_press_fem_zone.json").read_text())
    rz = json.loads((DATA / "joint_task_realism.json").read_text())["summary"]
    rg = json.loads((DATA / "joint_task_realism_tip2.json").read_text())["summary"]
    COL = {"rev_knuckle": INK2, "rev": GREY, "cfl": RED, "cfl_cont": BLUE, "cfl_cover": TEAL}
    LAB = {"rev_knuckle": "pad-rigid-pad\n(knuckle)", "rev": "pad-void-pad\n(revolute)", "cfl": "pad-void-pad\n(CFL)",
           "cfl_cont": "pad-pad-pad\n(CFL bridge)", "cfl_cover": "pad-pad-pad\n+ covered"}
    fig = plt.figure(figsize=(W2, 2.55))
    gs = fig.add_gridspec(2, 4, width_ratios=[1.25, 1.0, 1.0, 1.35], height_ratios=[1, 1], wspace=0.5, hspace=0.55)
    # (a) geometry at 30 deg
    for k, d in enumerate(("rev_knuckle", "cfl", "cfl_cover")):
        ax = fig.add_subplot(gs[0, 0]) if k == 0 else None
        if k == 0:
            axa = ax
    axa.remove()
    sub = gs[:, 0].subgridspec(3, 1, hspace=0.15)
    for k, d in enumerate(("rev_knuckle", "cfl", "cfl_cover")):
        ax = fig.add_subplot(sub[k])
        P = JK.poses(d, 30.0)
        for name, kind, body, shape in JK.parts(d):
            x, z, a = P[body]
            R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
            if shape[0] == "quad":
                q = shape[1] @ R.T + [x, z]
            elif shape[0] == "circle":
                t = np.linspace(0, 2 * np.pi, 40)
                q = (shape[2] + shape[1] * np.stack([np.cos(t), np.sin(t)], 1)) @ R.T + [x, z]
            elif shape[0] == "box":
                h = shape[1]
                q = np.array([[-h[0], -h[1]], [h[0], -h[1]], [h[0], h[1]], [-h[0], h[1]]]) @ R.T + [x, z]
            else:
                r, hl = shape[1], shape[2]
                t = np.linspace(0, 2 * np.pi, 24)
                q = np.concatenate([np.stack([-hl + r * np.cos(t[t > np.pi / 2][t[t > np.pi / 2] < 3 * np.pi / 2]),
                                              r * np.sin(t[t > np.pi / 2][t[t > np.pi / 2] < 3 * np.pi / 2])], 1),
                                    np.stack([hl + r * np.cos(t[(t < np.pi / 2) | (t > 3 * np.pi / 2)]),
                                              r * np.sin(t[(t < np.pi / 2) | (t > 3 * np.pi / 2)])], 1)]) @ R.T + [x, z]
            if kind == "rigid":
                ax.fill(q[:, 0], q[:, 1], color=LIGHT, lw=0.4, ec=GREY)
            else:
                ax.fill(q[:, 0], q[:, 1], color=COL[d], alpha=0.75, lw=0)
        ax.set_aspect("equal")
        ax.set_xlim(28, 72)
        ax.set_ylim(-14, 14)
        ax.axis("off")
        ax.text(28, 11, LAB[d].replace("\n", " "), fontsize=6, color=INK)
    fig.text(0.115, 0.93, "a", fontsize=8, fontweight="bold")
    # (b) press: conditions ending in rigid structure
    ax = fig.add_subplot(gs[0, 1])
    sims = [("fem", "FEM"), ("point", "point"), ("mjwarp", "MJWarp"), ("newton_mesh", "Newton")]
    for i, d in enumerate(("rev", "cfl", "cfl_cont")):
        v = [100 * (fin.get(f"{s}|{d}", {}).get("press_rigid_share") or 0.0) for s, _ in sims]
        ax.bar(np.arange(len(sims)) + (i - 1) * 0.26, v, 0.24, color=COL[d])
        for xi, vi in zip(np.arange(len(sims)) + (i - 1) * 0.26, v):
            if vi < 0.5:
                ax.text(xi, 0.4, "0", ha="center", va="bottom", fontsize=5, color=COL[d])
    ax.set_xticks(range(len(sims)), [l for _, l in sims], fontsize=5.2, rotation=25, ha="right")
    ax.set_ylabel("press ending in\nrigid parts (%)")
    tag(ax, "b")
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=COL[d]) for d in ("rev", "cfl", "cfl_cont")],
              labels=["revolute", "CFL", "CFL bridge"], frameon=False, fontsize=5, loc="upper left",
              bbox_to_anchor=(0.0, 1.25), ncol=3, handlelength=0.8, columnspacing=0.6)
    # (c) force-direction error over the joint (TPU FEM)
    ax = fig.add_subplot(gs[1, 1])
    sims2 = [("point", "point"), ("mjwarp", "MJWarp"), ("newton_mesh", "Newton")]
    for i, d in enumerate(("rev", "cfl", "cfl_cont")):
        v = [zone.get(f"tpu|joint|{s}|{d}", {}).get("da90", np.nan) for s, _ in sims2]
        ax.bar(np.arange(len(sims2)) + (i - 1) * 0.26, v, 0.24, color=COL[d])
    ax.set_xticks(range(len(sims2)), [l for _, l in sims2], fontsize=5.2, rotation=25, ha="right")
    ax.set_ylabel("force direction error\nover the joint, p90 (deg)")
    tag(ax, "c")
    # (d) per object: off-pad contact (training simulator) vs the stiff reference
    order = ("rev_knuckle", "rev", "cfl", "cfl_cont", "cfl_cover")
    for row, (src, title) in enumerate(((rz, "squeeze and sweep"), (rg, "wrap and hook, 75–90°"))):
        ax = fig.add_subplot(gs[row, 2:])
        off = [100 * src[f"silicone|{d}"]["off_pad_runs"] for d in order]
        thr = [100 * src[f"silicone|{d}"]["through_pad_runs"] for d in order]
        ref = [src[f"silicone|{d}"].get("drake_rigid_touch_runs") for d in order]
        x = np.arange(len(order))
        ax.bar(x - 0.18, off, 0.34, color=[COL[d] for d in order], label="off-pad")
        ax.bar(x + 0.18, thr, 0.34, color=[COL[d] for d in order], alpha=0.35, hatch="////", lw=0, label="through-pad")
        for xi, vi in zip(x - 0.18, off):
            if vi < 0.5:
                ax.text(xi, 1.5, "0", ha="center", va="bottom", fontsize=5.5, color=TEAL)
        for xi, rv in zip(x, ref):
            if rv is not None:
                ax.plot([xi - 0.36, xi], [100 * rv] * 2, color=INK, lw=1.0)
        ax.set_ylim(0, 125)
        ax.set_yticks([0, 50, 100])
        ax.set_xticks(x, [LAB[d] for d in order] if row == 1 else [""] * len(order), fontsize=5.3)
        ax.set_ylabel("runs (%)")
        ax.set_title(title, fontsize=6.5, loc="left")
        if row == 0:
            ax.legend(frameon=False, fontsize=5.5, loc="upper right", ncol=2, handlelength=1.2, bbox_to_anchor=(1.0, 1.08))
            ax.text(0.01, 0.93, "— stiff reference: rigid touched", transform=ax.transAxes, fontsize=5.3, color=INK)
            tag(ax, "d")
    save_figure(fig, DEST / "fig3.pdf")
    plt.close(fig)


# ---------------------------------------------------------------------------------------------------------------------
def fig4_mechanism():
    """SiT Study 0: why the training contact model gets rigid contact wrong. (a) Steady sink of a sphere on a 4 mm pad
    against force: the training contact, two FEM pads and a pad-only contact calibrated to the TPU pad. (b) A sphere
    pressed at 5 N onto a rigid bar: the training contact settles at its relaxation depth, a stiffened one never
    settles. (c) Depth at which rigid contacts start: training simulator (direct hits, hand-overs from a pad) vs the stiff
    reference."""
    pc = json.loads((DATA / "mech_pad_curves.json").read_text())
    ch = json.loads((DATA / "mech_chatter.json").read_text())
    on = json.loads((DATA / "joint_task_onset.json").read_text())
    fem = json.loads((DATA / "joint_task_realism.json").read_text())["fem_curves"]
    F = np.array([1, 2, 5, 10, 20, 35, 50], float)
    fig, axs = plt.subplots(1, 3, figsize=(W2, 2.05), gridspec_kw={"wspace": 0.5, "width_ratios": [1.1, 1.2, 1.0]})
    fig.subplots_adjust(bottom=0.2, top=0.8)
    ax = axs[0]
    ax.axvspan(23, 51, color=LIGHT, alpha=0.6, lw=0)
    ax.text(37, 3.05, "audit forces", ha="center", fontsize=5.3, color=INK2)
    tr = [x["depth_mm"] for x in pc["training (0.95,0.99,1mm)"]]
    ax.plot(F, tr, color=RED, marker="o", ms=2.5, label="training contact")
    for mat, col, ls in (("silicone", INK2, "--"), ("tpu", INK, "-")):
        a, b = fem[f"{mat}|sphere"]
        ax.plot(F, np.minimum(a * F ** b, 3.0), color=col, ls=ls, label=f"FEM pad, {mat if mat == 'silicone' else 'TPU'}")
    ax.plot(F, pc["calibrated"]["tpu"]["depth"], color=BLUE, marker="s", ms=2.2, lw=0.9, label="pad-only, fit to TPU")
    ax.set_xlabel("contact force (N)")
    ax.set_ylabel("sink into a 4 mm pad (mm)")
    ax.set_ylim(0, 3.3)
    ax.legend(frameon=False, fontsize=4.9, loc="lower left", bbox_to_anchor=(0.06, 1.0), ncol=2, columnspacing=0.7,
              handlelength=1.3)
    tag(ax, "a")
    ax = axs[1]
    t = np.arange(len(ch["sink_mm"]["soft"])) * ch["dt"] * 1e3
    ax.plot(t, ch["sink_mm"]["soft"], color=RED, label="training contact")
    ax.plot(t, ch["sink_mm"]["d0.9999"], color=INK2, lw=0.8, label="rigid stiffened (d = 0.9999)")
    ax.axhline(0, color=LIGHT, lw=0.6)
    ax.set_xlim(0, 400)
    ax.set_xlabel("time (ms)")
    ax.set_ylabel("sphere inside the rigid bar (mm)")
    ax.legend(frameon=False, fontsize=5.0, loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=1, handlelength=1.4)
    tag(ax, "b")
    ax = axs[2]
    designs = [d for d in ("rev", "cfl", "cfl_cont") if d in on]
    x = np.arange(len(designs))
    ax.bar(x - 0.2, [on[d]["direct_p50"] or 0 for d in designs], 0.36, color=RED, label="direct hit")
    ax.bar(x + 0.2, [on[d]["handover_p50"] or 0 for d in designs], 0.36, color=RED, alpha=0.4, label="from a pad")
    ax.axhline(on["drake"]["p50"], color=INK, lw=1.0)
    ax.text(-0.45, 0.63, f"stiff reference: {on['drake']['p50'] * 1e3:.0f} µm (black line)", fontsize=5.0, ha="left")
    ax.set_xticks(x, ["revolute", "CFL", "CFL bridge"], fontsize=5.5)
    ax.set_ylabel("rigid contact onset\ndepth, median (mm)")
    ax.set_ylim(0, 0.7)
    ax.legend(frameon=False, fontsize=5.0, loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, handlelength=1.2)
    tag(ax, "c")
    save_figure(fig, DEST / "fig4.pdf")
    plt.close(fig)


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    DATA.mkdir(parents=True, exist_ok=True)
    d1 = fig1()
    fig2()
    fig3_surfaces()
    fig4_mechanism()
    fig_dummy("fig5", "task success vs. penetration-valid success (M0-M3)", w=W2, h=1.5)
    print(json.dumps({k: d1[k] for k in ("share_over_allowance", "walked_mm_median", "episodes_with_rigid_intrusion")}))


if __name__ == "__main__":
    main()
