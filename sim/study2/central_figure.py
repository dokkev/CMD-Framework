"""SiT Study 2 central figure: physical surface -> generated contacts -> wrench response, at one common setting (the
training contact model, tau 12 ms, multi-CCD as named), for F (1 contact), F + multi-CCD, W and bump_s6.
Top: the pad's collision shapes (top view) under the 16 mm block with the force-bearing contacts MuJoCo generates at
+1 deg tilt about x, 5 N (dot area ~ normal force). Bottom: vertical-force CoP against tilt, 5 N, MuJoCo vs Drake
hydroelastic on the same pad (S2-36 measurands). Data written to report/SiT/data/study2_central_figure.json.

    uv run python study2/central_figure.py"""
import json, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import tilt_measurands as tm
import scenes  # noqa
from core.contact_surface import collision_shapes, pad
ROOT = HERE.parents[1]
DRK = json.loads((ROOT / "report/SiT/data/study2_tilt_measurands.json").read_text())
CASES = [("F", 0, "F, 1 contact\n(multi-CCD off)"), ("F", 1, "F + multi-CCD"), ("W", 0, "W (sine wave)"), ("bump_s6", 0, "bump_s6\n(staggered, pitch 6 mm)")]
T = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)


def contacts_at(p, mc, th, F=5.0):
    import dataclasses, mujoco
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    o = ObjectSpec("box", tuple(tm.HALF), tilt_deg=th)
    sc = CouponScene(pad=pad(p), obj=o, fixture="z_only", obj_z=tm.low_z("x", th) + 0.3e-3, physics=dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=0.012))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m); b = m.body("obj").id; og = m.geom("obj").id; f6 = np.zeros(6)
    for k in range(360):
        d.xfrc_applied[b, 2] = -((F - 0.030 * 9.81) * min(1.0, (k + 1) / 120)); mujoco.mj_step(m, d)
    out = []
    for i in range(d.ncon):
        c = d.contact[i]
        if og in (c.geom1, c.geom2):
            mujoco.mj_contactForce(m, d, i, f6)
            if f6[0] > 1e-4:
                out.append([*(c.pos[:2] * 1e3), float(f6[0])])
    return out


def main():
    data = {}
    for p, mc, _ in CASES:
        data[f"{p}|{mc}"] = {"cop": [tm.mujoco_case((p, mc, "x", 5.0, th, 0.012))[1]["cop_vertical_mm"][1] for th in T],
                             "drake": [DRK[f"drake|{p}|None|x|5.0|{th}"]["cop_vertical_mm"][1] for th in T], "contacts_1deg": contacts_at(p, mc, 1.0)}
    (ROOT / "report/SiT/data/study2_central_figure.json").write_text(json.dumps({"_meta": {"tau_s": 0.012, "F_N": 5.0, "tilts_deg": T, "script": "sim/study2/central_figure.py"}, **data}, indent=1))
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    INK, MUTED, FEAT, DOT = "#1f2328", "#6e7781", "#d0d7de", "#0969da"
    fig, axs = plt.subplots(2, 4, figsize=(14, 6.6), gridspec_kw={"height_ratios": [1, 1.1]})
    for j, (p, mc, title) in enumerate(CASES):
        ax = axs[0, j]; r = data[f"{p}|{mc}"]
        for s in collision_shapes(pad(p)):
            if s.kind == "sphere":
                ax.add_patch(Circle((s.pos[0] * 1e3, s.pos[1] * 1e3), 1.17, fc=FEAT, ec="none"))
            elif s.kind == "hull" and p == "W":
                v = np.asarray(s.vertices) * 1e3; ax.add_patch(Rectangle((s.pos[0] * 1e3 + v[:, 0].min(), s.pos[1] * 1e3 + v[:, 1].min()), np.ptp(v[:, 0]), np.ptp(v[:, 1]), fc=FEAT, ec="none"))
        if p == "F":
            ax.add_patch(Rectangle((-20, -7.1), 40, 14.2, fc="#eaeef2", ec="none"))  # the flat top; the sides are rounded
        ax.add_patch(Rectangle((-8, -8), 16, 16, fill=False, ec=MUTED, ls="--", lw=0.9))
        if r["contacts_1deg"]:
            P = np.array(r["contacts_1deg"]); ax.scatter(P[:, 0], P[:, 1], s=25 + 140 * P[:, 2] / 5, c=DOT, edgecolors="white", lw=0.6, zorder=3)
        ax.text(0.02, 0.02, f"{len(r['contacts_1deg'])} force-bearing contact(s)", transform=ax.transAxes, fontsize=8, color=INK)
        ax.set_xlim(-12, 12); ax.set_ylim(-11, 11); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([]); ax.set_title(title, fontsize=10, color=INK)
        for s_ in ax.spines.values(): s_.set_visible(False)
        ax = axs[1, j]
        ax.plot(T, r["drake"], color=INK, lw=2.2, label="hydroelastic (Drake), same pad")
        ax.plot(T, r["cop"], color=DOT, lw=1.8, marker="o", ms=3, label="point contact (MuJoCo)")
        ax.axhline(8, color=FEAT, ls=":"); ax.axhline(-8, color=FEAT, ls=":"); ax.set_ylim(-9, 9)
        err = np.sqrt(np.mean(np.square(np.array(r["cop"]) - np.array(r["drake"]))))
        ax.text(0.03, 0.05, f"CoP RMS error {err:.2f} mm", transform=ax.transAxes, fontsize=8, color=INK)
        ax.set_xlabel("block tilt (deg)", color=INK)
        if j == 0: ax.set_ylabel("centre of pressure (mm)", color=INK); ax.legend(fontsize=7.5, frameon=False, loc="upper right")
        for s_ in ("top", "right"): ax.spines[s_].set_visible(False)
    fig.text(0.01, 0.005, "Training contact model (tau 12 ms, dt 1/240 s), 16 x 16 x 8 mm block (dashed), 5 N, load ramped. Top: contacts at +1 deg tilt about the pad's length axis. "
             "Bottom: CoP across the tilt axis. Grey: the pad's collision features.", fontsize=7.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.03, 1, 1)); out = ROOT / "report/SiT/figures/study2/fig3_central_morphology_contacts_wrench.png"; fig.savefig(out, dpi=160); print("wrote", out)
    for k, v in data.items():
        print(k, "CoP RMS", round(float(np.sqrt(np.mean(np.square(np.array(v['cop']) - np.array(v['drake']))))), 2), "contacts", len(v["contacts_1deg"]))


if __name__ == "__main__":
    main()
