"""SiT Study 2, R2 (mechanical representation): contact wrench of a rigid block pressed on a pad at controlled
orientations, native CPU MuJoCo 4.1. Supersedes the first pass (``restoring_moment.py``, S2-29).

Setup. Block 16 x 16 x 8 mm, 30 g, inertia of the solid; its orientation and lateral position held by the fixture
(``z_only``: one slide joint in z), so it reaches its equilibrium indentation under the load. Tilt theta about the
pad's length axis (x: tilts across the width) or its width axis (y: tilts along the length), theta = 0, +-0.25, +-0.5,
+-1, +-2, +-4 deg. Load F = 2, 5 N (gravity included). Contact parameters: the pad's calibrated solref time constant
from S2-20 (``calibration_native``; one per pad and multi-CCD setting, never per orientation) and, as a supporting
comparison, the training value (12 ms). 240 steps at 1/240 s; statistics over the last 60.

Measured per orientation. Equilibrium indentation (the block's lowest corner below the pad's top); the contact wrench
on the block about its centre in world axes, split into the moment of the contact forces at their points (M_dist) and
the contacts' own torques (M_tors: condim-4 torsional friction); restoring moment about the tilt axis (M_dist and
M_tors components); centre of pressure along the tilt's lever direction (vertical-force weighted); every force-bearing
contact's position, normal, force (world) and collider (pad geom index: which feature); penetration; generation
failures (steps with no force-bearing contact while loaded); force and moment std. The fixture's reaction is the
negative of contact wrench + gravity + load (pose held), recorded as such.

Jacobian diagnostics (explanatory only). For the force-bearing contacts, the object-only normal rows
J_n,i = [n_i^T, ((r_i x n_i)/L_c)^T] with L_c = 8 mm (the block's half-width); their singular values, and the
rows' sensitivity to the tilt rotation |sum_i f_i (r_i x n_i) . axis| / |F|.

    uv run python study2/tilt_wrench.py out.json [--contacts] [--drake-cal] [--ramp] [--pads=W,F]
"""

from __future__ import annotations

import dataclasses
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401
from core.contact_surface import pad  # noqa: E402
from scenes.coupon import CouponScene, ObjectSpec  # noqa: E402
from scenes.mjcf import to_mjcf  # noqa: E402
from scenes.physics import TRAINING  # noqa: E402

MM = 1e-3
HALF = np.array([8 * MM, 8 * MM, 4 * MM])
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)
LOADS = (2.0, 5.0)
CASES = [("C", 0), ("C", 1), ("F", 0), ("F", 1), ("flat", 0), ("split4", 0), ("W", 0), ("W", 1), ("bump", 0)]
CAL = Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_native_mj41.json"
LC = 8 * MM


def euler_for(axis, theta):
    return (theta, 0.0) if axis == "x" else (0.0, theta)


def press(pad_name, mc, axis, theta, F, tc, keep_contacts=False):
    tx, ty = euler_for(axis, theta)
    rot = np.array(_rot(tx, ty))
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * HALF
    low = -(corners @ rot.T)[:, 2].min()
    o = ObjectSpec("box", tuple(HALF), tilt_deg=tx)
    sc = CouponScene(pad=pad(pad_name), obj=o, fixture="z_only", obj_z=low + 0.3 * MM,
                     physics=dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc))
    xml = to_mjcf(sc)
    if axis == "y":  # tilt along the pad's length: rotate about y instead (euler "rx ry rz")
        xml = xml.replace(f'euler="{tx} 0 {o.yaw_deg}"', f'euler="0 {ty} {o.yaw_deg}"')
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    b = m.body("obj").id; og = m.geom("obj").id
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]
    ax = np.array([1.0, 0, 0]) if axis == "x" else np.array([0, 1.0, 0])
    lever = np.array([0, 1.0, 0]) if axis == "x" else np.array([1.0, 0, 0])  # CoP coordinate across the tilt axis
    f6 = np.zeros(6); rows = []; contacts = []; fails = 0
    ramp = "--ramp" in sys.argv  # quasi-static: the load raised over 0.5 s (a load applied at once lodges W and bump: S2-31)
    n_total = 360 if ramp else 240
    for k in range(n_total):
        d.xfrc_applied[b, 2] = -((F - 0.030 * 9.81) * (min(1.0, (k + 1) / 120) if ramp else 1.0))
        mujoco.mj_step(m, d)
        if k < n_total - 60:
            continue
        c0 = d.xpos[b].copy(); Fw = np.zeros(3); Md = np.zeros(3); Mt = np.zeros(3); cop = 0.0; act = 0; pen = 0.0; J = []; sens = 0.0
        step_contacts = []
        for i in range(d.ncon):
            c = d.contact[i]
            if og not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            Rf = c.frame.reshape(3, 3)
            sgn = 1.0 if c.geom2 == og else -1.0  # the force on geom2 from geom1, frame normal from geom1 to geom2
            fw = sgn * (Rf.T @ f6[:3]); tw = sgn * (Rf.T @ f6[3:]); n = sgn * Rf[0]
            r = c.pos - c0
            Fw += fw; Md += np.cross(r, fw); Mt += tw; cop += fw[2] * (c.pos @ lever); pen = max(pen, -c.dist)
            if f6[0] > 1e-4:
                act += 1; J.append(np.r_[n, np.cross(r, n) / LC]); sens += f6[0] * (np.cross(r, n) @ ax)
                other = c.geom2 if c.geom1 == og else c.geom1
                step_contacts.append({"pos_mm": (c.pos / MM).tolist(), "normal": n.tolist(), "force_N": fw.tolist(), "fn_N": float(f6[0]),
                                      "dist_mm": float(c.dist / MM), "collider": names[other]})
        if act == 0:
            fails += 1
        sv = np.linalg.svd(np.array(J), compute_uv=False).tolist() if J else []
        rows.append([*Fw, *Md, *Mt, cop / Fw[2] if Fw[2] > 1e-6 else np.nan, act, pen, c0[2], abs(sens) / max(np.linalg.norm(Fw), 1e-9)])
        if keep_contacts and k == n_total - 1:
            contacts = step_contacts; last_sv = sv
    a = np.array(rows); mean = np.nanmean(a, 0); std = np.nanstd(a, 0)
    Fx, Fy, Fz = mean[0:3]; Md_ = mean[3:6]; Mt_ = mean[6:9]
    z_low = mean[12] - low
    out = {"F_N": F, "Fz_N": Fz, "Fz_over_F": Fz / F, "settled": bool(abs(Fz / F - 1) < 0.05 and std[2] < 0.05 * F),
           "indentation_mm": -z_low / MM, "F_world_N": [Fx, Fy, Fz], "F_std_N": std[0:3].tolist(),
           "M_dist_Nmm": (Md_ / MM).tolist(), "M_tors_Nmm": (Mt_ / MM).tolist(), "M_dist_std_Nmm": (std[3:6] / MM).tolist(),
           "restoring_dist_Nmm": float(Md_ @ ax / MM), "restoring_tors_Nmm": float(Mt_ @ ax / MM),
           "cop_mm": float(mean[9] / MM), "cop_std_mm": float(std[9] / MM), "active_mean": float(mean[10]), "pen_max_mm": float(a[:, 11].max() / MM),
           "generation_failure_steps": fails, "rot_sensitivity": float(mean[13]),
           "fixture_reaction_N": [-Fx, -Fy, -(Fz - F)]}
    if keep_contacts:
        out["contacts_last_step"] = contacts; out["normal_jacobian_singular_values"] = last_sv
    return out


def _rot(tx, ty):
    from scipy.spatial.transform import Rotation
    return Rotation.from_euler("xyz", [tx, ty, 0.0], degrees=True).as_matrix()


def main():
    path = Path(sys.argv[1]); keep = "--contacts" in sys.argv
    cal_path = CAL.parent / "study2_calibration_native_drake_mj41.json" if "--drake-cal" in sys.argv else CAL
    cal = json.loads(cal_path.read_text())
    cases = [c for c in CASES if not any(a.startswith("--pads=") for a in sys.argv) or c[0] in next(a for a in sys.argv if a.startswith("--pads="))[7:].split(",")]
    out = {"_meta": {"mujoco": mujoco.__version__, "block_half_mm": (HALF / MM).tolist(), "tilts_deg": TILTS, "loads_N": LOADS,
                     "calibration": str(cal_path.relative_to(cal_path.parents[3])), "L_c_mm": LC / MM, "script": "sim/study2/tilt_wrench.py",
                     "contact_model": dataclasses.asdict(TRAINING)}}
    for p, mc in cases:
        ck = "flat" if p == "split4" else p
        tcs = {"calibrated": cal[f"{ck}|mccd{mc}"]["timeconst_calibrated_s"], "nominal": TRAINING.timeconst_s}
        for tag, tc in tcs.items():
            for axis in ("x", "y"):
                for F in LOADS:
                    row = []
                    for th in TILTS:
                        r = press(p, mc, axis, th, F, tc, keep_contacts=keep and tag == "calibrated" and F == 5.0)
                        out[f"{p}|mccd{mc}|{tag}|{axis}|F{F:g}|t{th:g}"] = r; row.append(r)
                    print(f"{p:6s} {mc} {tag:10s} {axis} F{F:g} | M_dist " + " ".join((f"{r['restoring_dist_Nmm']:6.1f}" if r['settled'] else "   n/s") for r in row)
                          + " | CoP " + " ".join(f"{r['cop_mm']:5.1f}" for r in row) + f" | tors max {max(abs(r['restoring_tors_Nmm']) for r in row):.2f}", flush=True)
            path.write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
