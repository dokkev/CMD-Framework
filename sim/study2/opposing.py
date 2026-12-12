"""SiT Study 2, S2-C: an object held between two identical pads, native CPU MuJoCo 4.1, multi-CCD off and on.

Scene: the coupon (``sim/scenes``, pad SSoT) with ``opposing``: the same pad face down on a 50 g body (x driven by a
position actuator, kp 2000, kv 60, along a ramped 10 mm/s path; z loaded); the object free (30 g). Training contact model, dt 1/240 s, gravity on.
Phases: close (squeeze ramped 0 -> F over 0.3 s; the top's weight compensated), hold 0.5 s, shear (top moves +x at
10 mm/s for 0.6 s after a 0.1 s ramp), release (squeeze ramped to 0 over 0.1 s, then the top lifted by 1 N for
0.3 s). Objects: ball R10, cylinder R5 x 16 mm across the pads, 10 mm cube; F = 2, 5 N.

Per phase: spin (max object angular speed, rad/s), tilt change (deg), penetration (deepest object contact, mm, lower
and upper pad), backing contact (share of steps with a force-carrying contact on either backing), active contacts
(median), ejected (the object leaves the pads: |x| > 25 mm, |y| > 15 mm or below the lower pad's top by 5 mm);
shear: object travel / top travel (rolling 0.5, held 1.0); release: the object's peak upward speed (launch).

    uv run python study2/opposing.py out.json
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
PADS = ("C", "F", "W", "bump", "flat")
_PADS_ARG = next((a_[7:].split(",") for a_ in sys.argv if a_.startswith("--pads=")), None)
if _PADS_ARG:
    PADS = tuple(_PADS_ARG)
DRAKE_CAL = "--drake-cal" in sys.argv  # each pad's Drake-calibrated time constant (S2-33) instead of the training 12 ms
_CAL = json.loads((Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_native_drake_mj41.json").read_text()) if DRAKE_CAL else None


def _phys(p, mc):
    tc = _CAL[f"{'flat' if p == 'split4' else p}|mccd{int(mc)}"]["timeconst_calibrated_s"] if DRAKE_CAL else TRAINING.timeconst_s
    return dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc)
OBJECTS = {"ball": ObjectSpec("sphere", (10 * MM,)), "cylinder": ObjectSpec("cylinder", (5 * MM, 8 * MM)),
           "cube": ObjectSpec("box", (5 * MM,) * 3)}
T_CLOSE, T_HOLD, T_RAMP, T_SHEAR, T_DROP, T_LIFT = 0.3, 0.5, 0.1, 0.6, 0.1, 0.3
V_SHEAR = 0.010


def run(pad_name: str, oname: str, multiccd: bool, F: float) -> dict:
    o = OBJECTS[oname]; h = o.bottom_offset()
    sc = CouponScene(pad=pad(pad_name), obj=o, fixture="free", opposing=True, top_z=2 * h + 0.3 * MM + 1.0 * MM,
                     physics=_phys(pad_name, multiccd))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m)
    dt = m.opt.timestep; ob = m.body("obj").id; tb = m.body("top").id; og = m.geom("obj").id
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]
    lower = {i for i, n in enumerate(names) if n.startswith("pad_")}
    upper = {i for i, n in enumerate(names) if n.startswith("top_pad_")}
    backing = {m.geom("backing").id, m.geom("top_backing").id}
    top_x = m.joint("top_x"); wt = sc.top_mass * 9.81
    phases = [("close", T_CLOSE), ("hold", T_HOLD), ("shear", T_RAMP + T_SHEAR), ("release", T_DROP + T_LIFT)]
    f6 = np.zeros(6); rec = {k: [] for k, _ in phases}
    R0 = None; x_top0 = x_obj0 = None; t = 0.0; x_cmd = 0.0
    for name, dur in phases:
        n = int(round(dur / dt))
        for k in range(n):
            tau = k * dt
            if name == "close":
                sq = F * min(1.0, (tau + dt) / T_CLOSE)
            elif name == "release":
                sq = F * max(0.0, 1.0 - (tau + dt) / T_DROP) - (1.0 if tau >= T_DROP else 0.0)
            else:
                sq = F
            d.xfrc_applied[tb, 2] = wt - sq  # world z: the top's weight compensated, then the squeeze downward
            if name == "shear":
                x_cmd += V_SHEAR * min(1.0, (tau + dt) / T_RAMP) * dt
            d.ctrl[0] = x_cmd
            mujoco.mj_step(m, d)
            if name == "shear" and x_top0 is None:
                x_top0 = d.qpos[top_x.qposadr[0]]; x_obj0 = d.xpos[ob, 0]
            pen_lo = pen_up = 0.0; back = act = 0
            for i in range(d.ncon):
                c = d.contact[i]
                if og not in (c.geom1, c.geom2):
                    continue
                other = c.geom2 if c.geom1 == og else c.geom1
                mujoco.mj_contactForce(m, d, i, f6)
                if f6[0] > 1e-4:
                    act += 1; back += int(other in backing)
                if other in lower:
                    pen_lo = max(pen_lo, -c.dist)
                elif other in upper:
                    pen_up = max(pen_up, -c.dist)
            xm = d.xmat[ob].reshape(3, 3)
            if R0 is None:
                R0 = xm.copy()
            tilt = np.degrees(np.arccos(np.clip((np.trace(R0.T @ xm) - 1) / 2, -1, 1)))
            rec[name].append([*d.xpos[ob], np.linalg.norm(d.cvel[ob, :3]), d.cvel[ob, 5], pen_lo / MM, pen_up / MM, back, act, tilt,
                              d.qpos[top_x.qposadr[0]]])
            t += dt
    out = {"pad": pad_name, "object": oname, "multiccd": multiccd, "F": F}
    ejected = False
    for name, _ in phases:
        a = np.array(rec[name])
        if not np.isfinite(a).all():
            out[name] = {"finite": False}; ejected = True; continue
        x, y, z, w, vz, pl, pu, bk, ac, tl, xt = a.T
        ej = bool((np.abs(x) > 0.025).any() or (np.abs(y) > 0.015).any() or (z < -5 * MM).any())
        ejected |= ej
        ph = {"spin_max_rad_s": float(w.max()), "tilt_change_deg": float(tl.max() - tl[0]), "pen_lower_max_mm": float(pl.max()),
              "pen_upper_max_mm": float(pu.max()), "backing_frac": float((bk > 0).mean()), "active_median": float(np.median(ac)),
              "ejected": ej}
        if name == "shear":
            ph["travel_ratio"] = float((x[-1] - x_obj0) / (xt[-1] - x_top0)) if xt[-1] != x_top0 else None
        if name == "release":
            ph["launch_up_m_s"] = float(vz.max())
        out[name] = ph
    out["ejected"] = ejected
    return out


def main():
    path = Path(sys.argv[1]); res = {"_meta": {"mujoco": mujoco.__version__, "contact_model": dataclasses.asdict(TRAINING),
                                               "script": "sim/study2/opposing.py"}}
    for p in PADS:
        for oname in OBJECTS:
            for mc in (False, True):
                for F in (2.0, 5.0):
                    k = f"{p}|{oname}|mccd{int(mc)}|F{F:g}"; r = res[k] = run(p, oname, mc, F)
                    if "spin_max_rad_s" not in r.get("hold", {}):
                        print(k, "non-finite"); continue
                    print(f"{k:24s} hold spin {r['hold']['spin_max_rad_s']:6.2f} tilt {r['hold']['tilt_change_deg']:5.1f} pen {r['hold']['pen_lower_max_mm']:.2f}/{r['hold']['pen_upper_max_mm']:.2f}"
                          f" | shear ratio {r['shear'].get('travel_ratio') or float('nan'):.2f} spin {r['shear']['spin_max_rad_s']:6.2f} tilt {r['shear']['tilt_change_deg']:5.1f} pen {max(r['shear']['pen_lower_max_mm'], r['shear']['pen_upper_max_mm']):.2f} back {r['shear']['backing_frac']:.2f}"
                          f" | release up {r['release']['launch_up_m_s']:.2f} | ejected {r['ejected']}", flush=True)
    path.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
