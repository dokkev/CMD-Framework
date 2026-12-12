"""SiT Study 2, co-design Track B, Experiment 2: restoring moment against tilt, native CPU MuJoCo 4.1 point contact.

A block (16 x 16 x 8 mm, 30 g) pressed on the pad at a controlled pose: tilted by theta about the pad's length axis
(x), its pose fixed except for its height (``z_only``), a normal load F (gravity included) on z. At equilibrium (mean
of the last 30 of 180 steps) the net contact wrench on the block is read from the contacts:

- Fz, Fy: net contact force (world);
- Mx_dist: the moment about the block's centre of the contact forces at their points (distributed forces);
- Mx_tors: the moment of the contacts' own torques (condim 4 torsional friction), kept apart;
- CoP y = sum(f_z,i y_i) / Fz: where the vertical load acts on the pad (y from the pad's centre line; the block's
  half-width is 8 mm);
- active contacts (normal force > 1e-4 N), the deepest penetration.

Settled: |Fz / F - 1| < 0.05 (else the block has not reached equilibrium; not used). A restoring moment opposes the tilt: Mx_dist < 0 for theta > 0 (the pad pushes the lower edge up). Pads: C, F (multi-CCD
off/on), the flat box, split4, W, bump (off/on); theta = 0, 0.25, 0.5, 1, 2, 4, 8 deg; F = 2, 5 N. Training contact model, dt
1/240 s.

    uv run python study2/restoring_moment.py out.json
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
HALF = (8 * MM, 8 * MM, 4 * MM)
TILTS = (0.0, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0)
LOADS = (2.0, 5.0)
CASES = [("C", 0), ("C", 1), ("F", 0), ("F", 1), ("flat", 0), ("split4", 0), ("W", 0), ("W", 1), ("bump", 0), ("bump", 1)]


def lowest(theta_deg):
    t = np.radians(theta_deg)
    return HALF[2] * np.cos(t) + HALF[1] * np.sin(t)


def press(pad_name, mc, theta, F):
    o = ObjectSpec("box", HALF, tilt_deg=theta)
    sc = CouponScene(pad=pad(pad_name), obj=o, fixture="z_only", obj_z=lowest(theta) + 0.3 * MM,
                     physics=dataclasses.replace(TRAINING, multiccd=bool(mc)))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m)
    b = m.body("obj").id; og = m.geom("obj").id; f6 = np.zeros(6)
    rows = []
    for k in range(180):
        d.xfrc_applied[b, 2] = -(F - 0.030 * 9.81)
        mujoco.mj_step(m, d)
        if k < 150:
            continue
        c0 = d.xpos[b].copy(); Fw = np.zeros(3); Md = np.zeros(3); Mt = np.zeros(3); Mn = 0.0; act = 0; pen = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if og not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            R = c.frame.reshape(3, 3)  # rows: normal, tangent1, tangent2 (world)
            sgn = 1.0 if c.geom2 == og else -1.0  # mj_contactForce: force on geom2 from geom1
            fw = sgn * (R.T @ f6[:3]); tw = sgn * (R.T @ f6[3:])
            r = c.pos - c0
            Fw += fw; Md += np.cross(r, fw); Mt += tw
            Mn += fw[2] * c.pos[1]  # vertical force x its y: CoP from the vertical components
            act += int(f6[0] > 1e-4); pen = max(pen, -c.dist)
        rows.append([*Fw, *Md, *Mt, Mn, act, pen, c0[1], c0[2]])
    a = np.array(rows).mean(0)
    Fx, Fy, Fz, Mdx, Mdy, Mdz, Mtx, Mty, Mtz, Mn, act, pen, yc, zc = a
    return {"Fz_N": Fz, "Fy_N": Fy, "Mx_dist_Nmm": Mdx / MM, "Mx_tors_Nmm": Mtx / MM, "Mx_total_Nmm": (Mdx + Mtx) / MM,
            "cop_y_mm": (Mn / Fz) / MM if Fz > 1e-6 else None, "load_N": F, "settled": bool(abs(Fz / F - 1) < 0.05), "active": act, "pen_max_mm": pen / MM,
            "z_centre_mm": zc / MM}


def main():
    out = {"_meta": {"mujoco": mujoco.__version__, "block_half_mm": [h / MM for h in HALF], "tilt_axis": "x (the pad's length)",
                     "script": "sim/study2/restoring_moment.py", "contact_model": dataclasses.asdict(TRAINING)}}
    print("pad    mccd F | Mx_dist (N mm) at tilt 0/0.25/0.5/1/2/4/8 deg | CoP y (mm) | active")
    for p, mc in CASES:
        for F in LOADS:
            row = []
            for th in TILTS:
                r = press(p, mc, th, F); out[f"{p}|mccd{mc}|F{F:g}|t{th:g}"] = {k: (float(v) if v is not None else None) for k, v in r.items()}; row.append(r)
            print(f"{p:6s} {mc}   {F:g} | " + " ".join((f"{r['Mx_dist_Nmm']:7.2f}" if r['settled'] else "    n/s") for r in row) + " | "
                  + " ".join(f"{r['cop_y_mm']:5.2f}" for r in row) + " | " + " ".join(f"{r['active']:.0f}" for r in row) + " | Fz/F " + " ".join(f"{r['Fz_N']/F:.2f}" for r in row), flush=True)
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
