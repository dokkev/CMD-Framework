# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch E12: can a pad-only contact that stiffens with depth stop the through-pad overshoot without
destabilising the simulation? CPU MuJoCo with the training settings (elliptic, impratio 1000, implicitfast, Newton,
dt 1/240), a 4 mm pad box on a rigid link, a 30 g sphere (R 10 mm) pressed by F = 1..50 N. MuJoCo's impedance d(r)
rises from dmin to dmax over solimp's width (shape mid, power); the training pad has width 1 mm (d constant beyond),
so its depth grows linearly with F. With width near the pad's thickness and dmax close to 1 the pad hardens as it
compresses, like a real pad bottoming out. Per solimp: the steady depth into the pad at each F (against the FEM pad's
a F^b), whether it reaches the link, and the residual speed at steady state (chatter).

    uv run python scripts/stay_in_touch/mj_pad_stiffening.py
"""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

MM = 1e-3
PAD_T = 4.0
CASES = {
    "training (0.95,0.99,1mm)": (0.95, 0.99, 0.001, 0.5, 2.0),
    "w3 d0.999 p2": (0.95, 0.999, 0.003, 0.5, 2.0),
    "w3 d0.9999 p2": (0.95, 0.9999, 0.003, 0.5, 2.0),
    "w3 d0.9999 p3 mid0.7": (0.95, 0.9999, 0.003, 0.7, 3.0),
    "w3.5 d0.99995 p4 mid0.8": (0.95, 0.99995, 0.0035, 0.8, 4.0),
}
FORCES = (1, 2, 5, 10, 20, 35, 50)


def xml(si):
    s = " ".join(str(v) for v in si)
    return f"""<mujoco><option timestep="{1 / 240}" gravity="0 0 0" cone="elliptic" impratio="1000"
 integrator="implicitfast" solver="Newton" iterations="100" ls_iterations="50"/>
<worldbody>
 <geom name="link" type="box" size="0.03 0.01 0.003" pos="0 0 {-(PAD_T + 3) * MM}" solref="0.012 1" solimp="0.95 0.99 0.001 0.5 2" condim="1"/>
 <geom name="pad" type="box" size="0.03 0.01 {PAD_T / 2 * MM}" pos="0 0 {-PAD_T / 2 * MM}" solref="0.012 1" solimp="{s}" condim="1"/>
 <body name="o" pos="0 0 0.01"><joint name="z" type="slide" axis="0 0 1" damping="20"/>
  <geom name="o" type="sphere" size="0.01" mass="0.03" solref="0.012 1" solimp="{s}" condim="1"/></body>
</worldbody></mujoco>"""


def run(si):
    m = mujoco.MjModel.from_xml_string(xml(si))
    d = mujoco.MjData(m)
    out = []
    for F in FORCES:
        vs, zs = [], []
        for i in range(int(0.6 * 240)):
            d.qfrc_applied[0] = -F
            mujoco.mj_step(m, d)
            if not np.isfinite(d.qpos).all():
                return out + [{"F": F, "error": "non-finite"}]
            if i > int(0.4 * 240):
                vs.append(abs(d.qvel[0]))
                zs.append(d.qpos[0])
        depth = -np.mean(zs) / MM  # the slide's displacement from first touch (the sphere starts touching)
        link = max([-d.contact[c].dist / MM for c in range(d.ncon)
                    if {m.geom(d.contact[c].geom1).name, m.geom(d.contact[c].geom2).name} == {"o", "link"}] + [0.0])
        out.append({"F": F, "depth_mm": round(float(depth), 3), "link_overlap_mm": round(float(link), 3),
                    "residual_speed_mm_s": round(float(np.max(vs)) / MM, 2)})
    return out


def calibrate(fem):
    """The solimp (dmin, dmax, width, mid, power) whose steady depth curve is closest (log error) to each FEM curve."""
    best = {}
    for d0 in (0.95, 0.97, 0.98, 0.99, 0.995):
        for d1 in (0.999, 0.9995, 0.9999):
            for w in (0.002, 0.003, 0.004):
                for mid, pw in ((0.5, 2.0), (0.5, 3.0), (0.7, 3.0)):
                    si = (d0, d1, w, mid, pw)
                    r = run(si)
                    if any("error" in x for x in r):
                        continue
                    dep = np.array([x["depth_mm"] for x in r])
                    if (dep <= 0).any():
                        continue
                    for mat, (a, b) in fem.items():
                        ref = np.minimum(a * np.array(FORCES, float) ** b, 0.75 * PAD_T)
                        err = float(np.sqrt(np.mean(np.log(dep / ref) ** 2)))
                        if mat not in best or err < best[mat][0]:
                            best[mat] = (err, si, dep.round(2).tolist(), max(x["residual_speed_mm_s"] for x in r))
    return best


def main() -> int:
    fem = {"silicone": (0.455, 0.64), "tpu": (0.187, 0.50)}  # sphere R10 on the 4 mm FEM pad (joint_press.json)
    res = {}
    print("F (N):", FORCES)
    for mat, (a, b) in fem.items():
        print(f"  FEM {mat:8s} depth: " + " ".join(f"{min(a * F ** b, 0.75 * PAD_T):5.2f}" for F in FORCES))
    for name, si in CASES.items():
        r = run(si)
        res[name] = r
        print(f"{name:26s} depth: " + " ".join(f"{x.get('depth_mm', float('nan')):5.2f}" for x in r)
              + " | link: " + " ".join(f"{x.get('link_overlap_mm', float('nan')):4.2f}" for x in r)
              + " | residual speed max " + f"{max(x.get('residual_speed_mm_s', np.nan) for x in r):.2f} mm/s"
              + (" | NON-FINITE" if any("error" in x for x in r) else ""))
    best = calibrate(fem)
    for mat, (err, si, dep, rv) in best.items():
        print(f"best for {mat}: solimp {si} log-rms error {err:.2f} depth {dep} residual speed {rv:.2f} mm/s")
    res["calibrated"] = {m: {"solimp": v[1], "log_rms": v[0], "depth": v[2]} for m, v in best.items()}
    out = Path("logs/stay_in_touch/mj_pad_stiffening.json")
    out.write_text(json.dumps(res, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
