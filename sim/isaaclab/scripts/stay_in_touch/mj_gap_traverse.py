# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: the gap-traverse benchmark (sim/drake/contact_gap_traverse.py) in MuJoCo, the solver MuJoCo-Warp
ports, with the training contact model (contact_model.py pad13_condim4_v1: solref, solimp; the walk task's 1/240 s
physics step). CPU MuJoCo is used because the benchmark is one small scene; the contact model and solver are the same.

Scene: two pads (boxes, 20 x 20 x 3 mm, faces at z = 0, a gap G between them, optionally the gap-side edges rounded
by r: a box short of the edge plus a capsule along y), a rigid floor 6 mm below the faces, a cylinder (rho 10 mm, axis
y) on slide joints x, z and a hinge (rolling) or no hinge (sliding). x follows a ramp at 20 mm/s through a stiff
position servo, z carries a 1 N load. The overlap with each pad and the floor is computed analytically from the
cylinder's centre (sit_analyze.py's rule) and classed by report/SiT/penetration_spec.md v1.

    uv run python scripts/stay_in_touch/mj_gap_traverse.py [--solref 0.012] [--substep_dt 0.0041667]
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
from pathlib import Path

import mujoco
import numpy as np

PAD_L, PAD_W, PAD_T, FLOOR, RHO = 20.0, 20.0, 3.0, 6.0, 10.0


def mjcf(gap, edge_r, mode, mu, solref, dt, solimp):
    mm = 1e-3
    sr = f'solref="{solref} 1" solimp="{" ".join(str(v) for v in solimp)}"'
    pads = []
    for side, sgn in (("l", -1), ("r", 1)):
        c = sgn * (gap / 2 + PAD_L / 2)
        e = sgn * gap / 2  # the gap-side edge x
        r = min(edge_r, PAD_T / 2)
        if r <= 0:
            pads.append(f'<geom name="pad_{side}" type="box" pos="{c * mm} 0 {-PAD_T / 2 * mm}" '
                        f'size="{PAD_L / 2 * mm} {PAD_W / 2 * mm} {PAD_T / 2 * mm}" friction="{mu} 0.003 0.0001" {sr}/>')
        else:  # a box short of the edge by r, plus a capsule of radius r along y whose top touches the face
            cx = c - sgn * r / 2
            pads.append(f'<geom name="pad_{side}" type="box" pos="{cx * mm} 0 {-PAD_T / 2 * mm}" '
                        f'size="{(PAD_L - r) / 2 * mm} {PAD_W / 2 * mm} {PAD_T / 2 * mm}" friction="{mu} 0.003 0.0001" {sr}/>')
            pads.append(f'<geom name="pad_{side}_r" type="capsule" pos="{(e - sgn * r) * mm} 0 {-r * mm}" '
                        f'zaxis="0 1 0" size="{r * mm} {PAD_W / 2 * mm}" friction="{mu} 0.003 0.0001" {sr}/>')
            pads.append(f'<geom name="pad_{side}_s" type="box" pos="{(e - sgn * r) * mm} 0 {-(PAD_T + 2 * r) / 2 * mm}" '
                        f'size="{r * mm} {PAD_W / 2 * mm} {(PAD_T - 2 * r) / 2 * mm + 1e-6}" friction="{mu} 0.003 0.0001" {sr}/>')
    hinge = '<joint name="spin" type="hinge" axis="0 1 0" damping="1e-6"/>' if mode == "roll" else ""
    return f"""<mujoco>
  <option timestep="{dt}" gravity="0 0 0" cone="elliptic" impratio="10" integrator="implicitfast"/>
  <worldbody>
    {"".join(pads)}
    <geom name="floor" type="box" pos="0 0 {-(FLOOR + 1) * mm}" size="{(gap / 2 + PAD_L) * mm} {PAD_W / 2 * mm} {1 * mm}"
          friction="0.5 0.003 0.0001" {sr}/>
    <body name="cx">
      <joint name="x" type="slide" axis="1 0 0"/>
      <inertial pos="0 0 0" mass="0.001" diaginertia="1e-8 1e-8 1e-8"/>
      <body name="cz">
        <joint name="z" type="slide" axis="0 0 1" damping="20"/>
        <inertial pos="0 0 0" mass="0.001" diaginertia="1e-8 1e-8 1e-8"/>
        <body name="cyl">
          {hinge}
          <geom name="cyl" type="cylinder" zaxis="0 1 0" size="{RHO * mm} 0.02" mass="0.03" condim="4"
                friction="{mu} 0.003 0.0001" {sr}/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="px" joint="x" kp="2000" kv="40"/>
    <motor name="fz" joint="z" gear="1"/>
  </actuator>
</mujoco>"""


def overlaps(x, z, gap, edge_r):
    """Deepest overlap (mm) of the cylinder (centre x, z) with the pads and with the floor, analytic."""
    def dist_rect(px, pz, x0, x1, z0, z1, r, corner):
        if r > 0:
            cx = corner - r if corner == x1 else corner + r
            cz = z1 - r
            if ((px > cx) if corner == x1 else (px < cx)) and pz > cz:
                return math.hypot(px - cx, pz - cz) - r
        dx, dz = max(x0 - px, 0.0, px - x1), max(z0 - pz, 0.0, pz - z1)
        if dx == 0 and dz == 0:
            return -min(px - x0, x1 - px, pz - z0, z1 - pz)
        return math.hypot(dx, dz)
    r = min(edge_r, PAD_T / 2)
    dp = max(RHO - dist_rect(x, z, -gap / 2 - PAD_L, -gap / 2, -PAD_T, 0, r, -gap / 2),
             RHO - dist_rect(x, z, gap / 2, gap / 2 + PAD_L, -PAD_T, 0, r, gap / 2), 0.0)
    df = max(RHO - dist_rect(x, z, -gap / 2 - PAD_L, gap / 2 + PAD_L, -FLOOR - 2, -FLOOR, 0, None), 0.0)
    return dp, df


def run(gap, edge_r, mode, mu, solref, dt, solimp=(0.95, 0.99, 0.001, 0.5, 2.0), speed=20.0, load=1.0):
    m = mujoco.MjModel.from_xml_string(mjcf(gap, edge_r, mode, mu, solref, dt, solimp))
    d = mujoco.MjData(m)
    x0, x1 = -(gap / 2 + 14.0), gap / 2 + 14.0
    d.qpos[0], d.qpos[1] = x0 * 1e-3, RHO * 1e-3
    settle, t_end = 0.3, 0.3 + (x1 - x0) / speed + 0.3
    pad_max = floor_max = 0.0
    bad_s = 0.0
    n = int(t_end / dt)
    for i in range(n):
        t = i * dt
        d.ctrl[0] = (x0 + speed * max(0.0, min(t - settle, (x1 - x0) / speed))) * 1e-3
        d.ctrl[1] = -load
        mujoco.mj_step(m, d)
        if t > settle:
            dp, df = overlaps(d.qpos[0] * 1e3, d.qpos[1] * 1e3, gap, edge_r)
            pad_max, floor_max = max(pad_max, dp), max(floor_max, df)
            if dp > 1.0 or df > 0.2:
                bad_s += dt
    worst = 4 if (pad_max > PAD_T or floor_max > 0.2) else 3 if pad_max > 1.0 else 1
    lag = (x1 - d.qpos[0] * 1e3)
    return {"gap": gap, "edge_r": edge_r, "mode": mode, "mu": mu, "solref": solref, "dt": dt, "pad_max_mm": pad_max,
            "floor_max_mm": floor_max, "worst_class": worst, "unacceptable_s": bad_s, "trapped": bool(lag > 5.0)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--solrefs", type=float, nargs="+", default=[0.012])
    ap.add_argument("--dts", type=float, nargs="+", default=[1 / 240])
    ap.add_argument("--mus", type=float, nargs="+", default=[0.5, 1.3])
    ap.add_argument("--loads", type=float, nargs="+", default=[1.0])
    ap.add_argument("--gaps", type=float, nargs="+", default=[2, 5, 8, 12, 18, 24])
    ap.add_argument("--out", type=Path, default=Path("logs/stay_in_touch/mj_gap_traverse.json"))
    args = ap.parse_args()
    rows = []
    for gap, er, mode, mu, sr, dt, load in itertools.product(args.gaps, [0.0, 1.5], ["roll", "slide"],
                                                             args.mus, args.solrefs, args.dts, args.loads):
        if sr < 2 * dt - 1e-12:
            continue  # below MuJoCo's stability floor (it would be clamped)
        r = run(gap, er, mode, mu, sr, dt, load=load)
        r["load"] = load
        rows.append(r)
        print(f"F {load:3.0f} G {gap:4.0f} r_e {er:3.1f} {mode:5s} mu {mu:3.1f} solref {sr:.4f} dt {dt:.5f} | pad {r['pad_max_mm']:5.2f} "
              f"floor {r['floor_max_mm']:5.2f} mm | C{r['worst_class']} for {1e3 * r['unacceptable_s']:5.0f} ms"
              f"{' TRAPPED' if r['trapped'] else ''}", flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
