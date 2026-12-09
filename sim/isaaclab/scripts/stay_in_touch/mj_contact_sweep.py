# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: where does MuJoCo's pad penetration come from? A static press of the walk task's cylinder on one pad
in CPU MuJoCo with the training solver settings (pad13_condim4_v1: elliptic cone, impratio 1000, implicitfast, Newton
solver 100 iterations, one contact per geom pair, the 1/240 s physics step), sweeping the contact parameters and the
pad's face curvature.

The soft-constraint prediction (MuJoCo's documented constraint model, one normal row, a fixed pad): in steady state
the constrained acceleration vanishes, d k r = (1 - d) a0, with k = d / (dmax^2 tc^2 zeta^2), a0 = F / m and d = d(r)
from solimp, so

    r = (1 - d(r)) a0 dmax^2 tc^2 zeta^2 / d(r)^2

solved for r by fixed point. The measured depth is MuJoCo's own contact distance (negative = overlap) averaged over
the last 0.2 s.

Pad: the walk task's proximal pad (44 x 19 x 3 mm), built with ``contact_interface.pad_mesh`` for each profile, fixed,
face up. Object: the walk cylinder (radius 15 mm, length 70 mm, 30 g) with its axis across the pad's width, on a
vertical slide (no rocking), pressed with F after touching.

    uv run python scripts/stay_in_touch/mj_contact_sweep.py
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from code_isaaclab.contact_interface import PadProfile, pad_mesh

HALF = (0.022, 0.0015, 0.0095)  # proximal pad: length, thickness, width (half extents, local x, y = normal, z)
R_CYL, L_CYL, M_CYL = 0.015, 0.070, 0.030
BASE = dict(tc=0.012, zeta=1.0, solimp=(0.95, 0.99, 0.001, 0.5, 2.0), dt=1 / 240, mass=M_CYL, impratio=1000.0,
            multiccd=False)  # fmt: skip

PROFILES = {
    "box": None,  # a primitive box (MuJoCo box-cylinder, general convex)
    "flat": PadProfile("flat"),
    "crown1": PadProfile("crowned", crown_mm=1.0),
    "dome0.5": PadProfile("dome", crown_mm=0.5, crown_wid_mm=0.5),
    "dome1x1": PadProfile("dome1x1", crown_mm=1.0, crown_wid_mm=1.0),
    "dome1.5x1": PadProfile("dome", crown_mm=1.5, crown_wid_mm=1.0),
}


def solimp_d(r, solimp):
    dmin, dmax, width, mid, power = solimp
    x = min(max(r / width, 0.0), 1.0)
    if x >= 1.0:
        return dmax
    y = x**power / mid ** (power - 1) if x <= mid else 1 - (1 - x) ** power / (1 - mid) ** (power - 1)
    return dmin + y * (dmax - dmin)


def predicted_depth(force, p, inv_w):
    """``inv_w``: MuJoCo's approximate inverse mass of the contact row (the bodies' ``body_invweight0``), which sets
    the regularizer R = (1 - d) / d * inv_w; the true inverse mass cancels in the steady state."""
    dmax = p["solimp"][1]
    tc = max(p["tc"], 2 * p["dt"])  # MuJoCo's refsafe clamp
    r = 1e-4
    for _ in range(200):
        d = solimp_d(r, p["solimp"])
        r = 0.5 * r + 0.5 * (1 - d) * inv_w * force * dmax**2 * tc**2 * p["zeta"] ** 2 / d**2
    return r


def mjcf(profile_key, p):
    prof = PROFILES[profile_key]
    sr = f'solref="{p["tc"]} {p["zeta"]}" solimp="{" ".join(str(v) for v in p["solimp"])}"'
    asset = ""
    if prof is None:
        pad = f'<geom name="pad" type="box" size="{HALF[0]} {HALF[1]} {HALF[2]}" {sr} friction="1.3 0.003 0.0001" condim="4"/>'
    else:
        pts, counts, idx = pad_mesh(HALF, prof)
        asset = (f'<asset><mesh name="padm" vertex="{" ".join(f"{v:.7f}" for v in np.asarray(pts).ravel())}"/></asset>')
        pad = f'<geom name="pad" type="mesh" mesh="padm" {sr} friction="1.3 0.003 0.0001" condim="4"/>'
    flags = '<flag multiccd="enable"/>' if p["multiccd"] else ""
    # pad local y (normal) -> world z: rotate +90 deg about x; the width (local z) -> world -y, the cylinder's axis
    return f"""<mujoco>
  <compiler boundmass="1e-6" boundinertia="1e-12"/>
  <option timestep="{p['dt']}" gravity="0 0 0" cone="elliptic" impratio="{p['impratio']}" integrator="implicitfast"
          solver="Newton" iterations="100" ls_iterations="50">{flags}</option>
  {asset}
  <worldbody>
    <body name="pad" pos="0 0 0" quat="0.7071068 0.7071068 0 0">{pad}</body>
    <body name="cyl" pos="{p.get('x', 0.0)} 0 {HALF[1] + R_CYL + p.get('z0', 0.0)}">
      <joint name="z" type="slide" axis="0 0 1"/>
      <geom name="cyl" type="cylinder" zaxis="0 1 0" size="{R_CYL} {L_CYL / 2}" mass="{p['mass']}" condim="4"
            friction="0.5 0.003 0.0001" {sr}/>
    </body>
  </worldbody>
</mujoco>"""


def press(profile_key, force, p, t_end=0.8, ramp=0.1):
    prof = PROFILES[profile_key]
    top = HALF[1] if prof is None else HALF[1]  # the dome/crown apex is at the full thickness
    m = mujoco.MjModel.from_xml_string(mjcf(profile_key, p))
    d = mujoco.MjData(m)
    inv_w = m.body_invweight0[m.body("cyl").id, 0] + m.body_invweight0[m.body("pad").id, 0]
    zc = []
    n = int(t_end / p["dt"])
    depths, ncon = [], []
    for i in range(n):
        t = i * p["dt"]
        d.qfrc_applied[0] = -force * min(1.0, t / ramp)
        mujoco.mj_step(m, d)
        if t > t_end - 0.2:
            dist = [d.contact[j].dist for j in range(d.ncon)]
            depths.append(-min(dist) if dist else -(d.qpos[0] + top + R_CYL - top - R_CYL))
            ncon.append(d.ncon)
            zc.append(d.qpos[0])
    depths = np.asarray(depths)
    return {"depth_mm": 1e3 * float(depths.mean()), "osc_mm": 1e3 * float(depths.max() - depths.min()),
            "sink_mm": 1e3 * float(-np.mean(zc)), "ncon": float(np.mean(ncon)),
            "inv_w": float(inv_w), "pred_mm": 1e3 * predicted_depth(force, p, inv_w)}  # fmt: skip


def impact(profile_key, force, v0, p, t_end=0.6):
    """A servo-like drive: a position actuator (kp 5 kN/m, critically damped for the 30 g cylinder, force limited to
    F) whose target moves into the pad at v0 (m/s) from 0.5 mm above it to 10 mm inside it, then stays. Peak and
    steady depth, the last 0.2 s's oscillation, contact losses after the first touch, and whether the state stays
    finite. The steady depth should equal the static prediction at F."""
    xml = mjcf(profile_key, {**p, "z0": 0.0005}).replace("</worldbody>", """</worldbody>
  <actuator><position name="drive" joint="z" kp="5000" kv="24" forcelimited="true" forcerange="-%g %g"/></actuator>""" % (force, force))
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    peak, tail, touched, losses, prev = 0.0, [], False, 0, False
    for i in range(int(t_end / p["dt"])):
        t = i * p["dt"]
        d.ctrl[0] = -min(v0 * t, 0.0105)
        mujoco.mj_step(m, d)
        if not np.isfinite(d.qpos[0]):
            return {"finite": False}
        dep = -min((d.contact[j].dist for j in range(d.ncon)), default=1.0)
        now = d.ncon > 0 and dep > 0
        touched |= now
        losses += int(touched and prev and not now)
        prev = now
        peak = max(peak, dep)
        if t > t_end - 0.2:
            tail.append(dep)
    inv_w = m.body_invweight0[m.body("cyl").id, 0]
    return {"finite": True, "peak_mm": 1e3 * peak, "steady_mm": 1e3 * float(np.mean(tail)),
            "pred_mm": 1e3 * predicted_depth(force, p, inv_w), "osc_mm": 1e3 * float(np.ptp(tail)), "bounces": losses}


def main_impact(out: Path) -> int:
    rows = []
    for tc, zeta, dmax in [(0.012, 1.0, 0.99), (0.012, 1.0, 0.999), (0.012, 1.0, 0.9999), (0.012, 0.5, 0.99),
                           (0.0084, 1.0, 0.99), (0.0084, 1.0, 0.999), (0.012, 2.0, 0.99)]:
        for force, v0 in [(1.0, 0.05), (30.0, 0.05), (30.0, 0.3), (60.0, 0.3)]:
            p = {**BASE, "tc": tc, "zeta": zeta, "solimp": (min(0.95, dmax), dmax, 0.001, 0.5, 2.0)}
            r = impact("dome1x1", force, v0, p)
            rows.append({"tc": tc, "zeta": zeta, "dmax": dmax, "force": force, "v0": v0, **r})
            print(f"tc {tc:.4f} zeta {zeta:.1f} dmax {dmax:.4f} F {force:4.0f} v0 {v0:.1f} | " +
                  (" ".join(f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}" for k, v in r.items())), flush=True)
    out.write_text(json.dumps(rows, indent=1))
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("logs/stay_in_touch/mj_contact_sweep.json"))
    ap.add_argument("--impact", action="store_true", help="the dynamic check instead of the static sweep")
    args = ap.parse_args()
    if args.impact:
        return main_impact(args.out.with_name("mj_contact_impact.json"))
    rows = []

    def run(tag, profile_key, force, **over):
        p = {**BASE, **over}
        r = press(profile_key, force, p)
        row = {"tag": tag, "profile": profile_key, "force": force, **{k: (list(v) if isinstance(v, tuple) else v)
               for k, v in p.items()}, **r}  # fmt: skip
        rows.append(row)
        print(f"{tag:10s} {profile_key:9s} F {force:3.0f} | depth {r['depth_mm']:6.3f} sink {r['sink_mm']:6.3f} "
              f"pred {r['pred_mm']:6.3f} osc {r['osc_mm']:6.3f} mm ncon {r['ncon']:.1f} | "
              + " ".join(f"{k}={v}" for k, v in over.items()), flush=True)  # fmt: skip

    forces = (1.0, 3.0, 6.0)
    for prof in PROFILES:  # 1. the pad's face curvature at the training contact model
        for f in forces:
            run("profile", prof, f)
    for prof in ("flat", "dome1x1"):  # 2. contact parameters one at a time around the training model
        for f in forces:
            for tc in (0.0084, 0.02, 0.005):
                run("tc", prof, f, tc=tc)
            for zeta in (0.5, 2.0):
                run("zeta", prof, f, zeta=zeta)
            for dmin, dmax in ((0.9, 0.95), (0.99, 0.999), (0.999, 0.9999)):
                run("dmax", prof, f, solimp=(dmin, dmax, 0.001, 0.5, 2.0))
            for width in (0.0001, 0.005):
                run("width", prof, f, solimp=(0.95, 0.99, width, 0.5, 2.0))
            run("mass", prof, f, mass=0.3)
            run("dt", prof, f, dt=1 / 480)
            run("dt_tc", prof, f, dt=1 / 480, tc=0.0042)
            run("impratio", prof, f, impratio=10.0)
            run("multiccd", prof, f, multiccd=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
