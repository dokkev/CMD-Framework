# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: sim/drake/joint_task.py in MuJoCo-Warp with the training contact model (solref 0.012 s, solimp
(0.95, 0.99, 1 mm), elliptic, impratio 1000, implicitfast, dt 1/240 s), frictionless (condim 1). Every part of the
joint region's moving bodies is on x / z / hinge joints with position actuators at servo stiffness (joint_task.py's
gains, the commanded velocity fed forward as a force); the same contact parameters on every geom, as in training. Logged every 5 ms as the Drake task, plus the deepest contact with a rigid part.

    uv run python scripts/stay_in_touch/mjw_joint_task.py
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "drake"))
import joint_geometry as J  # noqa: E402
import joint_kin as K  # noqa: E402
from joint_task import _rect  # noqa: E402

MM = 1e-3
K_T, D_N, D_T, MASS = 1.0e4, 20.0, 40.0, 0.03
LEVER, ARM, KQ, DQ = 0.02, 0.0031, 5.0, 0.08  # as joint_task.py: servo-held bodies
BODY_MASS, BODY_I = ARM / LEVER ** 2, ARM
KP_T, KD_T, KP_R, KD_R = KQ / LEVER ** 2, DQ / LEVER ** 2, KQ, DQ
SR = 'solref="{tc} 1" solimp="{d0} {d1} 0.001 0.5 2"'


def mjcf(design, obj, dt=1 / 240, tc=0.012, d0=0.95, d1=0.99, rigid=None, pad=None):
    """``pad``: (dmin, dmax, width m, mid, power) for the pads, bridge and sleeves only (solmix 1000 so the pair takes
    it): a contact that stiffens with depth (mj_pad_stiffening.py's calibration to the FEM pad)."""
    sr = SR.format(tc=tc, d0=d0, d1=d1)
    rsr = sr if rigid is None else SR.format(tc=rigid[0], d0=rigid[1], d1=rigid[2])
    psr = sr if pad is None else (f'solref="{tc} 1" solimp="{" ".join(str(v) for v in pad)}" solmix="1000"')
    assets, geoms = [], {}
    hand = 'contype="2" conaffinity="1" condim="1"'
    for name, kind, bn, shape in K.parts(design):
        p = rsr + ' solmix="1000"' if kind == "rigid" else psr
        if shape[0] == "quad" and _rect(shape[1]) is not None:  # rectangles as boxes, as in joint_task.py
            c, hx, hz, ang = _rect(shape[1])
            g = (f'<geom name="{name}" type="box" pos="{c[0] * MM} 0 {c[1] * MM}" euler="0 {-math.degrees(ang)} 0" '
                 f'size="{hx * MM} {J.W / 2 * MM} {hz * MM}" {hand} {p}/>')
        elif shape[0] == "quad":
            v = [(q[0] * MM, y * MM, q[1] * MM) for y in (-J.W / 2, J.W / 2) for q in shape[1]]
            assets.append(f'<mesh name="m_{name}" vertex="{" ".join(f"{a:.8f}" for t in v for a in t)}"/>')
            g = f'<geom name="{name}" type="mesh" mesh="m_{name}" {hand} {p}/>'
        elif shape[0] == "circle":
            c = shape[2]
            g = (f'<geom name="{name}" type="cylinder" pos="{c[0] * MM} 0 {c[1] * MM}" zaxis="0 1 0" '
                 f'size="{shape[1] * MM} {J.W / 2 * MM}" {hand} {p}/>')
        elif shape[0] == "box":
            h = shape[1]
            g = f'<geom name="{name}" type="box" size="{h[0] * MM} {J.W / 2 * MM} {h[1] * MM}" {hand} {p}/>'
        else:
            r, hl = shape[1], shape[2]
            g = (f'<geom name="{name}" type="capsule" fromto="{-hl * MM} 0 0 {hl * MM} 0 0" size="{r * MM}" '
                 f'{hand} {p}/>')
        geoms.setdefault(bn, []).append(g)
    bodies = list(geoms.pop("world"))
    acts = []
    for bn, gs in geoms.items():
        bodies.append(f'<body name="b_{bn}"><joint name="{bn}_x" type="slide" axis="1 0 0"/>'
                      f'<joint name="{bn}_z" type="slide" axis="0 0 1"/><joint name="{bn}_r" type="hinge" axis="0 1 0"/>'
                      f'<inertial pos="0 0 0" mass="{BODY_MASS}" diaginertia="{BODY_I} {BODY_I} {BODY_I}"/>{"".join(gs)}</body>')
        for c, kp, kv in (("x", KP_T, KD_T), ("z", KP_T, KD_T), ("r", KP_R, KD_R)):
            acts.append(f'<position name="a_{bn}_{c}" joint="{bn}_{c}" kp="{kp}" kv="{kv}" ctrlrange="-10 10" '
                        f'ctrllimited="false"/>')
    if obj == "sphere":
        og = f'type="sphere" size="{J.OBJECTS[obj] * MM}"'
    elif obj in ("cylinder", "bar"):
        og = f'type="cylinder" size="{J.OBJECTS[obj] * MM} 0.02" zaxis="0 1 0"'
    else:
        s = J.OBJECTS[obj] * MM / 2
        og = f'type="box" size="{s} {s} {s}" euler="0 45 0"'
    return f"""<mujoco>
  <compiler angle="degree"/>
  <option timestep="{dt}" gravity="0 0 0" cone="elliptic" impratio="1000" integrator="implicitfast" solver="Newton"
          iterations="100" ls_iterations="50"/>
  <asset>{"".join(assets)}</asset>
  <worldbody>
    {"".join(bodies)}
    <body name="obj">
      <joint name="ox" type="slide" axis="1 0 0" damping="{D_T}"/>
      <joint name="oz" type="slide" axis="0 0 1" damping="{D_N}"/>
      <geom name="obj" {og} mass="{MASS}" contype="1" conaffinity="2" condim="1" {sr}/>
    </body>
  </worldbody>
  <actuator><position name="a_ox" joint="ox" kp="{K_T}" kv="0"/>{"".join(acts)}</actuator>
</mujoco>"""


def run(design, obj, scen, force, **kw):
    t0 = time.time()
    m = mujoco.MjModel.from_xml_string(mjcf(design, obj, **kw))
    d = mujoco.MjData(m)
    names = K.moving_bodies(design)
    adr = {n: [m.jnt_qposadr[m.joint(f"{n}_{c}").id] for c in "xzr"] for n in names}
    vadr = {n: [m.jnt_dofadr[m.joint(f"{n}_{c}").id] for c in "xzr"] for n in names}
    aid = {n: [m.actuator(f"a_{n}_{c}").id for c in "xzr"] for n in names}
    a_ox = m.actuator("a_ox").id
    ox, oz = m.jnt_qposadr[m.joint("ox").id], m.jnt_qposadr[m.joint("oz").id]
    dox, doz = m.jnt_dofadr[m.joint("ox").id], m.jnt_dofadr[m.joint("oz").id]
    x0, _ = K.rest_of_t(design, scen, 0.0)
    z0 = K.touching_z(design, obj, x0)
    for n, (p, v) in K.body_state(design, 0.0, scen=scen).items():
        d.qpos[adr[n]] = [p[0] * MM, p[1] * MM, -p[2]]
    d.qpos[ox], d.qpos[oz] = x0 * MM, z0 * MM
    mm, dd = mjw.put_model(m), mjw.put_data(m, d, nconmax=128, njmax=512)
    rid = {m.geom(n).id for n, k, _, _ in K.parts(design) if k == "rigid"}
    dt = m.opt.timestep
    traj, cons = [], []
    oid = m.geom("obj").id
    gcls = {m.geom(n).id: (1 if k == "rigid" else 2 if (k == "bridge" or n.endswith("_sleeve")) else 0)
            for n, k, _, _ in K.parts(design)}
    every = max(1, int(round(0.005 / dt)))
    ctrl = np.zeros((1, m.nu), np.float32)
    frc = np.zeros((1, m.nv), np.float32)
    for i in range(int(round(K.t_end(scen) / dt))):
        t = (i + 1) * dt
        frc[:] = 0.0
        frc[0, doz] = K.fz_of_t(t, force, scen)
        for n, (p, v) in K.body_state(design, t, scen=scen).items():
            ctrl[0, aid[n]] = [p[0] * MM, p[1] * MM, -p[2]]
            frc[0, vadr[n]] = [KD_T * v[0] * MM, KD_T * v[1] * MM, -KD_R * v[2]]
        r, _ = K.rest_of_t(design, scen, t)
        ctrl[0, a_ox] = r * MM
        dd.ctrl.assign(ctrl)
        dd.qfrc_applied.assign(frc)
        mjw.step(mm, dd)
        if (i + 1) % every == 0:
            qp, qv = dd.qpos.numpy()[0], dd.qvel.numpy()[0]
            if not np.isfinite(qp).all():
                return {"model": "mjwarp", "design": design, "obj": obj, "scenario": scen, "force": force,
                        "error": "non-finite", "t": t}
            nac = int(dd.nacon.numpy()[0])
            geoms, dist = dd.contact.geom.numpy()[:nac], dd.contact.dist.numpy()[:nac]
            hd = max([-x for (g1, g2), x in zip(geoms, dist) if g1 in rid or g2 in rid] + [0.0])
            eadr = dd.contact.efc_address.numpy()[:nac]
            eadr = eadr[:, 0] if eadr.ndim == 2 else eadr
            ef = dd.efc.force.numpy()
            ef = ef[0] if ef.ndim == 2 else ef
            # every object contact: (depth mm, normal force N, part class: 0 pad, 1 rigid, 2 bridge or sleeve)
            cons.append([(round(float(-x) / MM, 4), round(float(ef[a_]) if a_ >= 0 else 0.0, 4),
                          gcls.get(g2 if g1 == oid else g1, 0)) for (g1, g2), x, a_ in zip(geoms, dist, eadr)
                         if oid in (g1, g2)])
            vo = max(abs(qv[dox]), abs(qv[doz]))
            bp = [v_ for n in names for v_ in (qp[adr[n][0]] / MM, qp[adr[n][1]] / MM, -qp[adr[n][2]])]
            traj.append((t, K.q_of_t(t, scen)[0], r, qp[ox] / MM, qp[oz] / MM, -K_T * (qp[ox] - r * MM), hd / MM,
                         float(vo), nac, *bp))
    return {"model": "mjwarp", "design": design, "obj": obj, "scenario": scen, "force": force,
            "traj": np.round(np.array(traj), 5).tolist(), "bodies": names, "contacts": cons, "sec": time.time() - t0}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--designs", nargs="+", default=["rev", "rev_knuckle", "cfl", "cfl_cont"])
    ap.add_argument("--scenarios", nargs="+", default=list(K.SCENARIOS))
    ap.add_argument("--objects", nargs="+", default=list(K.TASK_OBJECTS))
    ap.add_argument("--forces", type=float, nargs="+", default=list(K.TASK_FORCES))
    ap.add_argument("--rigid", default=None, help="tc,dmin,dmax for the rigid parts (default: the training contact)")
    ap.add_argument("--pad", default=None, help="dmin,dmax,width,mid,power for pads, bridge and sleeves")
    ap.add_argument("--out", type=Path, default=Path("logs/stay_in_touch/mjw_joint_task.json"))
    args = ap.parse_args()
    wp.init()
    rigid = tuple(float(v) for v in args.rigid.split(",")) if args.rigid else None
    rows = []
    for design, obj, scen, force in itertools.product(args.designs, args.objects, args.scenarios, args.forces):
        r = run(design, obj, scen, force, rigid=rigid,
                pad=tuple(float(v) for v in args.pad.split(",")) if args.pad else None)
        r["rigid_contact"] = args.rigid or "training"
        r["pad_contact"] = args.pad or "training"
        rows.append(r)
        print(json.dumps({k: v for k, v in r.items() if k != "traj"}), flush=True)
        args.out.write_text(json.dumps(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
