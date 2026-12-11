# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: sim/drake/joint_press.py in MuJoCo-Warp with the training contact model (solref 0.012 s, solimp
(0.95, 0.99, 1 mm), elliptic, impratio 1000, dt 1/240 s), frictionless (condim 1) as the Drake runs.

The pads are convex meshes (extruded quadrilaterals from joint_geometry.pieces: two for discrete, two plus N_BRIDGE
bridge pieces for continuous), the pin housing a rigid cylinder. The object slides on x (a joint spring of K_T at the
placement) and z (pushed down by F). Same outputs as joint_press.py, plus the number of contacts and of the pieces
touched.

    uv run python scripts/stay_in_touch/mjw_joint_press.py
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "drake"))
import joint_geometry as J  # noqa: E402

MM = 1e-3
K_T, D_N, D_T, MASS = 1.0e4, 20.0, 40.0, 0.03
SR = 'solref="{tc} 1" solimp="{d0} {d1} 0.001 0.5 2"'


def mjcf(variant, q, obj, x, z, dt=1 / 240, tc=0.012, d0=0.95, d1=0.99, traverse=False, housing=None):
    """``housing``: (tc, dmin, dmax) for the pin housing alone (a stiffer contact on the rigid joint structure)."""
    sr = SR.format(tc=tc, d0=d0, d1=d1)
    hsr = sr if housing is None else SR.format(tc=housing[0], d0=housing[1], d1=housing[2])
    S = J.section(variant, q)
    ps = S.pieces()
    assets, geoms = [], []
    for name, quad, _, _ in ps:
        v = [(p[0] * MM, y * MM, p[1] * MM) for y in (-J.W / 2, J.W / 2) for p in quad]
        assets.append(f'<mesh name="{name}" vertex="{" ".join(f"{a:.8f}" for t in v for a in t)}"/>')
        geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" condim="1" {sr}/>')
    for name, c, r in S.circles:
        geoms.append(f'<geom name="{name}" type="cylinder" pos="{c[0] * MM} 0 {c[1] * MM}" zaxis="0 1 0" '
                     f'size="{r * MM} {J.W / 2 * MM}" condim="1" {hsr} solmix="1000"/>')
    for name, c, h, a in S.boxes:
        geoms.append(f'<geom name="{name}" type="box" pos="{c[0] * MM} 0 {c[1] * MM}" euler="0 {-math.degrees(a)} 0" '
                     f'size="{h[0] * MM} {J.W / 2 * MM} {h[1] * MM}" condim="1" {hsr} solmix="1000"/>')
    if obj == "sphere":
        og = f'type="sphere" size="{J.OBJECTS[obj] * MM}"'
    elif obj == "cylinder":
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
    {"".join(geoms)}
    <body name="obj" pos="0 0 0">
      <joint name="x" type="slide" axis="1 0 0" {"" if traverse else f'stiffness="{K_T}" springref="{x * MM}"'} damping="{D_T}"/>
      <joint name="z" type="slide" axis="0 0 1" damping="{D_N}"/>
      <geom name="obj" {og} mass="{MASS}" condim="1" {sr}/>
    </body>
  </worldbody>
  {f'<actuator><position joint="x" kp="{K_T}" kv="0"/></actuator>' if traverse else ""}
</mujoco>""", [n for n, _, _, _ in ps]


def run(variant, q, obj, pname, force, t_end=0.8, **kw):
    S = J.section(variant, q)
    gap = S.gap
    x = S.placements()[pname]
    z = S.touching_z(obj, x)
    xml, names = mjcf(variant, q, obj, x, z, **kw)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qpos[:] = [x * MM, z * MM]
    mm, dd = mjw.put_model(m), mjw.put_data(m, d, nconmax=64, njmax=256)
    rid = {m.geom(n).id for n in [c[0] for c in S.circles] + [b[0] for b in S.boxes]}
    oid = m.geom("obj").id
    f = np.zeros((1, 2), np.float32)
    f[0, 1] = -force
    tail_n, tail_pieces = [], []
    for i in range(int(t_end / m.opt.timestep)):
        dd.qfrc_applied.assign(f)
        mjw.step(mm, dd)
        if i * m.opt.timestep > t_end - 0.2:
            nac = int(dd.nacon.numpy()[0])
            tail_n.append(nac)
            tail_pieces.append(len({int(g) for pair in dd.contact.geom.numpy()[:nac] for g in pair if g != oid}))
    qpos = dd.qpos.numpy()[0]
    if not np.isfinite(qpos).all():
        return {"error": "non-finite"}
    d.qpos[:] = qpos
    d.qvel[:] = dd.qvel.numpy()[0]
    mujoco.mj_forward(m, d)
    housing = 0.0
    for c in range(d.ncon):
        con = d.contact[c]
        if con.geom1 in rid or con.geom2 in rid:
            fr = np.zeros(6)
            mujoco.mj_contactForce(m, d, c, fr)
            housing += abs(fr[0])
    qt, qn = qpos[0] - x * MM, qpos[1] - z * MM
    f_t = -K_T * qt
    return {"model": "mjwarp", "variant": variant, "q": q, "gap": gap, "obj": obj, "placement": pname, "x": x,
            "force": force, "sink_mm": float(-qn / MM), "slide_mm": float(qt / MM),
            "angle_deg": float(math.degrees(math.atan2(-f_t, force))), "housing_N": housing,
            "lost": bool(abs(qt) > 5 * MM or -qn > 8 * MM), "ncon": float(np.mean(tail_n)),
            "pieces_touched": float(np.mean(tail_pieces))}  # fmt: skip


def run_traverse(variant, q, obj, force, speed=0.02, **kw):
    """The spring's rest point moves from the face-6 placement to its mirror at ``speed`` after a 0.3 s settle (the
    Drake traverse); x, z, the tangential force and the housing contact every 5 ms."""
    S = J.section(variant, q)
    gap = S.gap
    pl = S.placements()
    x0 = pl["face-6"]
    x1 = 2 * pl["middle"] - x0
    z = S.touching_z(obj, x0)
    xml, _ = mjcf(variant, q, obj, x0, z, traverse=True, **kw)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    d.qpos[:] = [x0 * MM, z * MM]
    mm, dd = mjw.put_model(m), mjw.put_data(m, d, nconmax=64, njmax=256)
    rid = {m.geom(n).id for n in [c[0] for c in S.circles] + [b[0] for b in S.boxes]}
    f = np.zeros((1, 2), np.float32)
    f[0, 1] = -force
    t_move = (x1 - x0) * MM / speed
    t_end = 0.3 + t_move + 0.3
    dt = m.opt.timestep
    traj, ncon = [], []
    every = max(1, int(round(0.005 / dt)))
    for i in range(int(t_end / dt)):
        t = (i + 1) * dt
        rest = x0 + (x1 - x0) * min(max(t - 0.3, 0.0) / t_move, 1.0)
        dd.qfrc_applied.assign(f)
        dd.ctrl.assign(np.array([[rest * MM]], np.float32))
        mjw.step(mm, dd)
        if i % every == 0:
            qp = dd.qpos.numpy()[0]
            if not np.isfinite(qp).all():
                return {"model": "mjwarp", "variant": variant, "q": q, "obj": obj, "force": force, "error": "non-finite"}
            nac = int(dd.nacon.numpy()[0])
            geoms = dd.contact.geom.numpy()[:nac]
            dist = dd.contact.dist.numpy()[:nac]
            hd = max([-dd_ for (g1, g2), dd_ in zip(geoms, dist) if g1 in rid or g2 in rid] + [0.0])
            qv = dd.qvel.numpy()[0]
            traj.append((t, rest, qp[0] / MM, qp[1] / MM, -K_T * (qp[0] - rest * MM), hd / MM, float(np.abs(qv).max())))
            ncon.append(nac)
    a = np.array(traj)
    return {"model": "mjwarp", "variant": variant, "q": q, "gap": gap, "obj": obj, "force": force, "mode": "traverse",
            "traj": np.round(a, 4).tolist(), "trapped": bool(a[-1, 2] < x1 - 5.0), "housing_max_mm": float(a[:, 5].max()),
            "fx_max_N": float(np.abs(a[:, 4]).max()), "z_min_mm": float(a[:, 3].min() - z),
            "ncon_changes": int(np.sum(np.diff(ncon) != 0)), "vmax": float(a[:, 6].max())}  # fmt: skip


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("logs/stay_in_touch/mjw_joint_press.json"))
    ap.add_argument("--traverse", action="store_true")
    ap.add_argument("--variants", nargs="+", default=list(J.DESIGNS))
    ap.add_argument("--housing_stiff", action="store_true", help="traverse with a stiffer contact on the housing only")
    args = ap.parse_args()
    wp.init()
    if args.housing_stiff:
        rows = []
        for variant, q, obj, force, hous in itertools.product(args.variants, (0, 30, 60),
                                                              ("sphere", "cylinder", "cube_edge"), (1.0, 5.0),
                                                              ("soft", "d0.999", "d0.9999", "d0.9999_tc2dt")):
            h = {"soft": None, "d0.999": (0.012, 0.999, 0.999), "d0.9999": (0.012, 0.9999, 0.9999),
                 "d0.9999_tc2dt": (2 / 240, 0.9999, 0.9999)}[hous]
            r = run_traverse(variant, q, obj, force, housing=h)
            r["housing_contact"] = hous
            rows.append(r)
            print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k != "traj"}),
                  flush=True)
        (args.out if args.out.name != "mjw_joint_press.json" else Path("logs/stay_in_touch/mjw_joint_traverse_housing.json")).write_text(json.dumps(rows))
        return 0
    if args.traverse:
        rows = []
        for variant, q, obj, force in itertools.product(args.variants, (0, 30, 60),
                                                        ("sphere", "cylinder", "cube_edge"), (1.0, 5.0)):
            r = run_traverse(variant, q, obj, force)
            rows.append(r)
            print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k != "traj"}),
                  flush=True)
        (args.out if args.out.name != "mjw_joint_press.json" else Path("logs/stay_in_touch/mjw_joint_traverse.json")).write_text(json.dumps(rows))
        return 0
    rows = []
    for variant, q, obj, pname, force in itertools.product(args.variants, (0, 30, 60),
                                                           ("sphere", "cylinder", "cube_edge"),
                                                           ("face-6", "face-2", "end", "quarter", "middle"), (1.0, 5.0)):
        r = run(variant, q, obj, pname, force)
        rows.append(r)
        print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
    args.out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
