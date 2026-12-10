# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: the joint press (sim/drake/joint_press.py) in Newton with the MuJoCo-Warp solver and Newton's own
collision pipeline (``use_mujoco_contacts=False``), where a pad body can be one non-convex triangle mesh: the
continuous pad without seams (MuJoCo's own collision takes convex pieces only; mjw_joint_press.py).

Representations (``--rep``):
- ``mesh``: Newton's mesh contacts (triangle BVH against the object's primitive), the training contact stiffness
  (ke, kd from contact_model: solref 12 ms, damping ratio 1);
- ``hydro``: Newton's SDF hydroelastic contacts (both shapes with SDFs), kh KH (Pa/m, about the pad's E over its
  half-thickness).

Pad bodies: discrete = two slab meshes, continuous = one bent slab (joint_geometry.slab_surface). The housing is a
rigid cylinder. The object rides x (a PD spring of K_T at the placement) and z (pushed down by F). Frictionless.

    uv run python scripts/stay_in_touch/newton_joint_press.py --rep mesh
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
import warp as wp

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "drake"))
import joint_geometry as J  # noqa: E402

MM = 1e-3
K_T, D_N, D_T, MASS = 1.0e4, 20.0, 40.0, 0.03
TC = 0.012
KD = 2.0 / TC
KE = (KD / 2.0) ** 2
KH = 2.0e8
DT, SUBSTEPS = 1 / 120, 2


def build(variant, q, obj, x, z, rep):
    import newton
    from newton.solvers import SolverMuJoCo

    b = newton.ModelBuilder()
    SolverMuJoCo.register_custom_attributes(b)
    hydro = rep == "hydro"
    cfg = newton.ModelBuilder.ShapeConfig(ke=KE, kd=KD, mu=0.0, margin=0.0, gap=0.0005, is_hydroelastic=hydro, kh=KH,
                                          density=1000.0)
    S = J.section(variant, q)
    for bn in S.bodies():
        v, f = S.slab_surface(bn)
        tm = trimesh.Trimesh(v * MM, f, process=True)
        trimesh.repair.fix_normals(tm)
        mesh = newton.Mesh(np.asarray(tm.vertices, np.float32), np.asarray(tm.faces, np.int32).ravel())
        if hydro:
            mesh.build_sdf(max_resolution=64, narrow_band_range=(-0.004, 0.004), margin=0.002)
        b.add_shape_mesh(-1, mesh=mesh, cfg=cfg, label=bn)
    rot_y = wp.quat_from_axis_angle(wp.vec3(1.0, 0.0, 0.0), math.pi / 2)  # cylinder axis z -> y
    pcfg = cfg.copy()  # primitives: an SDF from the shape for hydroelastic contact
    if hydro:
        pcfg.sdf_max_resolution = 64
    for name, c, r in S.circles:
        b.add_shape_cylinder(-1, xform=wp.transform(wp.vec3(c[0] * MM, 0.0, c[1] * MM), rot_y), radius=r * MM,
                             half_height=J.W / 2 * MM, cfg=pcfg, label=name)
    for name, c, h, a in S.boxes:
        b.add_shape_box(-1, xform=wp.transform(wp.vec3(c[0] * MM, 0.0, c[1] * MM),
                                               wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), -a)),
                        hx=h[0] * MM, hy=J.W / 2 * MM, hz=h[1] * MM, cfg=pcfg, label=name)
    carriage = b.add_link(mass=1e-3, inertia=wp.mat33(np.eye(3) * 1e-8), label="carriage")
    body = b.add_link(mass=MASS, inertia=wp.mat33(np.eye(3) * 1e-6), lock_inertia=True, label="obj")
    jx = b.add_joint_prismatic(-1, carriage, axis=(1.0, 0.0, 0.0), target_pos=x * MM, target_ke=K_T, target_kd=D_T)
    jz = b.add_joint_prismatic(carriage, body, axis=(0.0, 0.0, 1.0), damping=D_N)
    b.add_articulation([jx, jz])
    ocfg = pcfg.copy()
    ocfg.density = 0.0
    if obj == "sphere":
        b.add_shape_sphere(body, radius=J.OBJECTS[obj] * MM, cfg=ocfg, label="obj")
    elif obj == "cylinder":
        b.add_shape_cylinder(body, xform=wp.transform(wp.vec3(0.0), rot_y), radius=J.OBJECTS[obj] * MM,
                             half_height=0.02, cfg=ocfg, label="obj")
    else:
        s = J.OBJECTS[obj] * MM / 2
        b.add_shape_box(body, xform=wp.transform(wp.vec3(0.0), wp.quat_from_axis_angle(wp.vec3(0.0, 1.0, 0.0), math.pi / 4)),
                        hx=s, hy=s, hz=s, cfg=ocfg, label="obj")
    b.gravity = 0.0
    m = b.finalize()
    m.joint_q.assign(np.array([x * MM, z * MM], np.float32))
    return m


def run(variant, q, obj, pname, force, rep, t_end=0.8):
    import newton
    from newton.solvers import SolverMuJoCo

    S = J.section(variant, q)
    gap = S.gap
    x = S.placements()[pname]
    z = S.touching_z(obj, x)
    m = build(variant, q, obj, x, z, rep)
    kw = {}
    if rep == "hydro":
        from newton.geometry import HydroelasticSDF
        kw["sdf_hydroelastic_config"] = HydroelasticSDF.Config()
    pipe = newton.CollisionPipeline(m, reduce_contacts=True, rigid_contact_max=4096, **kw)
    solver = SolverMuJoCo(m, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic",
                          impratio=1000.0, iterations=100, ls_iterations=50, njmax=1024, nconmax=1024)
    s0, s1, ctrl = m.state(), m.state(), m.control()
    newton.eval_fk(m, m.joint_q, m.joint_qd, s0)
    contacts = pipe.contacts()
    jf = np.zeros(2, np.float32)
    jf[1] = -force
    ctrl.joint_f.assign(jf)
    sub = DT / SUBSTEPS
    ncon_tail = []
    for i in range(int(t_end / sub)):
        pipe.collide(s0, contacts)
        s0.clear_forces()
        solver.step(s0, s1, ctrl, contacts, sub)
        s0, s1 = s1, s0
        if i * sub > t_end - 0.2:
            ncon_tail.append(int(contacts.rigid_contact_count.numpy()[0]))
    solver.update_contacts(contacts, s0) if hasattr(solver, "update_contacts") else None
    qj = s0.joint_q.numpy() if hasattr(s0, "joint_q") and s0.joint_q is not None else None
    if qj is None or not np.isfinite(qj).all():
        newton.eval_ik(m, s0, m.joint_q, m.joint_qd)
        qj = m.joint_q.numpy()
    if not np.isfinite(qj).all():
        return {"model": f"newton_{rep}", "variant": variant, "q": q, "obj": obj, "placement": pname, "force": force,
                "error": "non-finite"}
    qt, qn = qj[0] - x * MM, qj[1] - z * MM
    housing_mm = S.rigid_overlap(obj, np.array([qj[0] / MM, qj[1] / MM]))
    return {"model": f"newton_{rep}", "variant": variant, "q": q, "gap": gap, "obj": obj, "placement": pname, "x": x,
            "force": force, "sink_mm": float(-qn / MM), "slide_mm": float(qt / MM),
            "angle_deg": float(math.degrees(math.atan2(K_T * qt, force))), "housing_overlap_mm": housing_mm,
            "lost": bool(abs(qt) > 5 * MM or -qn > 8 * MM), "ncon": float(np.mean(ncon_tail))}  # fmt: skip


def run_traverse(variant, q, obj, force, rep, speed=0.02):
    """As mjw_joint_press.run_traverse: the x target moves from the face-6 placement to its mirror."""
    import newton
    from newton.solvers import SolverMuJoCo

    S = J.section(variant, q)
    gap = S.gap
    pl = S.placements()
    x0 = pl["face-6"]
    x1 = 2 * pl["middle"] - x0
    z = S.touching_z(obj, x0)
    m = build(variant, q, obj, x0, z, rep)
    kw = {}
    if rep == "hydro":
        from newton.geometry import HydroelasticSDF
        kw["sdf_hydroelastic_config"] = HydroelasticSDF.Config()
    pipe = newton.CollisionPipeline(m, reduce_contacts=True, rigid_contact_max=4096, **kw)
    solver = SolverMuJoCo(m, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic",
                          impratio=1000.0, iterations=100, ls_iterations=50, njmax=1024, nconmax=1024)
    s0, s1, ctrl = m.state(), m.state(), m.control()
    newton.eval_fk(m, m.joint_q, m.joint_qd, s0)
    contacts = pipe.contacts()
    jf = np.zeros(2, np.float32)
    jf[1] = -force
    ctrl.joint_f.assign(jf)
    sub = DT / SUBSTEPS
    t_move = (x1 - x0) * MM / speed
    t_end = 0.3 + t_move + 0.3
    traj, ncon = [], []
    tgt = np.zeros(2, np.float32)
    every = max(1, int(round(0.005 / sub)))
    for i in range(int(t_end / sub)):
        t = (i + 1) * sub
        rest = x0 + (x1 - x0) * min(max(t - 0.3, 0.0) / t_move, 1.0)
        tgt[0] = rest * MM
        ctrl.joint_target_q.assign(tgt)
        pipe.collide(s0, contacts)
        s0.clear_forces()
        solver.step(s0, s1, ctrl, contacts, sub)
        s0, s1 = s1, s0
        if i % every == 0:
            newton.eval_ik(m, s0, m.joint_q, m.joint_qd)
            qj = m.joint_q.numpy()
            if not np.isfinite(qj).all():
                return {"model": f"newton_{rep}", "variant": variant, "q": q, "obj": obj, "force": force,
                        "error": "non-finite"}
            hd = S.rigid_overlap(obj, np.array([qj[0] / MM, qj[1] / MM]))
            traj.append((t, rest, qj[0] / MM, qj[1] / MM, -K_T * (qj[0] - rest * MM), hd))
            ncon.append(int(contacts.rigid_contact_count.numpy()[0]))
    a = np.array(traj)
    return {"model": f"newton_{rep}", "variant": variant, "q": q, "gap": gap, "obj": obj, "force": force,
            "mode": "traverse", "traj": np.round(a, 4).tolist(), "trapped": bool(a[-1, 2] < x1 - 5.0),
            "housing_max_mm": float(a[:, 5].max()), "fx_max_N": float(np.abs(a[:, 4]).max()),
            "z_min_mm": float(a[:, 3].min() - z), "ncon_changes": int(np.sum(np.diff(ncon) != 0))}  # fmt: skip


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rep", default="mesh", choices=["mesh", "hydro"])
    ap.add_argument("--qs", type=int, nargs="+", default=[0, 30, 60])
    ap.add_argument("--objects", nargs="+", default=["sphere", "cylinder", "cube_edge"])
    ap.add_argument("--placements", nargs="+", default=["face-6", "face-2", "end", "quarter", "middle"])
    ap.add_argument("--forces", type=float, nargs="+", default=[1.0, 5.0])
    ap.add_argument("--variants", nargs="+", default=list(J.DESIGNS))
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--traverse", action="store_true")
    args = ap.parse_args()
    wp.init()
    if args.traverse:
        rows = []
        for variant, q, obj, force in itertools.product(args.variants, args.qs, args.objects, args.forces):
            try:
                r = run_traverse(variant, q, obj, force, args.rep)
            except Exception as e:  # noqa: BLE001
                r = {"model": f"newton_{args.rep}", "variant": variant, "q": q, "obj": obj, "force": force,
                     "error": str(e)[:200]}
            rows.append(r)
            print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k != "traj"}),
                  flush=True)
            (args.out or Path(f"logs/stay_in_touch/newton_joint_traverse_{args.rep}.json")).write_text(json.dumps(rows))
        return 0
    out = args.out or Path(f"logs/stay_in_touch/newton_joint_press_{args.rep}.json")
    rows = []
    for variant, q, obj, pname, force in itertools.product(args.variants, args.qs, args.objects, args.placements,
                                                           args.forces):
        try:
            r = run(variant, q, obj, pname, force, args.rep)
        except Exception as e:  # noqa: BLE001
            r = {"model": f"newton_{args.rep}", "variant": variant, "q": q, "obj": obj, "placement": pname,
                 "force": force, "error": str(e)[:200]}
        rows.append(r)
        print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
        out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
