"""Stay in Touch: press an object onto the joint region of a flexed finger, discrete pads vs a continuous pad, under
Drake point contact, Drake hydroelastic contact and a Drake FEM pad (the reference). Geometry: joint_geometry.py.

The object rides two prismatic joints in the world: z (pushed down by a constant force F, damping D_N) and x (held at
the placement by a stiff spring K_T, whose force is the tangential contact force); no rotation, no friction, no
gravity. It starts touching the pad surface (true depth 0) above placement x. After SETTLE_S:
- sink: how far it moved down (mm);
- angle: the contact force's direction from vertical (deg), atan2(tangential, vertical) (positive: pushed towards +x);
- housing: the force on the rigid pin housing (N; contact with the joint structure);
- lost: moved more than 5 mm sideways or sank more than 8 mm.

Model details (decided from Drake's source and docs, Stay in Touch section 9):
- point: every piece a Convex (extruded quadrilateral), stiffness two_pad_drake.POINT_STIFFNESS; the bridge as
  N_BRIDGE pieces;
- hydro: the pads as compliant tetrahedral meshes (one per pad body: two for discrete, one bent slab for continuous),
  hydroelastic modulus as contact_press.py; the housing and the object rigid;
- fem: the same tetrahedral meshes as deformable bodies (LUMO-like silicone, nu NU_FEM, linear corotated), each
  pad's mounting layer fixed by a wall boundary condition (Drake fixes vertices with n . (p - Q) < 0: the wall normal
  points out of the mounting layer); the bridge hangs free. Deformable-rigid contact adds Drake's fixed pressure
  gradient C = 1e8 Pa/m (deformable_driver.cc), the same for both variants.

    uv run python joint_press.py --models point hydro fem --workers 4
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import joint_geometry as J
import two_pad_drake as T

MM = 1e-3
SETTLE_S = 0.8
TIME_STEP = 1.0e-3
K_T = 1.0e4
D_N, D_T = 20.0, 40.0
MASS = 0.03
FEM_RES_MM = 1.5  # two cells through the 3 mm pad
FEM_TIME_STEP = 2.0e-3  # two_pad_fem.py: within 4 % of 1 ms
# rigid parts (housings, bar, object): point stiffness, and SAP's near-rigid threshold (Drake default 1.0 caps the
# effective stiffness by dt: 0.20 mm at 5 N whatever the stiffness; 0 lets the stiffness act, 10 um at 1e6)
RIGID_K = float(os.environ.get("JOINT_RIGID_K", "1e6"))
NEAR_RIGID = float(os.environ.get("JOINT_NEAR_RIGID", "1.0"))
NU_FEM = 0.45  # linear tetrahedra lock near incompressibility; 0.45 (see the validation in the report)
MATERIALS = {"silicone": (2.94e5, NU_FEM), "tpu": (26.0e6, NU_FEM)}  # E (Pa), nu: LUMO-like silicone; printed TPU 95A  # the prototype's face-end separation at q (mm; section 3)


def _convex_obj(quad_mm):
    """An extruded quadrilateral (x-z) over the width as OBJ text (metres)."""
    v = []
    for y in (-J.W / 2, J.W / 2):
        for p in quad_mm:
            v.append((p[0] * MM, y * MM, p[1] * MM))
    faces = [(1, 2, 3, 4), (5, 8, 7, 6), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 8, 4), (4, 8, 5, 1)]
    return "".join(f"v {a:.9f} {b:.9f} {c:.9f}\n" for a, b, c in v) + "".join(
        "f " + " ".join(map(str, f)) + "\n" for f in faces)


RIGID = {"housing", "housing_a", "housing_b", "bar_ab"}  # the rigid joint structure
PAD_T_MM = 4.0  # the prototype's pads
TRAVERSE_SPEED = 0.02  # m/s
TRAVERSE_SPAN = 14.0  # mm beyond each face end


def run(task) -> dict:
    model, variant, q, obj, pname, force, mat = task[:7]
    traverse = len(task) > 7 and task[7] == "traverse"
    if traverse:
        pname = "face-6"
    from pydrake.common import MemoryFile
    from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial, AddRigidHydroelasticProperties,
                                  Box, Convex, Cylinder, GeometryInstance, InMemoryMesh, Mesh, ProximityProperties,
                                  Sphere)
    from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
    from pydrake.multibody.fem import DeformableBodyConfig, MaterialModel
    from pydrake.multibody.plant import (AddMultibodyPlantSceneGraph, ContactModel, CoulombFriction,
                                         DiscreteContactApproximation)
    from pydrake.multibody.tree import PrismaticJoint, PrismaticSpring, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    import two_pad_fem as F

    t0 = time.time()
    S = J.section(variant, q)
    gap = S.gap
    x = S.placements()[pname]
    z = S.touching_z(obj, x)
    b = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(b, FEM_TIME_STEP if model == "fem" else TIME_STEP)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    plant.set_sap_near_rigid_threshold(NEAR_RIGID)
    plant.set_contact_model(ContactModel.kHydroelasticWithFallback if model in ("hydro", "fem") else ContactModel.kPoint)
    nofric = CoulombFriction(0.0, 0.0)

    def rigid_props(stiff=RIGID_K):
        pr = ProximityProperties()
        if model in ("hydro", "fem"):
            AddRigidHydroelasticProperties(resolution_hint=0.5 * MM, properties=pr)
        AddContactMaterial(point_stiffness=stiff, friction=nofric, properties=pr)
        return pr

    W = plant.world_body()
    if model == "point":
        for name, quad, _, _ in S.pieces():
            pr = ProximityProperties()
            AddContactMaterial(point_stiffness=T.POINT_STIFFNESS, friction=nofric, properties=pr)
            plant.RegisterCollisionGeometry(W, RigidTransform(), Convex(InMemoryMesh(
                mesh_file=MemoryFile(_convex_obj(quad), ".obj", name))), name, pr)
    elif model == "hydro":
        for bn in S.bodies():
            pr = ProximityProperties()
            AddCompliantHydroelasticProperties(resolution_hint=1.0 * MM, properties=pr,
                                               hydroelastic_modulus=T.MODULUS_PA / T.PAD_REFERENCE_M * PAD_T_MM * MM / 2)
            AddContactMaterial(friction=nofric, properties=pr)
            plant.RegisterCollisionGeometry(W, RigidTransform(), Mesh(InMemoryMesh(
                mesh_file=MemoryFile(S.tet_mesh(bn, 1.0), ".vtk", bn))), bn, pr)
    else:
        cfg = DeformableBodyConfig()
        cfg.set_youngs_modulus(MATERIALS[mat][0])
        cfg.set_poissons_ratio(MATERIALS[mat][1])
        cfg.set_mass_density(F.DENSITY)
        cfg.set_stiffness_damping_coefficient(F.BETA_S)
        cfg.set_mass_damping_coefficient(0.0)
        cfg.set_material_model(MaterialModel.kLinearCorotated)
        dm = plant.mutable_deformable_model()
        for bn in S.bodies():
            gi = GeometryInstance(RigidTransform(), Mesh(InMemoryMesh(
                mesh_file=MemoryFile(S.tet_mesh(bn, FEM_RES_MM), ".vtk", bn))), bn)
            pp = ProximityProperties()
            AddContactMaterial(friction=nofric, properties=pp)
            gi.set_proximity_properties(pp)
            bid = dm.RegisterDeformableBody(gi, cfg, FEM_RES_MM * MM)
            for Q, n_in in S.mount_planes(bn):
                dm.SetWallBoundaryCondition(bid, Q, -n_in)  # fixed: deeper than Q along the inward normal
    for name, c, r in S.circles:
        plant.RegisterCollisionGeometry(W, RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2), [c[0] * MM, 0, c[1] * MM]),
                                        Cylinder(r * MM, J.W * MM), name, rigid_props())
    for name, c, h, a in S.boxes:
        plant.RegisterCollisionGeometry(W, RigidTransform(RotationMatrix.MakeYRotation(-a), [c[0] * MM, 0, c[1] * MM]),
                                        Box(2 * h[0] * MM, J.W * MM, 2 * h[1] * MM), name, rigid_props())

    tiny = SpatialInertia(1e-3, np.zeros(3), UnitInertia.SolidSphere(0.005))
    carriage = plant.AddRigidBody("carriage", tiny)
    body = plant.AddRigidBody("obj", SpatialInertia(MASS, np.zeros(3), UnitInertia.SolidSphere(0.01)))
    jt = plant.AddJoint(PrismaticJoint("t", W.body_frame(), carriage.body_frame(), [1, 0, 0], damping=D_T))
    jn = plant.AddJoint(PrismaticJoint("n", carriage.body_frame(), body.body_frame(), [0, 0, 1], damping=D_N))
    if traverse:  # the spring's rest point moves: SAP's implicit PD on x (desired state), the push on z without gains
        from pydrake.multibody.tree import PdControllerGains
        plant.AddJointActuator("slide", jt).set_controller_gains(PdControllerGains(p=K_T, d=D_T))
    else:
        plant.AddForceElement(PrismaticSpring(jt, x * MM, K_T))
    plant.AddJointActuator("push", jn)
    if obj == "sphere":
        shape, Xg = Sphere(J.OBJECTS[obj] * MM), RigidTransform()
    elif obj == "cylinder":
        shape, Xg = Cylinder(J.OBJECTS[obj] * MM, 0.04), RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2))
    else:
        s = J.OBJECTS[obj] * MM
        shape, Xg = Box(s, s, s), RigidTransform(RollPitchYaw(0.0, math.pi / 4, 0.0), [0, 0, 0])
    plant.RegisterCollisionGeometry(body, Xg, shape, "obj", rigid_props())
    plant.Finalize()
    plant.mutable_gravity_field().set_gravity_vector(np.zeros(3))
    d = b.Build()
    sim = Simulator(d)
    ctx = sim.get_mutable_context()
    pctx = plant.GetMyMutableContextFromRoot(ctx)
    jt.set_translation(pctx, x * MM)
    jn.set_translation(pctx, z * MM)
    if traverse:
        plant.get_actuation_input_port().FixValue(pctx, [0.0, -force])
    else:
        plant.get_actuation_input_port().FixValue(pctx, [-force])
    if traverse:
        return _traverse(sim, plant, pctx, jt, jn, sg, x, z, force, gap, q, obj, variant, model, mat, t0)
    out = {"model": model, "variant": variant, "q": q, "gap": gap, "obj": obj, "placement": pname, "x": x,
           "force": force, "mat": mat}
    try:
        sim.AdvanceTo(SETTLE_S)
        qt, qn = jt.get_translation(pctx) - x * MM, jn.get_translation(pctx) - z * MM
        f_t = -K_T * qt
        housing = 0.0
        try:
            cr = plant.get_contact_results_output_port().Eval(pctx)
            hid = None
            insp = sg.model_inspector()
            for i in range(cr.num_point_pair_contacts()):
                info = cr.point_pair_contact_info(i)
                pp_ = info.point_pair()
                names = {insp.GetName(pp_.id_A), insp.GetName(pp_.id_B)}
                if names & RIGID:
                    housing += float(np.linalg.norm(info.contact_force()))
            for i in range(cr.num_hydroelastic_contacts()):
                info = cr.hydroelastic_contact_info(i)
                cs = info.contact_surface()
                names = {insp.GetName(cs.id_M()), insp.GetName(cs.id_N())}
                if names & RIGID:
                    housing += float(np.linalg.norm(info.F_Ac_W().translational()))
        except Exception as e:  # noqa: BLE001
            out["contact_results_error"] = str(e)[:120]
        out.update({"sink_mm": float(-qn / MM), "slide_mm": float(qt / MM),
                    "angle_deg": float(math.degrees(math.atan2(-f_t, force))), "housing_N": housing,
                    "v_end": float(np.abs(plant.GetVelocities(pctx)).max()),
                    "lost": bool(abs(qt) > 5 * MM or -qn > 8 * MM)})
    except Exception as e:  # noqa: BLE001
        out["error"] = str(e)[:200]
    out["sec"] = time.time() - t0
    return out


def _traverse(sim, plant, pctx, jt, jn, sg, x0, z0, force, gap, q, obj, variant, model, mat, t0):
    """Move the spring's rest point from x0 across the joint to the mirror placement at TRAVERSE_SPEED (after a 0.3 s
    settle) and record x, z, the tangential force and the housing contact every 5 ms."""
    import joint_geometry as J
    from pydrake.multibody.tree import PrismaticSpring  # noqa: F401
    pl = J.section(variant, q).placements()
    x1 = 2 * pl["middle"] - x0  # as far past the middle of the gap as the start is before it
    t_move = (x1 - x0) * MM / TRAVERSE_SPEED
    des = plant.get_desired_state_input_port(plant.GetModelInstanceByName("DefaultModelInstance"))
    insp = sg.model_inspector()
    traj = []
    out = {"model": model, "variant": variant, "q": q, "gap": gap, "obj": obj, "force": force, "mat": mat,
           "mode": "traverse"}
    try:
        t, dt_log = 0.0, 0.005
        while t < 0.3 + t_move + 0.3:
            t = min(t + dt_log, 0.3 + t_move + 0.3)
            rest = x0 + (x1 - x0) * min(max(t - 0.3, 0.0) / t_move, 1.0)
            moving = 0.3 < t < 0.3 + t_move
            des.FixValue(pctx, [rest * MM, 0.0, TRAVERSE_SPEED if moving else 0.0, 0.0])
            sim.AdvanceTo(t)
            xq, zq = jt.get_translation(pctx), jn.get_translation(pctx)
            housing = 0.0
            cr = plant.get_contact_results_output_port().Eval(pctx)
            for i in range(cr.num_point_pair_contacts()):
                info = cr.point_pair_contact_info(i)
                if {insp.GetName(info.point_pair().id_A), insp.GetName(info.point_pair().id_B)} & RIGID:
                    housing += float(np.linalg.norm(info.contact_force()))
            for i in range(cr.num_hydroelastic_contacts()):
                info = cr.hydroelastic_contact_info(i)
                cs = info.contact_surface()
                if {insp.GetName(cs.id_M()), insp.GetName(cs.id_N())} & RIGID:
                    housing += float(np.linalg.norm(info.F_Ac_W().translational()))
            traj.append((t, rest, xq / MM, zq / MM, -K_T * (xq - rest * MM), housing))
        a = np.array(traj)
        out.update({"traj": np.round(a, 4).tolist(), "trapped": bool(a[-1, 2] < x1 - 5.0),
                    "housing_max_N": float(a[:, 5].max()), "fx_max_N": float(np.abs(a[:, 4]).max()),
                    "z_min_mm": float(a[:, 3].min() - z0)})
    except Exception as e:  # noqa: BLE001
        out["error"] = str(e)[:200]
    out["sec"] = time.time() - t0
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="+", default=["point", "hydro", "fem"])
    ap.add_argument("--variants", nargs="+", default=list(J.DESIGNS))
    ap.add_argument("--qs", type=int, nargs="+", default=[0, 30, 60])
    ap.add_argument("--objects", nargs="+", default=["sphere", "cylinder", "cube_edge"])
    ap.add_argument("--placements", nargs="+", default=["face-6", "face-2", "end", "quarter", "middle"])
    ap.add_argument("--forces", type=float, nargs="+", default=[1.0, 5.0])
    ap.add_argument("--mats", nargs="+", default=["silicone", "tpu"], help="FEM pad material (rigid models: 'na')")
    ap.add_argument("--traverse", action="store_true", help="the moving-spring traverse instead of the press map")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", type=Path, default=Path("logs/joint_press.json"))
    args = ap.parse_args()
    tasks = [(m, v, q, o, p, f, mat if m == "fem" else "na")
             for m, v, q, o, p, f, mat in itertools.product(args.models, args.variants, args.qs, args.objects,
                                                            args.placements, args.forces, args.mats)]
    if args.traverse:
        tasks = sorted({t[:4] + ("face-6",) + t[5:] + ("traverse",) for t in tasks}, key=lambda t: (t[0] == "fem", t))
    else:
        tasks = sorted(set(tasks), key=lambda t: (t[0] == "fem", t))  # the cheap models first
    rows = []
    done = set()
    if args.out.exists():
        rows = json.loads(args.out.read_text())
        done = {(r["model"], r["variant"], r["q"], r["obj"], r.get("placement", "face-6"), r["force"], r.get("mat", "na"))
                + (("traverse",) if r.get("mode") == "traverse" else ()) for r in rows}
    tasks = [t for t in tasks if t not in done]
    with Pool(args.workers) as pool:
        for r in pool.imap_unordered(run, tasks):
            rows.append(r)
            print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}), flush=True)
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
