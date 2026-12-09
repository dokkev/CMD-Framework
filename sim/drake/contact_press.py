"""Press an object into a pad at a fixed force, where the contact moves from the pad's face over its edge, under three
contact models: point, hydroelastic and an FEM pad (the reference, LUMO-like silicone as two_pad_fem.py) (experimental;
docs/experimental/contact_penetration.md).

The pad, the objects and the placements are contact_edge_map.py's (the object starts touching, true depth 0). The
object rides two prismatic joints: along the true normal n (pushed into the pad by a constant force F, light damping)
and along the tangent t (held by a stiff spring, whose force is the tangential contact force); no rotation. No
friction, so any tangential force comes from the contact's direction. After SETTLE_S, per placement and model:
- sink: how far the object moved into the pad along n (mm): the penetration a rigid model shows for F, the indentation
  of the FEM pad;
- angle: the contact force's direction from n (deg), atan2(tangential, normal);
- lost: the object was pushed off (it moved more than 5 mm along t, or sank more than the pad's thickness).

    uv run python contact_press.py [--objects sphere cylinder cube] [--models point hydro fem] [--workers 4]
"""
from __future__ import annotations

import argparse
import json
import math
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import contact_edge_map as M
import two_pad_drake as T

MM = 1e-3
FORCE_N = 1.0
SETTLE_S = 1.0
TIME_STEP = 1.0e-3
K_T = 1.0e4  # N/m: the tangential spring
D_N = 20.0  # N s/m: damping along n (about critical on the point pad)
D_T = 40.0  # N s/m: damping along t (about critical on the spring)
MASS = 0.03
FEM_RES_MM = 1.0


def placement_set(obj: str):
    full = M.placements(obj, 0.0)
    if obj == "cube":
        return [p for p in full if round(p[0]) % 15 == 0]
    keep = []
    for p in full:
        s = p[0]
        if s < 0 and round(-s * 2) in (20, 10, 6, 2, 1):  # face: 10, 5, 3, 1, 0.5 mm from the edge
            keep.append(p)
        elif 0 < s <= 2.0 and round(s * 45) % 15 == 0:  # corner: every 15 deg
            keep.append(p)
        elif s > 2.0:
            keep.append(p)
    return keep


def run(task) -> dict:
    obj, model, (s, (x, z, rot), n2, _) = task
    from pydrake.common import MemoryFile
    from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial, AddRigidHydroelasticProperties,
                                  Box, Cylinder, GeometryInstance, InMemoryMesh, Mesh, ProximityProperties, Sphere)
    from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
    from pydrake.multibody.fem import DeformableBodyConfig, MaterialModel
    from pydrake.multibody.plant import (AddMultibodyPlantSceneGraph, ContactModel, CoulombFriction,
                                         DiscreteContactApproximation)
    from pydrake.multibody.tree import PrismaticJoint, PrismaticSpring, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    import two_pad_fem as F

    t0 = time.time()
    n = np.array([n2[0], 0.0, n2[1]])
    tv = np.array([n2[1], 0.0, -n2[0]])
    b = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(b, TIME_STEP)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    plant.set_contact_model(ContactModel.kHydroelasticWithFallback if model == "hydro" else ContactModel.kPoint)
    nofric = CoulombFriction(0.0, 0.0)

    def props(pad: bool):
        pr = ProximityProperties()
        if model == "hydro" and pad:
            AddCompliantHydroelasticProperties(resolution_hint=2 * MM, properties=pr,
                                               hydroelastic_modulus=T.MODULUS_PA / T.PAD_REFERENCE_M * M.PAD[2] * MM / 2)
            AddContactMaterial(friction=nofric, properties=pr)
        elif model in ("hydro", "fem") and not pad:
            AddRigidHydroelasticProperties(resolution_hint=0.5 * MM, properties=pr)
            AddContactMaterial(friction=nofric, properties=pr)
        else:
            AddContactMaterial(point_stiffness=T.POINT_STIFFNESS if pad else 1e8, friction=nofric, properties=pr)
        return pr

    pad_size = [v * MM for v in M.PAD]
    if model == "fem":
        cfg = DeformableBodyConfig()
        cfg.set_youngs_modulus(F.YOUNG_PA)
        cfg.set_poissons_ratio(F.POISSON)
        cfg.set_mass_density(F.DENSITY)
        cfg.set_stiffness_damping_coefficient(F.BETA_S)
        cfg.set_mass_damping_coefficient(0.0)
        cfg.set_material_model(MaterialModel.kLinearCorotated)
        vtk = F.box_tet_vtk(pad_size, FEM_RES_MM * MM)
        gi = GeometryInstance(RigidTransform([0, 0, -pad_size[2] / 2]),
                              Mesh(InMemoryMesh(mesh_file=MemoryFile(vtk, ".vtk", "pad"))), "pad")
        pp = ProximityProperties()
        AddContactMaterial(friction=nofric, properties=pp)
        gi.set_proximity_properties(pp)
        dm = plant.mutable_deformable_model()
        bid = dm.RegisterDeformableBody(gi, cfg, FEM_RES_MM * MM)
        dm.SetWallBoundaryCondition(bid, np.array([0.0, 0.0, -pad_size[2] - 5e-5]), np.array([0.0, 0.0, -1.0]))
    else:
        plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform([0, 0, -pad_size[2] / 2]), Box(*pad_size),
                                        "pad", props(True))

    tiny = SpatialInertia(1e-3, np.zeros(3), UnitInertia.SolidSphere(0.005))
    carriage = plant.AddRigidBody("carriage", tiny)
    body = plant.AddRigidBody("obj", SpatialInertia(MASS, np.zeros(3), UnitInertia.SolidSphere(0.01)))
    X0 = RigidTransform(RollPitchYaw(0.0, math.radians(rot), 0.0), [x * MM, 0.0, z * MM])
    p0 = np.array([x, 0.0, z]) * MM
    jt = plant.AddJoint(PrismaticJoint("t", plant.world_frame(), carriage.body_frame(), tv, damping=D_T))
    jn = plant.AddJoint(PrismaticJoint("n", carriage.body_frame(), body.body_frame(), n, damping=D_N))
    plant.AddForceElement(PrismaticSpring(jt, float(p0 @ tv), K_T))  # rests at the placement
    plant.AddJointActuator("push", jn)
    if obj == "sphere":
        shape, Xg = Sphere(M.RADII["sphere"] * MM), RigidTransform()
    elif obj == "cylinder":
        shape, Xg = Cylinder(M.RADII["cylinder"] * MM, 0.06), RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2))
    else:
        shape, Xg = Box(*(M.CUBE * MM,) * 3), RigidTransform()
    plant.RegisterCollisionGeometry(body, RigidTransform(X0.rotation()).multiply(Xg), shape, "obj", props(False))
    # the joints carry only translation: the body frame sits at X0's position with the world's orientation, and the
    # geometry carries X0's rotation
    plant.Finalize()
    plant.mutable_gravity_field().set_gravity_vector(np.zeros(3))
    d = b.Build()
    sim = Simulator(d)
    ctx = sim.get_mutable_context()
    pctx = plant.GetMyMutableContextFromRoot(ctx)
    jt.set_translation(pctx, float(p0 @ tv))
    jn.set_translation(pctx, float(p0 @ n))
    plant.get_actuation_input_port().FixValue(pctx, [-FORCE_N])
    out = {"obj": obj, "model": model, "s": float(s), "n_true": list(n2)}
    try:
        sim.AdvanceTo(SETTLE_S)
        qt, qn = jt.get_translation(pctx) - p0 @ tv, jn.get_translation(pctx) - p0 @ n
        v = np.abs(plant.GetVelocities(pctx)).max()
        f_t = -K_T * qt  # the spring's force on the object along t = minus the contact's tangential force
        out.update({"sink_mm": float(-qn / MM), "slide_mm": float(qt / MM),
                    "angle_deg": float(math.degrees(math.atan2(-f_t, FORCE_N))), "v_end": float(v),
                    "lost": bool(abs(qt) > 5 * MM or -qn > M.PAD[2] * MM)})
    except Exception as e:  # noqa: BLE001
        out["error"] = str(e)[:200]
    out["sec"] = time.time() - t0
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--objects", nargs="+", default=["sphere", "cylinder", "cube"])
    ap.add_argument("--models", nargs="+", default=["point", "hydro", "fem"])
    ap.add_argument("--limit", type=int, default=0, help="first N placements per object (a quick check)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", type=Path, default=Path("logs/contact_press.json"))
    args = ap.parse_args()
    tasks = []
    for obj in args.objects:
        ps = placement_set(obj)
        if args.limit:
            ps = ps[:: max(1, len(ps) // args.limit)][: args.limit]
        tasks += [(obj, m, p) for m in args.models for p in ps]
    print(f"{len(tasks)} runs")
    with Pool(args.workers) as pool:
        rows = []
        for r in pool.imap_unordered(run, tasks):
            rows.append(r)
            print(f"{r['obj']:8s} {r['model']:5s} s {r['s']:6.2f}  "
                  + (f"sink {r['sink_mm']:6.3f} mm  angle {r['angle_deg']:6.1f} deg  slide {r['slide_mm']:6.3f}"
                     f"{'  LOST' if r['lost'] else ''}  v {r['v_end']:.1e}" if "sink_mm" in r else f"ERROR {r['error']}")
                  + f"  ({r['sec']:.0f} s)", flush=True)
    args.out.parent.mkdir(exist_ok=True)
    args.out.write_text(json.dumps(sorted(rows, key=lambda r: (r["obj"], r["model"], r["s"])), indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
