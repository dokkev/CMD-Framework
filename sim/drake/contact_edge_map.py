"""Where do the rigid contact models go wrong? A static map of the contact a pad reports against the true geometry,
as the contact point moves from the pad's face over its edge (experimental; docs/experimental/contact_penetration.md).

One pad: a box (30 x 20 x 3 mm, two_pad_drake.py's thickness on O), top face at z = 0, edge at x = 15 mm. An object
is placed at a fixed true penetration d into the pad and moved along the pad's surface: across the face, around the
edge (the contact normal turning from +z to +x) and down the side face. The objects are a sphere, a cylinder lying
along y (two_pad_drake.py's roller, line contact) and a flat face (a 20 mm cube turned by alpha, its face pressed by
the pad's corner: the dial case, where a pad edge presses a flat face).

The truth is analytic (the 2-D section): the depth d and the normal from the pad's closest feature to the object's
centre (sphere, cylinder) or the face's normal (cube). Measured, per placement and model:
- point: Drake's point-pair penetration (the pairs, their depth, their normal; the force k * depth along it);
- hydro: the contact surface of a compliant pad (two_pad_drake.py's modulus for a 3 mm pad) against the rigid object:
  its pressure-integrated force, the force's direction against the true normal, at two resolution hints.

    uv run python contact_edge_map.py [--out logs/contact_edge_map.json]
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

import two_pad_drake as T

MM = 1e-3
PAD = (30.0, 20.0, 3.0)  # mm: x length, y width, z thickness
EDGE = PAD[0] / 2
RADII = {"sphere": 10.0, "cylinder": 15.0}
CUBE = 20.0


def build(obj: str, model: str, hint_mm: float):
    from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial, AddRigidHydroelasticProperties,
                                  Box, Cylinder, ProximityProperties, Sphere)
    from pydrake.math import RigidTransform, RotationMatrix
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction
    from pydrake.multibody.tree import SpatialInertia, UnitInertia
    from pydrake.systems.framework import DiagramBuilder

    b = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(b, 0.0)

    def props(pad: bool):
        pr = ProximityProperties()
        if model == "hydro":
            if pad:
                AddCompliantHydroelasticProperties(resolution_hint=hint_mm * MM,
                                                   hydroelastic_modulus=T.MODULUS_PA / T.PAD_REFERENCE_M * PAD[2] * MM / 2,
                                                   properties=pr)
            else:
                AddRigidHydroelasticProperties(resolution_hint=0.5 * MM, properties=pr)
            AddContactMaterial(friction=CoulombFriction(1.0, 1.0), properties=pr)
        else:
            AddContactMaterial(point_stiffness=T.POINT_STIFFNESS if pad else 1e8, friction=CoulombFriction(1.0, 1.0),
                               properties=pr)
        return pr

    plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform([0, 0, -PAD[2] / 2 * MM]),
                                    Box(*(v * MM for v in PAD)), "pad", props(True))
    body = plant.AddRigidBody("obj", SpatialInertia(0.03, np.zeros(3), UnitInertia.SolidSphere(0.01)))
    if obj == "sphere":
        shape, X = Sphere(RADII["sphere"] * MM), RigidTransform()
    elif obj == "cylinder":
        shape, X = Cylinder(RADII["cylinder"] * MM, 0.06), RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2))
    else:
        shape, X = Box(CUBE * MM, CUBE * MM, CUBE * MM), RigidTransform()
    plant.RegisterCollisionGeometry(body, X, shape, "obj", props(False))
    plant.Finalize()
    d = b.Build()
    ctx = d.CreateDefaultContext()
    return d, plant, sg, body, ctx


def placements(obj: str, depth: float):
    """(label s in mm along the surface, pose of the object in the x-z plane, true normal, true depth)."""
    out = []
    if obj in RADII:
        r = RADII[obj] - depth
        for x in np.arange(5.0, EDGE + 1e-9, 0.5):  # on the face, up to the edge
            out.append((x - EDGE, (x, r, 0.0), (0.0, 1.0), depth))
        for phi in np.arange(5.0, 90.0 + 1e-9, 5.0):  # around the corner (x, z) = (EDGE, 0)
            p = math.radians(phi)
            n = (math.sin(p), math.cos(p))
            out.append((phi / 90.0 * 2.0, (EDGE + r * n[0], r * n[1], 0.0), n, depth))
        for z in np.arange(-0.5, -PAD[2] / 2 - 1e-9, -0.5):  # down the side face (to mid-thickness)
            out.append((2.0 - z, (EDGE + r, z, 0.0), (1.0, 0.0), depth))
    else:  # the cube's face, normal n = (sin a, cos a) out of the pad toward the cube, pressed by the corner by depth
        for a in np.arange(0.0, 90.0 + 1e-9, 5.0):
            p = math.radians(a)
            n = np.array([math.sin(p), math.cos(p)])
            c = np.array([EDGE, 0.0]) + n * (CUBE / 2 - depth)  # the cube's centre: corner at its face's middle
            out.append((a, (c[0], c[1], a), tuple(n), depth))  # pitch +a turns the face normal -z to (-sin a, -cos a): facing the pad
    return out


def measure(obj: str, model: str, hint_mm: float, depth: float) -> list[dict]:
    from pydrake.geometry import HydroelasticContactRepresentation
    from pydrake.math import RigidTransform, RollPitchYaw

    d, plant, sg, body, ctx = build(obj, model, hint_mm)
    pctx, sctx = plant.GetMyMutableContextFromRoot(ctx), sg.GetMyContextFromRoot(ctx)
    rows = []
    for s, (x, z, rot), n_true, dep in placements(obj, depth):
        # x-z plane: the pad's normal is +z, its edge at +x; pitch about y by rot degrees turns the cube's face
        X = RigidTransform(RollPitchYaw(0.0, math.radians(rot), 0.0), [x * MM, 0.0, z * MM])
        plant.SetFreeBodyPose(pctx, body, X)
        q = sg.get_query_output_port().Eval(sctx)
        nt = np.array([n_true[0], 0.0, n_true[1]])
        row = {"s": float(s), "n_true": n_true, "depth_true_mm": dep}
        if model == "point":
            pairs = q.ComputePointPairPenetration()
            f = np.zeros(3)
            ds, angs = [], []
            for pp in pairs:
                n = np.asarray(pp.nhat_BA_W)
                if plant.GetBodyFromFrameId(q.inspector().GetFrameId(pp.id_A)).name() != "obj":
                    n = -n  # nhat_BA points from B into A: make it point from the pad into the object
                f += pp.depth * n
                ds.append(pp.depth / MM)
                angs.append(math.degrees(math.acos(np.clip(n @ nt, -1, 1))))
            row.update({"pairs": len(pairs), "depth_mm": ds, "normal_err_deg": angs,
                        "force_err_deg": math.degrees(math.acos(np.clip(f @ nt / max(np.linalg.norm(f), 1e-12), -1, 1)))
                        if pairs else None,
                        "depth_err_mm": (max(ds) - dep) if ds else None})
        else:
            surfs = q.ComputeContactSurfaces(HydroelasticContactRepresentation.kTriangle)
            f, area = np.zeros(3), 0.0
            for cs in surfs:
                mesh, e = cs.tri_mesh_W(), cs.tri_e_MN()
                sign = 1.0
                # face normals point out of N into M; force on the object along the normal away from the pad
                obj_is_m = plant.GetBodyFromFrameId(q.inspector().GetFrameId(cs.id_M())).name() == "obj"
                sign = 1.0 if obj_is_m else -1.0
                for k in range(mesh.num_triangles()):
                    tri = mesh.element(k)
                    pr = np.mean([e.EvaluateAtVertex(tri.vertex(i)) for i in range(3)])
                    f += sign * pr * mesh.area(k) * np.asarray(mesh.face_normal(k))
                    area += mesh.area(k)
            fn = np.linalg.norm(f)
            row.update({"surfaces": len(surfs), "area_mm2": area / MM ** 2, "force_n": float(fn),
                        "force_err_deg": math.degrees(math.acos(np.clip(f @ nt / fn, -1, 1))) if fn > 1e-12 else None})
        rows.append(row)
    return rows


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("logs/contact_edge_map.json"))
    ap.add_argument("--depths", type=float, nargs="+", default=[0.5, 1.5])
    args = ap.parse_args()
    out = {}
    for obj in ("sphere", "cylinder", "cube"):
        for depth in args.depths:
            for model, hint in (("point", 0.0), ("hydro", 2.0), ("hydro", 0.5)):
                key = f"{obj}|{depth}|{model}|{hint}"
                rows = measure(obj, model, hint, depth)
                out[key] = rows
                errs = [r["force_err_deg"] for r in rows if r["force_err_deg"] is not None]
                print(f"{key:28s} n {len(rows):3d}  force-dir err median {np.median(errs):5.1f} max {max(errs):5.1f} deg"
                      + (f"  missed {sum(r['force_err_deg'] is None for r in rows)}" if len(errs) < len(rows) else ""))
    args.out.parent.mkdir(exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
