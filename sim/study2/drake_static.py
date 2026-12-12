"""SiT Study 2, S2-E: static indentation with Drake hydroelastic contact, the independent reference (Drake 1.58).

The S2-20 press in Drake: the pad SSoT's collision shapes as compliant hydroelastic geometry (``scenes.drake_pad``,
pressure-per-depth k = 1e9 Pa/m, Newton's ``kh`` for the pad), a rigid hydroelastic object on three prismatic joints
(no rotation; x and y held by 300 N/m springs and 3 N s/m damping), gravity on, 30 g; an added load F = 2, 5, 20 N
on the z joint, 0.4 s each; SAP, time step 1 ms. Depth: object bottom below the pad's top (crest tops for W and bump),
mean of the last 0.1 s. Objects as S2-20.

    uv run python study2/drake_static.py out.json [pads]
"""

from __future__ import annotations

import json
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401

MM = 1e-3
K_PAD = 1.0e9
RES_HINT = None  # G-R: the pad's hydroelastic resolution hint [m] (None: drake_pad's default 0.5 mm)
OBJECTS = {"sphere": ("sphere", (10 * MM,)), "cylinder_across": ("cylinder", (5 * MM, 8 * MM, 0.0)),
           "cylinder_along": ("cylinder", (5 * MM, 8 * MM, 90.0)), "cube": ("box", (5 * MM,) * 3), "bar": ("box", (5 * MM, 35 * MM, 5 * MM))}
LOADS = (2.0, 5.0, 20.0)
PADS = ("C", "F", "W", "bump", "flat")


def press(args):
    pad_name, oname = args
    from pydrake.geometry import AddContactMaterial, AddRigidHydroelasticProperties, Box, Cylinder, ProximityProperties, Sphere
    from pydrake.math import RigidTransform, RollPitchYaw
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PrismaticJoint, PrismaticSpring, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    from core.contact_surface import pad
    from scenes.drake_pad import add_pad_shapes

    kind, size = OBJECTS[oname]
    h = size[0] if kind in ("sphere", "cylinder") else size[2]
    builder = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    spec = pad(pad_name); g = spec.geometry
    add_pad_shapes(plant, plant.world_body(), spec, RigidTransform(), "hydro", K_PAD, 1.3, **({"resolution_hint": RES_HINT} if RES_HINT else {}))
    pr = ProximityProperties(); AddRigidHydroelasticProperties(resolution_hint=5e-4, properties=pr)
    AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform([0, 0, -g.thickness_mm * MM - 0.005]),
                                    Box(g.length_mm * MM, g.width_mm * MM, 0.01), "backing", pr)
    light = SpatialInertia(1e-4, np.zeros(3), UnitInertia.SolidSphere(1e-3))
    bx = plant.AddRigidBody("bx", light); by = plant.AddRigidBody("by", light)
    obj = plant.AddRigidBody("obj", SpatialInertia(0.030, np.zeros(3), UnitInertia.SolidSphere(0.01)))
    jx = plant.AddJoint(PrismaticJoint("x", plant.world_frame(), bx.body_frame(), [1, 0, 0], damping=3.0))
    jy = plant.AddJoint(PrismaticJoint("y", bx.body_frame(), by.body_frame(), [0, 1, 0], damping=3.0))
    jz = plant.AddJoint(PrismaticJoint("z", by.body_frame(), obj.body_frame(), [0, 0, 1], damping=0.0))
    plant.AddForceElement(PrismaticSpring(jx, 0.0, 300.0)); plant.AddForceElement(PrismaticSpring(jy, 0.0, 300.0))
    act = plant.AddJointActuator("fz", jz)
    pr = ProximityProperties(); AddRigidHydroelasticProperties(resolution_hint=5e-4, properties=pr)
    AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    if kind == "sphere":
        shape, X = Sphere(size[0]), RigidTransform()
    elif kind == "cylinder":
        shape, X = Cylinder(size[0], 2 * size[1]), RigidTransform(RollPitchYaw(np.pi / 2, 0, np.radians(size[2])), [0, 0, 0])
    else:
        shape, X = Box(*(2 * np.asarray(size))), RigidTransform()
    plant.RegisterCollisionGeometry(obj, X, shape, "obj", pr)
    plant.Finalize()
    diagram = builder.Build()
    sim = Simulator(diagram); ctx = sim.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(ctx)
    jz.set_translation(pc, h + 0.1 * MM)
    port = plant.get_actuation_input_port()
    out = []
    t = 0.0
    for F in LOADS:
        port.FixValue(pc, np.array([-F]))
        zs = []
        for _ in range(40):
            t += 0.01; sim.AdvanceTo(t); zs.append(jz.get_translation(pc))
        z = np.array(zs[-10:])
        if not np.isfinite(z).all() or z.mean() < -0.02:
            out.append({"F": F, "lost": True}); break
        out.append({"F": F, "lost": False, "depth_mm": float((h - z.mean()) / MM), "std_mm": float(z.std() / MM)})
    return pad_name, oname, out


def main():
    path = Path(sys.argv[1]); pads = sys.argv[2].split(",") if len(sys.argv) > 2 else PADS
    import pydrake
    res = json.loads(path.read_text()) if path.exists() else {}
    res["_meta"] = {"drake": getattr(pydrake, "__version__", "1.58"), "k_pad_Pa_per_m": K_PAD, "time_step_s": 1e-3,
                    "script": "sim/study2/drake_static.py", "modulus_rule": "E = k x shape inscribed depth (scenes/drake_pad.py)"}
    jobs = [(p, o) for p in pads for o in OBJECTS if o not in res.get(p, {})]
    t0 = time.time()
    with Pool(4) as pool:
        for p, o, r in pool.imap_unordered(press, jobs):
            res.setdefault(p, {})[o] = r
            print(f"{p:5s} {o:16s} " + "  ".join("lost" if x["lost"] else f"{x['F']:g}N {x['depth_mm']:.3f}" for x in r) + f"  ({time.time() - t0:.0f} s)", flush=True)
            path.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
