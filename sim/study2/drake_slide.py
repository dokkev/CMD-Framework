"""SiT Study 2: the S2-27 slide in Drake 1.58, point and hydroelastic contact, as an independent check of whether the
sliding contact loss is MuJoCo's.

Pad C or the flat box from the pad SSoT (``scenes.drake_pad``; hydroelastic: k = 1e9 Pa/m per shape as S2-26; point:
stiffness 1e5 N/m as sim/drake's pads), cylinder R15 x 70 mm, 30 g, rigid, on x (PD velocity servo, SAP-implicit,
d = 3000 N s/m) and z (free, loaded F incl. gravity); no rotation. Sequence as S2-18: 0.5 s settle, 0.25 s ramp, 24 mm
at v. SAP, time step 1/240 s (the training step) and 1 ms. Support lost: total normal contact force on the cylinder
< 0.1 F.

    uv run python study2/drake_slide.py out.json
"""

from __future__ import annotations

import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401

MM = 1e-3


def slide(args):
    pad_name, contact, F, v, dt = args
    from pydrake.geometry import AddContactMaterial, AddRigidHydroelasticProperties, Box, Cylinder, ProximityProperties
    from pydrake.math import RigidTransform, RollPitchYaw
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PdControllerGains, PrismaticJoint, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    from core.contact_surface import pad
    from scenes.drake_pad import add_pad_shapes

    R, L = 15 * MM, 70 * MM
    builder = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=dt)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    spec = pad(pad_name)
    add_pad_shapes(plant, plant.world_body(), spec, RigidTransform(), contact, 1.0e9, 1.3)
    light = SpatialInertia(1e-4, np.zeros(3), UnitInertia.SolidSphere(1e-3))
    bx = plant.AddRigidBody("bx", light)
    obj = plant.AddRigidBody("obj", SpatialInertia(0.030, np.zeros(3), UnitInertia.SolidCylinder(R, L, [0, 1, 0])))
    jx = plant.AddJoint(PrismaticJoint("x", plant.world_frame(), bx.body_frame(), [1, 0, 0]))
    jz = plant.AddJoint(PrismaticJoint("z", bx.body_frame(), obj.body_frame(), [0, 0, 1]))
    ax = plant.AddJointActuator("vx", jx); ax.set_controller_gains(PdControllerGains(p=0.0, d=3000.0))
    plant.AddJointActuator("fz", jz)
    pr = ProximityProperties()
    if contact == "hydro":
        AddRigidHydroelasticProperties(resolution_hint=1e-3, properties=pr)
        AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    else:
        AddContactMaterial(point_stiffness=1e8, friction=CoulombFriction(0.5, 0.5), properties=pr)
    plant.RegisterCollisionGeometry(obj, RigidTransform(RollPitchYaw(np.pi / 2, 0, 0), [0, 0, 0]), Cylinder(R, L), "obj", pr)
    plant.Finalize()
    diagram = builder.Build()
    sim = Simulator(diagram); ctx = sim.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(ctx)
    jx.set_translation(pc, -12 * MM); jz.set_translation(pc, R + 0.1 * MM)
    plant.get_actuation_input_port().FixValue(pc, np.array([0.0, -(F - 0.030 * 9.81)]))
    from pydrake.multibody.tree import default_model_instance
    xd = plant.get_desired_state_input_port(default_model_instance())
    n0, nr, nt = int(0.5 / dt), int(0.25 / dt), int(0.024 / v / dt)
    x_cmd = -12 * MM; t = 0.0; lost = []; zs = []; fd = []
    for k in range(n0 + nr + nt):
        vv = 0.0 if k < n0 else v * min(1.0, (k - n0 + 1) / nr); x_cmd += vv * dt
        xd.FixValue(pc, np.array([x_cmd, 0.0, vv, 0.0]))  # (q_x, q_z, v_x, v_z); z has no PD gains
        t += dt; sim.AdvanceTo(t)
        if k >= n0 + nr:
            cr = plant.get_contact_results_output_port().Eval(pc)
            fn = 0.0
            for i in range(cr.num_point_pair_contacts()):
                fn += abs(cr.point_pair_contact_info(i).contact_force()[2])
            for i in range(cr.num_hydroelastic_contacts()):
                fn += abs(cr.hydroelastic_contact_info(i).F_Ac_W().translational()[2])
            lost.append(fn < 0.1 * F); zs.append(jz.get_translation(pc))
    z = np.array(zs)
    return f"{pad_name}|{contact}|F{F:g}|v{v * 1e3:g}|dt{dt:.6f}", {
        "support_lost": float(np.mean(lost)), "height_range_mm": float((z.max() - z.min()) / MM), "finite": bool(np.isfinite(z).all())}


def main():
    jobs = [(p, c, F, v, dt) for p in ("C", "flat") for c in ("point", "hydro") for F in (0.3, 1.0) for v in (0.030, 0.100)
            for dt in (1 / 240, 1e-3)]
    out = {"_meta": {"script": "sim/study2/drake_slide.py", "drake": "1.58"}}
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(slide, jobs):
            out[k] = r; print(f"{k:40s} lost {r['support_lost']:.2f} height range {r['height_range_mm']:.3f} mm", flush=True)
    Path(sys.argv[1]).write_text(json.dumps(dict(sorted(out.items())), indent=1))


if __name__ == "__main__":
    main()
