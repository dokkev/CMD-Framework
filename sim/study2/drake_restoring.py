"""SiT Study 2, co-design Track A/B, Experiment 2 reference: restoring moment against tilt with Drake hydroelastic
contact (Drake 1.58), at three pad mesh resolutions.

The block of ``restoring_moment.py`` (16 x 16 x 8 mm, 30 g, tilted theta about x, pose fixed but for its height: one
prismatic joint in z) pressed by F (gravity included) on the pad SSoT's shapes as compliant hydroelastic geometry
(``scenes.drake_pad``: k = 1e9 Pa/m per shape), the block rigid hydroelastic (resolution hint 0.5 mm). Pad resolution
hint 0.5 (the S2-26 setting), 1 and 2 mm. SAP, time step 1 ms, 0.3 s; wrench = mean over the last 0.05 s.

Wrench from the hydroelastic contact results: F (world) and the moment about the block's centre
M = M_Ac + (Ac - c) x F; CoP y = (Mx about the pad's top centre line) / Fz (the vertical load's line of action; the
lateral force's lever arm, the pad top to its point of action, is ignored). Wall time per simulated second recorded.

    uv run python study2/drake_restoring.py out.json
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
HALF = (8 * MM, 8 * MM, 4 * MM)
TILTS = (0.0, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0)
LOADS = (2.0, 5.0)
PADS = ("C", "F", "flat", "W", "bump")
RES = (0.5e-3, 1e-3, 2e-3)


def press(args):
    pad_name, res, theta, F = args[:4]; axis = args[4] if len(args) > 4 else "x"
    from pydrake.geometry import AddContactMaterial, AddRigidHydroelasticProperties, Box, ProximityProperties
    from pydrake.math import RigidTransform, RollPitchYaw
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PrismaticJoint, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    from core.contact_surface import pad
    from scenes.drake_pad import add_pad_shapes

    t = np.radians(theta)
    builder = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    add_pad_shapes(plant, plant.world_body(), pad(pad_name), RigidTransform(), "hydro", 1.0e9, 1.3, resolution_hint=res)
    blk = plant.AddRigidBody("blk", SpatialInertia(0.030, np.zeros(3), UnitInertia.SolidBox(*(2 * np.asarray(HALF)))))
    jz = plant.AddJoint(PrismaticJoint("z", plant.world_frame(), blk.body_frame(), [0, 0, 1]))
    plant.AddJointActuator("fz", jz)
    pr = ProximityProperties(); AddRigidHydroelasticProperties(resolution_hint=0.5e-3, properties=pr)
    AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    plant.RegisterCollisionGeometry(blk, RigidTransform(RollPitchYaw(t, 0, 0) if axis == "x" else RollPitchYaw(0, t, 0), [0, 0, 0]), Box(*(2 * np.asarray(HALF))), "blk", pr)
    plant.Finalize()
    diagram = builder.Build()
    sim = Simulator(diagram); ctx = sim.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(ctx)
    jz.set_translation(pc, HALF[2] * np.cos(t) + HALF[1] * abs(np.sin(t)) + 0.05 * MM)
    plant.get_actuation_input_port().FixValue(pc, np.array([-(F - 0.030 * 9.81)]))
    w0 = time.time(); rows = []
    for k in range(300):
        sim.AdvanceTo((k + 1) * 1e-3)
        if k < 250:
            continue
        cr = plant.get_contact_results_output_port().Eval(pc)
        c = np.array([0.0, 0.0, jz.get_translation(pc)])
        Fw = np.zeros(3); M = np.zeros(3); M0 = np.zeros(3)
        for i in range(cr.num_hydroelastic_contacts()):
            info = cr.hydroelastic_contact_info(i); sf = info.F_Ac_W(); Ac = info.contact_surface().centroid()
            f = sf.translational(); m = sf.rotational()
            Fw += f; M += m + np.cross(Ac - c, f); M0 += m + np.cross(Ac, f)
        if Fw[2] < 0:  # every contact is pad (world) vs block with one convention: orient to the force on the block
            Fw, M, M0 = -Fw, -M, -M0
        rows.append([*Fw, *M, M0[0] if axis == "x" else -M0[1], c[2]])
    wall = time.time() - w0
    a = np.array(rows).mean(0)
    Fz = a[2]
    key = f"{pad_name}|res{res * 1e3:g}|F{F:g}|t{theta:g}" if axis == "x" and len(args) == 4 else f"{pad_name}|res{res * 1e3:g}|{axis}|F{F:g}|t{theta:g}"
    return key, {
        "Fz_N": float(Fz), "Fy_N": float(a[1]), "Mx_Nmm": float(a[3] / MM), "My_Nmm": float(a[4] / MM),
        "restoring_Nmm": float((a[3] if axis == "x" else a[4]) / MM), "cop_y_mm": float(a[6] / Fz / MM) if abs(Fz) > 1e-6 else None,
        "settled": bool(abs(Fz / F - 1) < 0.05), "z_centre_mm": float(a[7] / MM), "wall_s_per_sim_s": float(wall / 0.3)}


def main():
    if "--symmetric" in sys.argv:  # both tilt axes, +- tilts, one resolution (0.5 mm; bump 1 mm: S2-29 shows the same CoP)
        tilts = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)
        jobs = [(p, 1e-3 if p == "bump" else 0.5e-3, th, F, ax) for p in PADS for ax in ("x", "y") for F in LOADS for th in tilts]
        out = {"_meta": {"drake": "1.58", "k_pad_Pa_per_m": 1e9, "block_half_mm": [h / MM for h in HALF], "time_step_s": 1e-3,
                         "script": "sim/study2/drake_restoring.py --symmetric", "cop": "along y for x tilts, along x for y tilts (the lever)"}}
        with Pool(4) as pool:
            for k, r in pool.imap_unordered(press, jobs):
                out[k] = r
        Path(sys.argv[1]).write_text(json.dumps(dict(sorted(out.items())), indent=1)); print(len(jobs), "runs"); return
    jobs = [(p, r, th, F) for p in PADS for r in RES for F in LOADS for th in TILTS]
    out = {"_meta": {"drake": "1.58", "k_pad_Pa_per_m": 1e9, "block_half_mm": [h / MM for h in HALF], "time_step_s": 1e-3,
                     "script": "sim/study2/drake_restoring.py"}}
    t0 = time.time()
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(press, jobs):
            out[k] = r
    out = dict(sorted(out.items()))
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
    print(f"{len(jobs)} runs in {time.time() - t0:.0f} s")
    for p in PADS:
        for r in RES:
            for F in LOADS:
                rr = [out[f"{p}|res{r * 1e3:g}|F{F:g}|t{th:g}"] for th in TILTS]
                print(f"{p:5s} res {r * 1e3:3.1f} F {F:g} | " + " ".join((f"{x['Mx_Nmm']:7.2f}" if x['settled'] else "    n/s") for x in rr)
                      + " | " + " ".join(f"{x['cop_y_mm']:5.2f}" for x in rr) + f" | {np.mean([x['wall_s_per_sim_s'] for x in rr]):.1f} s/s")


if __name__ == "__main__":
    main()
