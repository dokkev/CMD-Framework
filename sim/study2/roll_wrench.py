"""SiT Study 2, R3 (temporal representation): the contact wrench while the walk task's cylinder rolls over a pad, point
contact (native CPU MuJoCo 4.1, Drake-calibrated stiffness, S2-33) against Drake hydroelastic (1.58).

Cylinder R 15 mm x 70 mm, 30 g, axis along y, across the pad; x driven along a ramped path at 20 mm/s (MuJoCo: velocity
actuator, kv 3000; Drake: PD velocity servo), z free under F (incl. gravity), rotation about y free. x from -12 to +12 mm.
Per step after the ramp: total normal force Fz, total tangential force Fx (rolling resistance plus drive), the centre of
pressure along x relative to the cylinder's axis (vertical-force weighted; Drake: moment about the axis line / Fz),
active contacts and their colliders (features), penetration. Summaries: Fz std / F, largest step change of Fz / F,
CoP offset mean and std (mm), CoP largest step jump, contact-set changes per s, features crossed.

    uv run python study2/roll_wrench.py out.json
"""

from __future__ import annotations

import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401

MM = 1e-3
R, HALF_L, MASS = 15 * MM, 35 * MM, 0.030
X0, X1, V = -12 * MM, 12 * MM, 0.020
PADS = ("C", "F", "flat", "W", "bump")
_ARG = next((a[7:].split(",") for a in sys.argv if a.startswith("--pads=")), None)
if _ARG:
    PADS = tuple(_ARG)
CAL = Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_native_drake_mj41.json"


def summarise(rows, F, dt):
    a = np.array(rows)
    fz, fx, cop, act = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    return {"Fz_mean_N": float(fz.mean()), "Fz_std_over_F": float(fz.std() / F), "Fz_max_step_over_F": float(np.abs(np.diff(fz)).max() / F),
            "Fx_mean_N": float(fx.mean()), "Fx_std_N": float(fx.std()), "cop_offset_mean_mm": float(np.nanmean(cop) / MM),
            "cop_offset_std_mm": float(np.nanstd(cop) / MM), "cop_max_step_mm": float(np.nanmax(np.abs(np.diff(cop))) / MM),
            "active_mean": float(act.mean()), "active_changes_per_s": float((np.diff(act) != 0).sum() / (len(a) * dt)),
            "support_lost_frac": float((fz < 0.1 * F).mean())}


def mujoco_run(args):
    pad_name, mc, F = args
    import mujoco
    from core.contact_surface import pad
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    cal = json.loads(CAL.read_text())
    tc = cal[f"{pad_name}|mccd{mc}"]["timeconst_calibrated_s"]
    sc = CouponScene(pad=pad(pad_name), obj=ObjectSpec("cylinder", (R, HALF_L), mass=MASS), fixture="prescribed_x_roll", obj_xy=(X0, 0.0),
                     physics=dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m)
    b = m.body("obj").id; og = m.geom("obj").id; dt = m.opt.timestep; f6 = np.zeros(6)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]
    n0, nr, nt = int(0.5 / dt), int(0.25 / dt), int((X1 - X0) / V / dt)
    rows, feats = [], set()
    for k in range(n0 + nr + nt):
        d.xfrc_applied[b, 2] = -(F - MASS * 9.81)
        d.ctrl[0] = 0.0 if k < n0 else V * min(1.0, (k - n0 + 1) / nr)
        mujoco.mj_step(m, d)
        if k < n0 + nr:
            continue
        fz = fx = mom = 0.0; act = 0
        for i in range(d.ncon):
            c = d.contact[i]
            if og not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(m, d, i, f6); Rf = c.frame.reshape(3, 3); sgn = 1.0 if c.geom2 == og else -1.0
            fw = sgn * (Rf.T @ f6[:3]); fz += fw[2]; fx += fw[0]; mom += fw[2] * (c.pos[0] - d.xpos[b, 0])
            if f6[0] > 1e-4:
                act += 1; feats.add(names[c.geom2 if c.geom1 == og else c.geom1])
        rows.append([fz, fx, mom / fz if fz > 1e-6 else np.nan, act])
    out = summarise(rows, F, dt); out.update({"timeconst_s": tc, "features_touched": len(feats)})
    return f"point|{pad_name}|mccd{mc}|F{F:g}", out


def drake_run(args):
    pad_name, F = args
    from pydrake.geometry import AddContactMaterial, AddRigidHydroelasticProperties, Cylinder, ProximityProperties
    from pydrake.math import RigidTransform, RollPitchYaw
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PdControllerGains, PrismaticJoint, RevoluteJoint, SpatialInertia, UnitInertia, default_model_instance
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder
    from core.contact_surface import pad
    from scenes.drake_pad import add_pad_shapes
    dt = 1e-3
    builder = DiagramBuilder(); plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=dt)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    add_pad_shapes(plant, plant.world_body(), pad(pad_name), RigidTransform(), "hydro", 1.0e9, 1.3, resolution_hint=1e-3 if pad_name.startswith("bump") else 5e-4)
    light = SpatialInertia(1e-4, np.zeros(3), UnitInertia.SolidSphere(1e-3))
    bx = plant.AddRigidBody("bx", light); bz = plant.AddRigidBody("bz", light)
    obj = plant.AddRigidBody("obj", SpatialInertia(MASS, np.zeros(3), UnitInertia.SolidCylinder(R, 2 * HALF_L, [0, 1, 0])))
    jx = plant.AddJoint(PrismaticJoint("x", plant.world_frame(), bx.body_frame(), [1, 0, 0]))
    jz = plant.AddJoint(PrismaticJoint("z", bx.body_frame(), bz.body_frame(), [0, 0, 1]))
    plant.AddJoint(RevoluteJoint("ry", bz.body_frame(), obj.body_frame(), [0, 1, 0]))
    plant.AddJointActuator("vx", jx).set_controller_gains(PdControllerGains(p=0.0, d=3000.0)); plant.AddJointActuator("fz", jz)
    pr = ProximityProperties(); AddRigidHydroelasticProperties(resolution_hint=1e-3, properties=pr); AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    plant.RegisterCollisionGeometry(obj, RigidTransform(RollPitchYaw(np.pi / 2, 0, 0), [0, 0, 0]), Cylinder(R, 2 * HALF_L), "obj", pr)
    plant.Finalize(); diagram = builder.Build(); sim = Simulator(diagram); ctx = sim.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(ctx)
    jx.set_translation(pc, X0); jz.set_translation(pc, R + 0.05 * MM)
    plant.get_actuation_input_port().FixValue(pc, np.array([0.0, -(F - MASS * 9.81)]))
    xd = plant.get_desired_state_input_port(default_model_instance())
    n0, nr, nt = int(0.5 / dt), int(0.25 / dt), int((X1 - X0) / V / dt)
    rows = []; x_cmd = X0
    for k in range(n0 + nr + nt):
        vv = 0.0 if k < n0 else V * min(1.0, (k - n0 + 1) / nr); x_cmd += vv * dt
        xd.FixValue(pc, np.array([x_cmd, 0.0, vv, 0.0])); sim.AdvanceTo((k + 1) * dt)
        if k < n0 + nr:
            continue
        cr = plant.get_contact_results_output_port().Eval(pc); xc = jx.get_translation(pc)
        Fw = np.zeros(3); My = 0.0; n = cr.num_hydroelastic_contacts()
        for i in range(n):
            info = cr.hydroelastic_contact_info(i); sf = info.F_Ac_W(); Ac = info.contact_surface().centroid()
            f = sf.translational(); m_ = sf.rotational()
            Fw += f; My += (m_ + np.cross(Ac - np.array([xc, 0, 0]), f))[1]
        if Fw[2] < 0:
            Fw, My = -Fw, -My
        rows.append([Fw[2], Fw[0], -My / Fw[2] if Fw[2] > 1e-6 else np.nan, n])  # CoP x offset from the axis line (z lever ignored)
    out = summarise(rows, F, dt)
    return f"hydro|{pad_name}|F{F:g}", out


def main():
    path = Path(sys.argv[1]); prev = json.loads(path.read_text()) if path.exists() else {}
    out = {**prev, "_meta": {"script": "sim/study2/roll_wrench.py", "speed_mm_s": V / MM, "traverse_mm": [X0 / MM, X1 / MM], "calibration": "study2_calibration_native_drake_mj41.json"}}
    pjobs = [(p, mc, F) for p in PADS for mc in ((0, 1) if p in ("C", "F") else (0,)) for F in (1.0, 2.0)]
    djobs = [(p, F) for p in PADS for F in (1.0, 2.0)]
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(mujoco_run, pjobs):
            out[k] = r
        for k, r in pool.imap_unordered(drake_run, djobs):
            out[k] = r
    out = dict(sorted(out.items()))
    path.write_text(json.dumps(out, indent=1))
    for k, r in out.items():
        if not k.startswith("_"):
            print(f"{k:22s} Fz std/F {r['Fz_std_over_F']:.3f} jump/F {r['Fz_max_step_over_F']:.3f} | Fx {r['Fx_mean_N']:+.3f}±{r['Fx_std_N']:.3f} N | "
                  f"CoP off {r['cop_offset_mean_mm']:+.2f}±{r['cop_offset_std_mm']:.2f} jump {r['cop_max_step_mm']:.2f} mm | act {r['active_mean']:.1f} chg/s {r['active_changes_per_s']:.0f} | lost {r['support_lost_frac']:.2f}")


if __name__ == "__main__":
    main()
