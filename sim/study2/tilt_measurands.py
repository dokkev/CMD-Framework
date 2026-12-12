"""SiT Study 2 P0: the controlled block tilt with one set of wrench measurands for MuJoCo and Drake
(``core.contact_mechanics.wrench``), so the two are compared on the same quantities.

Block 16 x 16 x 8 mm, 30 g, pose held except its height; tilt theta about x or y; F = 2, 5 N incl. gravity.
Reference point o = (0, 0, 0): the pad's top under the block's nominal centre; reference plane z = 0.
Measurands per (model, pad, axis, F, theta): F (world), M_o (incl. explicit contact torques), the vertical-force-
weighted CoP, the line of action of the resultant at z = 0, indentation, active contacts (MuJoCo) / contact faces
(Drake). Secant stiffness over +-0.25 deg with a flag whether the active set is the same at -0.25, 0, +0.25 deg.

MuJoCo 4.1 (native CPU): training contact model, Drake-calibrated time constant (S2-33), load ramped over 0.5 s, mean
over the last 60 of 360 steps. Drake 1.58: as S2-29/S2-30 (k 1e9 Pa/m per shape; resolution 0.5 mm, bump 1 mm), SAP
1 ms, 0.3 s, mean of the last 0.05 s; the vertical CoP from the pressure on each contact-surface face (pressure at the
face centroid x area x face normal), F and M from the reported spatial forces (incl. friction).

    uv run python study2/tilt_measurands.py out.json [--pads=a,b]  (appends to out.json)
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
from core.contact_mechanics import wrench as wr  # noqa: E402

MM = 1e-3
HALF = np.array([8, 8, 4]) * MM
# Experiment E4: --xy=x,y [mm] places the object off the pad centre (o moves with it: the pad top under the object's
# centre; CoP reported relative to o); --obj=cube10 uses the 10 mm cube instead of the 16 mm block (module globals,
# inherited by the worker processes)
XY = next((np.array([float(v) for v in a[5:].split(",")]) * MM for a in sys.argv if a.startswith("--xy=")), np.zeros(2))
if any(a == "--obj=cube10" for a in sys.argv):
    HALF = np.array([5, 5, 5]) * MM
O = np.array([XY[0], XY[1], 0.0])
DRAKE_RES = next((float(a[12:]) for a in sys.argv if a.startswith("--drake-res=")), None)  # G-R: resolution hint [m]
DRAKE_K = next((float(a[10:]) for a in sys.argv if a.startswith("--drake-k=")), 1.0e9)  # G2: the pad's hydroelastic k
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)
if any(a.startswith("--tilts=") for a in sys.argv):  # Study 3 random positions: a reduced tilt set
    TILTS = tuple(float(v) for v in next(a[8:] for a in sys.argv if a.startswith("--tilts=")).split(","))
LOADS = tuple(float(v) for v in next((a[8:] for a in sys.argv if a.startswith("--loads=")), "2,5").split(","))
CAL = Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_native_drake_mj41.json"
MJ_CASES = [("C", 0), ("F", 0), ("F", 1), ("flat", 0), ("W", 0), ("bump", 0)]
DR_PADS = ("C", "F", "flat", "W", "bump")


def _rot(axis, th):
    from scipy.spatial.transform import Rotation
    return Rotation.from_euler(axis, th, degrees=True).as_matrix()


def low_z(axis, th):
    c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * HALF
    return -(c @ _rot(axis, th).T)[:, 2].min()


def mujoco_case(args):
    p, mc, axis, F, th = args[:5]  # optional 6th: the solref time constant (default: the pad's Drake-calibrated one); 7th: friction
    import mujoco
    from core.contact_surface import pad
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    tc = args[5] if len(args) > 5 else json.loads(CAL.read_text())[f"{'flat' if p == 'split4' else p}|mccd{mc}"]["timeconst_calibrated_s"]
    o = ObjectSpec("box", tuple(HALF), tilt_deg=th if axis == "x" else 0.0)
    sc = CouponScene(pad=pad(p), obj=o, fixture="z_only", obj_z=low_z(axis, th) + 0.3 * MM, obj_xy=(float(XY[0]), float(XY[1])),
                     physics=dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc,
                                                 **({"pad_mu": args[6], "object_mu": args[6], "rigid_mu": args[6]} if len(args) > 6 and args[6] is not None else {})))
    xml = to_mjcf(sc)
    if axis == "y":
        xml = xml.replace(f'euler="0.0 0 {o.yaw_deg}"', f'euler="0 {th} {o.yaw_deg}"')
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    b = m.body("obj").id; og = m.geom("obj").id; f6 = np.zeros(6)
    rows, sets = [], []
    for k in range(360):
        d.xfrc_applied[b, 2] = -((F - 0.030 * 9.81) * min(1.0, (k + 1) / 120))
        mujoco.mj_step(m, d)
        if k < 300:
            continue
        P, Fs, T, act = [], [], [], set()
        for i in range(d.ncon):
            c = d.contact[i]
            if og not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(m, d, i, f6); Rf = c.frame.reshape(3, 3); s = 1.0 if c.geom2 == og else -1.0
            P.append(c.pos.copy()); Fs.append(s * (Rf.T @ f6[:3])); T.append(s * (Rf.T @ f6[3:]))
            if f6[0] > 1e-4:
                act.add((c.geom1, c.geom2, tuple(np.round(c.pos / MM, 0))))
        if not P:
            rows.append([np.nan] * 11); continue
        Fw, Mo = wr.total_wrench(P, Fs, T, O)
        cv = wr.cop_vertical(P, Fs) - XY; la = wr.line_of_action(Fw, Mo, O, 0.0) - XY
        rows.append([*Fw, *Mo, *cv, *la]); sets.append(frozenset(act))
    a = np.nanmean(np.array(rows), 0)
    zc = float(m.body("obj").pos[2]) + d.qpos[m.joint("z").qposadr[0]]
    return ("mujoco", p, mc, axis, F, th), {"F_N": a[0:3].tolist(), "M_o_Nmm": (a[3:6] / MM).tolist(), "cop_vertical_mm": (a[6:8] / MM).tolist(),
                                             "line_of_action_mm": (a[8:10] / MM).tolist(), "indentation_mm": float((low_z(axis, th) - zc) / MM),
                                             "Fz_over_F": float(a[2] / F), "active": len(sets[-1]) if sets else 0, "active_key": sorted(map(str, sets[-1])) if sets else []}


def drake_case(args):
    p, axis, F, th = args
    from pydrake.geometry import AddContactMaterial, AddRigidHydroelasticProperties, Box, ProximityProperties
    from pydrake.math import RigidTransform, RollPitchYaw
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PrismaticJoint, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder
    from core.contact_surface import pad
    from scenes.drake_pad import add_pad_shapes
    t = np.radians(th)
    builder = DiagramBuilder(); plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    add_pad_shapes(plant, plant.world_body(), pad(p), RigidTransform(), "hydro", DRAKE_K, 1.3, resolution_hint=DRAKE_RES or (1e-3 if p.startswith(("bump", "s3_")) else 0.5e-3))
    blk = plant.AddRigidBody("blk", SpatialInertia(0.030, np.zeros(3), UnitInertia.SolidBox(*(2 * HALF))))
    jz = plant.AddJoint(PrismaticJoint("z", plant.world_frame(), blk.body_frame(), [0, 0, 1])); plant.AddJointActuator("fz", jz)
    pr = ProximityProperties(); AddRigidHydroelasticProperties(resolution_hint=0.5e-3, properties=pr); AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    plant.RegisterCollisionGeometry(blk, RigidTransform(RollPitchYaw(t, 0, 0) if axis == "x" else RollPitchYaw(0, t, 0), [XY[0], XY[1], 0]), Box(*(2 * HALF)), "blk", pr)
    plant.Finalize(); diagram = builder.Build(); sim = Simulator(diagram); ctx = sim.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(ctx)
    z0 = low_z(axis, th) + 0.05 * MM; jz.set_translation(pc, z0)
    plant.get_actuation_input_port().FixValue(pc, np.array([-(F - 0.030 * 9.81)]))
    rows = []; nf = 0
    for k in range(300):
        sim.AdvanceTo((k + 1) * 1e-3)
        if k < 250:
            continue
        cr = plant.get_contact_results_output_port().Eval(pc)
        Fw = np.zeros(3); Mo = np.zeros(3); qp, qf = [], []; nf = 0
        for i in range(cr.num_hydroelastic_contacts()):
            info = cr.hydroelastic_contact_info(i); s = info.contact_surface(); sf = info.F_Ac_W(); Ac = s.centroid()
            Fw += sf.translational(); Mo += sf.rotational() + np.cross(Ac - O, sf.translational())
            e = s.tri_e_MN() if s.is_triangle() else s.poly_e_MN()
            for fi in range(s.num_faces()):
                cfi = s.centroid(fi); pr_ = e.EvaluateCartesian(fi, cfi); qp.append(cfi); qf.append(pr_ * s.area(fi) * s.face_normal(fi)); nf += 1
        if Fw[2] < 0:
            Fw, Mo = -Fw, -Mo
        qf = np.array(qf); qf = qf if qf[:, 2].sum() > 0 else -qf
        cv = wr.cop_vertical(np.array(qp), qf) - XY; la = wr.line_of_action(Fw, Mo, O, 0.0) - XY
        rows.append([*Fw, *Mo, *cv, *la, jz.get_translation(pc)])
    a = np.mean(np.array(rows), 0)
    return ("drake", p, None, axis, F, th), {"F_N": a[0:3].tolist(), "M_o_Nmm": (a[3:6] / MM).tolist(), "cop_vertical_mm": (a[6:8] / MM).tolist(),
                                             "line_of_action_mm": (a[8:10] / MM).tolist(), "indentation_mm": float((low_z(axis, th) - a[10]) / MM),
                                             "Fz_over_F": float(a[2] / F), "faces": nf}


def _extra(extra, p, mc):
    """The optional (tc, mu) arguments of one case; a calibration table resolves to that pad's calibrated tc."""
    if not extra:
        return ()
    tc = extra[0]
    if isinstance(tc, dict):
        tc = tc[f"{'flat' if p == 'split4' else p}|mccd{mc}"]["timeconst_calibrated_s"]
    return (tc, *extra[1:])


def main():
    pads = next((a[7:].split(",") for a in sys.argv if a.startswith("--pads=")), None)  # e.g. --pads=bump_s6,bump_c6 (multi-CCD off)
    # Experiment E: --cases=C:1,flat:1 (pad:multiccd, MuJoCo only), --tc=0.012 (one time constant for all), --mu=0.001
    cases = next((a[8:].split(",") for a in sys.argv if a.startswith("--cases=")), None)
    tc = next((float(a[5:]) for a in sys.argv if a.startswith("--tc=")), None)
    tcfile = next((a[9:] for a in sys.argv if a.startswith("--tcfile=")), None)  # F5: per-pad tau table (calibration format)
    mu = next((float(a[5:]) for a in sys.argv if a.startswith("--mu=")), None)
    mj_cases = [(c.split(":")[0], int(c.split(":")[1])) for c in cases] if cases else [(p, 0) for p in pads] if pads else MJ_CASES
    dr_pads = [] if cases else pads if pads else DR_PADS
    if any(a == "--no-drake" for a in sys.argv):
        dr_pads = []
    if any(a == "--drake-only" for a in sys.argv):
        mj_cases = []
    if tcfile:
        tc = {k: v for k, v in json.loads(Path(tcfile).read_text()).items() if not k.startswith("_")}
    extra = ((tc if tc is not None else json.loads(CAL.read_text()), mu) if mu is not None else (tc,)) if (tc is not None or mu is not None) else ()
    jobs_m = [(p, mc, ax, F, th, *_extra(extra, p, mc)) for p, mc in mj_cases for ax in ("x", "y") for F in LOADS for th in TILTS]
    jobs_d = [(p, ax, F, th) for p in dr_pads for ax in ("x", "y") for F in LOADS for th in TILTS]
    path = Path(sys.argv[1]); prev = json.loads(path.read_text()) if path.exists() else {}
    out = {**prev, "_meta": {"reference_point": [0, 0, 0], "reference_plane_z": 0.0, "measurands": "core.contact_mechanics.wrench",
                     "script": "sim/study2/tilt_measurands.py", "args": sys.argv[2:],
                     "calibration": "study2_calibration_native_drake_mj41.json" if tc is None else (tcfile if tcfile else f"none: requested time constant {tc} s"),
                     "friction": "training (pad 1.3)" if mu is None else f"all {mu}",
                     "object_xy_mm": (XY / MM).tolist(), "drake_k_Pa_per_m": DRAKE_K, "object_half_mm": (HALF / MM).tolist(), "o": "pad top under the object centre; CoP relative to o"}}
    with Pool(4) as pool:
        for key, r in pool.imap_unordered(mujoco_case, jobs_m):
            out["|".join(map(str, key))] = r
        for key, r in pool.imap_unordered(drake_case, jobs_d):
            out["|".join(map(str, key))] = r
    # secant stiffness about the tilt axis over +-0.25 deg and whether the active set changed
    for key in [k for k in out if k.endswith("|0.0") and not k.startswith("_")]:
        base = key[: -len("|0.0")]; m_, p_ = out[f"{base}|-0.25"], out[f"{base}|0.25"]
        ax = 0 if "|x|" in base else 1
        out[base] = {"secant_k_Nmm_per_deg": float(wr.secant_stiffness(m_["M_o_Nmm"][ax], p_["M_o_Nmm"][ax], 0.25)),
                     "active_set_unchanged": (m_.get("active_key") == out[key].get("active_key") == p_.get("active_key")) if "active_key" in out[key] else None}
    path.write_text(json.dumps(out, indent=1, default=float))
    print(len(jobs_m) + len(jobs_d), "runs")


if __name__ == "__main__":
    main()
