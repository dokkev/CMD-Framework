"""Experiment 21 (the one-finger pull-out, condition A) with truly deformable FEM pads: Drake's DeformableModel.

Everything is two_pad_drake.py's limit task (O's impedance setpoint q0 + delta on every hand, K_Q, D_Q, the hold ->
release -> settle -> load-ramp sequence, the ramp rate and cap, Gate 0 and the slip / loss / collapse events), except
the two pads: each pad box (the hand's own footprint, thickness and mount; 3 mm on O, 7 mm on the redesigns) is a
structured linear-tetrahedral FEM body (box_tet_vtk, RES_HINT_MM cells, at least two through the thickness; Drake's
linear corotated model under SAP) fixed on its mounting face: the distal pad to the distal phalanx by
DeformableModel.AddFixedConstraint, the proximal pad by a wall boundary condition (its phalanx is welded to the world,
and SAP takes no constraint on a clique without velocities). The material is the same on every hand: LUMO-like silicone
(Young's modulus 0.294 MPa, Poisson's ratio 0.495, 990 kg/m^3; docs/experimental/newton_compliant_pad.md), Rayleigh
stiffness damping BETA_S. Contact is deformable-rigid against the rigid cylinder; the cylinder carries the pad's mu
too, so the pair's coefficient is mu under any combination rule, as in experiment 21. Time step TIME_STEP (2 ms; e21's
rigid runs use 1 ms, see the report for the convergence probe).

FEM sanity gates (docs/experimental/drake_fem_pad.md, pre-registered), added to Gate 0 (gate0.pass is Gate 0 and all of
them; gate0.e21 is experiment 21's Gate 0 alone): no solver failure and no inverted tetrahedron; the attached vertices
within ATTACH_MM of their phalanx; each pad's normal force within QS_FRAC of its mean over the last 0.5 s of the settle;
each pad's contact plausible (the contact surface's mean normal within NORMAL_DEG of the cylinder's radial direction,
the resultant inside the friction cone). During the ramp the attachment and inversion checks continue; a run that fails
them has no limit (event 'fem_fail').

Logs: logs/dk_<hand>_mu<mu>_fem-<tag>_r<rho>.json, loadable by analyze.load_drake(hand, mu, 'fem', tag, r).

    uv run python two_pad_fem.py --hand O --mu 1.3 2.0 --radius_mm 15 20 --min_q0 70 --tag e21fem
    uv run python two_pad_fem.py --hand mrmid_free conv_e25 U --mu 1.3 2.0 --radius_mm 15 20 --min_q0 70 \
        --tag e21fem --pairable_only
    uv run python two_pad_fem.py --tag e21fem --analyze ../../report/KiT/study3/data/drake_fem_pad.json
"""
from __future__ import annotations

import argparse
import json
import math
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import two_pad_drake as base

YOUNG_PA, POISSON, DENSITY = 2.94e5, 0.495, 990.0
BETA_S = 0.01  # Rayleigh stiffness damping (s)
RES_HINT_MM = 4.0  # tetrahedral mesh resolution hint (mm)
TIME_STEP = 2.0e-3  # s: D(O) within 4 % of 1 ms (5 ms: 12-15 % low); 1 ms costs 2x more
ATTACH_MM, QS_FRAC, NORMAL_DEG, CONE_SLACK = 0.2, 0.02, 15.0, 1.05
MATERIAL = {"model": "linear_corotated", "youngs_modulus_pa": YOUNG_PA, "poissons_ratio": POISSON,
            "mass_density_kg_m3": DENSITY, "stiffness_damping_s": BETA_S, "resolution_hint_mm": RES_HINT_MM}


def box_tet_vtk(size, hint) -> str:
    """A box (centred at the origin) as a structured tetrahedral mesh, legacy VTK text: ceil(size / hint) cells per side
    (at least two through the thickness), each hexahedron split into six tetrahedra along its main diagonal (Kuhn), every
    tetrahedron positively oriented."""
    import itertools
    n = [max(int(math.ceil(s_ / hint - 1e-9)), 2 if i == 2 else 1) for i, s_ in enumerate(size)]
    ax = [np.linspace(-s_ / 2, s_ / 2, k + 1) for s_, k in zip(size, n)]
    idx = lambda i, j, k: (i * (n[1] + 1) + j) * (n[2] + 1) + k
    pts = [(x, y, z) for x in ax[0] for y in ax[1] for z in ax[2]]
    tets = []
    for i, j, k in itertools.product(range(n[0]), range(n[1]), range(n[2])):
        for perm in itertools.permutations(range(3)):
            c = [0, 0, 0]
            path = [idx(i, j, k)]
            for a_ in perm:
                c[a_] += 1
                path.append(idx(i + c[0], j + c[1], k + c[2]))
            p_ = np.array([pts[v] for v in path])
            if np.cross(p_[1] - p_[0], p_[2] - p_[0]) @ (p_[3] - p_[0]) < 0:
                path[1], path[2] = path[2], path[1]
            tets.append(path)
    lines = ["# vtk DataFile Version 3.0", "pad", "ASCII", "DATASET UNSTRUCTURED_GRID", f"POINTS {len(pts)} double"]
    lines += [f"{x:.9g} {y:.9g} {z:.9g}" for x, y, z in pts]
    lines += [f"CELLS {len(tets)} {5 * len(tets)}"] + [f"4 {t[0]} {t[1]} {t[2]} {t[3]}" for t in tets]
    lines += [f"CELL_TYPES {len(tets)}"] + ["10"] * len(tets)
    return "\n".join(lines) + "\n"


def _build(hand, mu, rho_mm, contact, time_step, hold, k_theta, d_theta):
    """two_pad_drake._build's limit-task scene (no dial modes) with the two pads as FEM bodies."""
    from pydrake.common import MemoryFile
    from pydrake.geometry import (AddContactMaterial, AddRigidHydroelasticProperties, Box, Cylinder, GeometryInstance,
                                  InMemoryMesh, Mesh, ProximityProperties)
    from pydrake.math import RigidTransform, RotationMatrix
    from pydrake.multibody.fem import DeformableBodyConfig, MaterialModel
    from pydrake.multibody.plant import (AddMultibodyPlantSceneGraph, ContactModel, CoulombFriction,
                                         DiscreteContactApproximation)
    from pydrake.multibody.tree import (FixedOffsetFrame, PdControllerGains, PrismaticJoint, RevoluteJoint,
                                        SpatialInertia, UnitInertia)
    from pydrake.systems.framework import DiagramBuilder

    assert contact == "fem"
    g = base.finger_geometry(hand)
    mm = 1e-3
    pads = g["pads"]
    m, h, w = pads["mount_offset_mm"] * mm, pads["thickness_mm"] * mm, pads["width_mm"] * mm
    builder = DiagramBuilder()
    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=time_step)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    plant.set_contact_model(ContactModel.kPoint)
    world = plant.world_body()
    y = np.array([0.0, 1.0, 0.0])

    def at(p2):
        return np.array([p2[0], 0.0, p2[1]])

    def rod(mass, length):
        return SpatialInertia(mass, np.zeros(3), UnitInertia.SolidBox(max(length, 1e-3), 0.004, 0.004))

    a, ap, b = g["a"] * mm, g["ap"] * mm, g["b"] * mm
    bp_local = g["bp_local"] * mm
    driver = plant.AddRigidBody("driver", rod(0.003, float(np.linalg.norm(b - ap))))
    distal = plant.AddRigidBody("distal", rod(0.01, 0.03))
    f_ap = plant.AddFrame(FixedOffsetFrame("at_ap", world.body_frame(), RigidTransform(at(ap))))
    f_b_on_driver = plant.AddFrame(FixedOffsetFrame("b_on_driver", driver.body_frame(), RigidTransform(at(b - ap))))
    servo = plant.AddJoint(RevoluteJoint("servo", f_ap, driver.body_frame(), y))
    plant.AddJointActuator("servo", servo).set_controller_gains(PdControllerGains(p=k_theta, d=d_theta))
    plant.AddJoint(RevoluteJoint("pip_b", f_b_on_driver, distal.body_frame(), y))
    proximal = plant.AddRigidBody("proximal", rod(0.039, 0.044))
    plant.WeldFrames(world.body_frame(), proximal.body_frame())
    plant.AddDistanceConstraint(proximal, at(a), distal, at(bp_local), g["abp"] * mm)

    cx = plant.AddRigidBody("carriage_x", rod(0.002, 0.01))
    cz = plant.AddRigidBody("carriage_z", rod(0.002, 0.01))
    rho = rho_mm * mm
    roller = plant.AddRigidBody("roller", SpatialInertia(base.MASS_KG, np.zeros(3),
                                                         UnitInertia.SolidCylinder(rho, base.LENGTH_M, y)))
    joints = [plant.AddJoint(PrismaticJoint("slide_x", world.body_frame(), cx.body_frame(), [1.0, 0.0, 0.0])),
              plant.AddJoint(PrismaticJoint("slide_z", cx.body_frame(), cz.body_frame(), [0.0, 0.0, 1.0])),
              plant.AddJoint(RevoluteJoint("spin", cz.body_frame(), roller.body_frame(), y, damping=0.0))]
    if hold:
        for j, (kp, kd) in zip(joints, ((1.0e5, 1.0e3), (1.0e5, 1.0e3), (10.0, 0.1))):
            plant.AddJointActuator(j.name(), j).set_controller_gains(PdControllerGains(p=kp, d=kd))

    pr = ProximityProperties()  # the rigid cylinder: its mesh for deformable contact, the same mu as the pads
    AddRigidHydroelasticProperties(resolution_hint=0.0005, properties=pr)
    AddContactMaterial(friction=CoulombFriction(mu, mu), properties=pr)
    plant.RegisterCollisionGeometry(roller, RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2)),
                                    Cylinder(rho, base.LENGTH_M), "roller", pr)

    cfg = DeformableBodyConfig()
    cfg.set_youngs_modulus(YOUNG_PA)
    cfg.set_poissons_ratio(POISSON)
    cfg.set_mass_density(DENSITY)
    cfg.set_stiffness_damping_coefficient(BETA_S)
    cfg.set_mass_damping_coefficient(0.0)
    cfg.set_material_model(MaterialModel.kLinearCorotated)
    dm = plant.mutable_deformable_model()
    s0, s1 = pads["proximal_start_mm"] * mm, pads["proximal_end_mm"] * mm
    t0, t1 = pads["distal_start_mm"] * mm, pads["distal_end_mm"] * mm
    md = pads["distal_mount_mm"] * mm
    fem = {}
    # (name, rigid body, pad centre in the body frame, mount-face depth, length, the body's pose at q = 0 in the world)
    for name, body, centre, mount, length, X_WB0 in (
            ("proximal_pad", proximal, at(((s0 + s1) / 2, -(m + h / 2))), m, s1 - s0, RigidTransform()),
            ("distal_pad", distal, at(((t0 + t1) / 2, -(md + h / 2))), md, t1 - t0, RigidTransform(at(b)))):
        vtk = box_tet_vtk((length, w, h), RES_HINT_MM * mm)
        gi = GeometryInstance(X_WB0.multiply(RigidTransform(centre)),
                              Mesh(InMemoryMesh(mesh_file=MemoryFile(vtk, ".vtk", name))), name)
        pp = ProximityProperties()
        AddContactMaterial(friction=CoulombFriction(mu, mu), properties=pp)
        gi.set_proximity_properties(pp)
        body_id = dm.RegisterDeformableBody(gi, cfg, RES_HINT_MM * mm)
        if body is proximal:  # welded to the world (SAP takes no constraint on a zero-velocity clique): a wall
            # boundary condition, zero displacement of every vertex on the mounting face
            dm.SetWallBoundaryCondition(body_id, np.array([0.0, 0.0, -mount - 5e-5]), np.array([0.0, 0.0, -1.0]))
        else:
            mount_centre = np.array([centre[0], 0.0, -mount])
            dm.AddFixedConstraint(body_id, body, RigidTransform(centre), Box(length + 2e-3, w + 2e-3, 2e-4),
                                  RigidTransform(mount_centre))
        fem[name] = {"id": body_id, "body": body, "X_BA": X_WB0.inverse(), "mount_z": -mount}
    plant.Finalize()
    plant.mutable_gravity_field().set_gravity_vector(np.zeros(3))
    return builder, plant, scene_graph, {"driver": driver, "distal": distal, "roller": roller, "face": m + h,
                                         "proximal": proximal, "fem": fem}


base._build = _build  # make_system builds through this module


class FemStage(base.Stage):
    """two_pad_drake.Stage with deformable-rigid contact and the FEM checks."""

    def __init__(self, *args):
        super().__init__(*args)
        dm = self.plant.deformable_model()
        self.dm = dm
        self.pads = []  # proximal, distal
        for name in ("proximal_pad", "distal_pad"):
            f = self.bodies["fem"][name]
            gid = dm.GetGeometryId(f["id"])
            mesh = self.inspector.GetReferenceMesh(gid)
            ref = dm.GetReferencePositions(f["id"]).reshape(-1, 3).T  # 3 x N, world at q = 0
            tets = np.array([[e.vertex(i) for i in range(4)] for e in mesh.tetrahedra()])
            p_B = f["X_BA"].multiply(ref)  # the reference mesh in the body frame
            fixed = np.abs(p_B[2] - f["mount_z"]) <= 1e-4 + 1e-9
            self.pads.append({"id": f["id"], "gid": gid, "body": f["body"], "tets": tets, "p_B": p_B,
                              "fixed": fixed, "vol0": self._volumes(ref, tets)})

    @staticmethod
    def _volumes(q, tets):
        p = q.T[tets]  # (T, 4, 3)
        return np.einsum("ij,ij->i", np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p[:, 3] - p[:, 0]) / 6.0

    def fem_check(self) -> dict:
        """Attachment drift (mm, worst attached vertex) and the smallest tetrahedron volume ratio, per pad."""
        drift, vmin = [], []
        for p in self.pads:
            q = self.dm.GetPositions(self.pctx, p["id"])
            X = self.plant.EvalBodyPoseInWorld(self.pctx, p["body"])
            target = X.multiply(p["p_B"][:, p["fixed"]])
            drift.append(1e3 * float(np.max(np.linalg.norm(q[:, p["fixed"]] - target, axis=0))))
            vmin.append(float(np.min(self._volumes(q, p["tets"]) / p["vol0"])))
        return {"drift_mm": drift, "vol_ratio_min": vmin, "n_fixed": [int(p["fixed"].sum()) for p in self.pads]}

    def contacts(self):
        force, point = np.zeros((2, 3)), np.zeros((2, 3))
        self.surface_normal = np.full((2, 3), np.nan)
        res = self.plant.get_contact_results_output_port().Eval(self.pctx)
        gids = [p["gid"] for p in self.pads]
        nsum = np.zeros((2, 3))
        for i in range(res.num_deformable_contacts()):
            c = res.deformable_contact_info(i)
            if c.id_A() not in gids:
                continue
            k = gids.index(c.id_A())
            f_cyl = -c.F_Ac_W().translational()  # F_Ac_W acts on the pad (A); the cylinder (B) gets the opposite
            mesh = c.contact_mesh()
            force[k] += f_cyl
            point[k] += np.linalg.norm(f_cyl) * mesh.centroid()
            for j in range(mesh.num_faces()):
                nsum[k] += mesh.area(j) * mesh.face_normal(j)
        mag = np.linalg.norm(force, axis=1)
        with np.errstate(invalid="ignore", divide="ignore"):
            point = np.where(mag[:, None] > 1e-12, point / mag[:, None], np.nan)
        nn = np.linalg.norm(nsum, axis=1)
        for k in range(2):
            if nn[k] > 0:
                self.surface_normal[k] = nsum[k] / nn[k]
        return force, point


def _copy_state(src: FemStage, dst: FemStage):
    dst.plant.SetPositionsAndVelocities(dst.pctx, src.plant.GetPositionsAndVelocities(src.pctx).copy())
    for ps, pd in zip(src.pads, dst.pads):
        q = src.dm.GetPositions(src.pctx, ps["id"]).copy()
        v = src.dm.GetVelocities(src.pctx, ps["id"]).copy()
        dst.dm.SetPositionsAndVelocities(dst.pctx, pd["id"], q, v)


def run_env(task):
    try:
        return _run_env(task)
    except RuntimeError as err:  # no retry at a smaller step: a solver failure is a FEM gate failure (pre-registered)
        hand, mu, rho_mm, contact, time_step, g, direction, delta = task[:8]
        return {"rho_mm": rho_mm, "q0_deg": g["q0_deg"], "x_c_mm": g["x_c_mm"], "direction": direction,
                "pre": {}, "gate0": {"pass": False, "e21": False, "fem": False, "solver_fail": str(err)[:300]},
                "limit": {"event": "solver_fail", "f_limit_n": None}}


def _run_env(task):
    hand, mu, rho_mm, contact, time_step, g, direction, delta, _, opts = task
    t_start = time.time()
    geom = base.finger_geometry(hand)
    qs, th = base.servo_table(geom)
    q_cmd = math.radians(g["q0_deg"] + delta)
    theta_cmd = float(np.interp(q_cmd, qs, th))
    ratio = float(np.interp(q_cmd, qs, np.gradient(th, qs)))
    k_theta, d_theta = base.K_Q / ratio ** 2, base.D_Q / ratio ** 2
    mm = 1e-3
    face = (geom["pads"]["mount_offset_mm"] + geom["pads"]["thickness_mm"]) * mm
    x0 = np.array([g["x_c_mm"] * mm, -(face + rho_mm * mm)])

    s1 = FemStage(hand, mu, rho_mm, contact, time_step, True, k_theta, d_theta)
    s1.plant.GetJointByName("slide_x").set_translation(s1.pctx, x0[0])
    s1.plant.GetJointByName("slide_z").set_translation(s1.pctx, x0[1])
    s1.ctrl.hold_at = np.array([x0[0], x0[1], 0.0])
    s1.sim.Initialize()
    for i in range(40):
        s1.ctrl.theta_cmd = theta_cmd * (i + 1) / 40
        s1.step()
    for _ in range(30):
        s1.step()

    s = FemStage(hand, mu, rho_mm, contact, time_step, False, k_theta, d_theta)
    _copy_state(s1, s)
    s.ctrl.theta_cmd = theta_cmd
    s.sim.Initialize()
    speed = spin = 0.0
    n_qs = int(round(0.5 / base.DT_ENV))
    normals = []
    for k in range(120):
        s.step()
        if k >= 110:
            m_ = s.measure()
            speed = max(speed, 1e3 * float(np.linalg.norm(m_["v"][[0, 2]])))
            spin = max(spin, abs(m_["w"]))
        if k >= 120 - n_qs:
            normals.append(s.measure()["normal"].copy())
    m_ = s.measure()
    pads_ok = bool((m_["normal"] >= base.GATE_N).all())
    still = speed < base.GATE_SPEED_MM_S and spin < base.GATE_SPIN_RAD_S
    ang = math.degrees(math.acos(float(np.clip(m_["n"][0] @ m_["n"][1], -1, 1)))) if pads_ok else float("nan")
    angle_ok = pads_ok and abs(ang - math.degrees(m_["q"])) <= 4.0
    e21_pass = bool(pads_ok and still and angle_ok)

    # FEM sanity at the end of the settle
    chk = s.fem_check()
    attach_ok = max(chk["drift_mm"]) < ATTACH_MM
    invert_ok = min(chk["vol_ratio_min"]) > 0.0
    nrm = np.array(normals)
    with np.errstate(invalid="ignore", divide="ignore"):
        qs_dev = ((nrm.max(0) - nrm.min(0)) / np.maximum(np.abs(nrm.mean(0)), 1e-12)).tolist()
    qs_ok = pads_ok and max(qs_dev) <= QS_FRAC
    surf_angle, cone = [], []
    for k in range(2):
        n_rad = m_["n"][k]  # contact point -> cylinder axis: the force's expected direction on the cylinder
        sn = s.surface_normal[k]
        surf_angle.append(math.degrees(math.acos(float(np.clip(abs(sn @ n_rad), -1, 1))))
                          if np.all(np.isfinite(sn)) and np.any(n_rad) else float("nan"))
        fn = m_["normal"][k]
        ft = float(np.linalg.norm(m_["force"][k] - fn * n_rad))
        cone.append(ft / fn if fn > 0 else float("nan"))
    normal_ok = pads_ok and all(a <= NORMAL_DEG for a in surf_angle) and all(c <= mu * CONE_SLACK for c in cone)
    fem_ok = bool(attach_ok and invert_ok and qs_ok and normal_ok)
    sn_sign = [float(s.surface_normal[k] @ m_["n"][k]) if np.all(np.isfinite(s.surface_normal[k])) else None
               for k in range(2)]
    pre = {"normal_n": m_["normal"].tolist(), "q_deg": math.degrees(m_["q"]), "q_cmd_deg": math.degrees(q_cmd),
           "normal_angle_deg": ang, "centre_mm": (1e3 * m_["c"][[0, 2]]).tolist(), "ratio": ratio,
           "fem": {**chk, "qs_dev": qs_dev, "surface_normal_angle_deg": surf_angle, "surface_normal_dot": sn_sign,
                   "cone_ratio": cone}}
    gate = {"pass": bool(e21_pass and fem_ok), "e21": e21_pass, "fem": fem_ok, "attach": bool(attach_ok),
            "invert": bool(invert_ok), "quasi_static": bool(qs_ok), "normals": bool(normal_ok),
            "pads": bool(pads_ok), "still": bool(still), "angle": bool(angle_ok), "speed_mm_s": float(speed),
            "spin_rad_s": float(spin)}

    d = np.array(base.DIRECTIONS[direction])
    c0 = m_["c"].copy()
    limit = {"event": None, "f_limit_n": None, "mu_eff_geo_at_slip": None, "slip_pad": None, "roll_n": None}
    worst = {"drift_mm": max(chk["drift_mm"]), "vol_ratio_min": min(chk["vol_ratio_min"])}
    if e21_pass and (fem_ok or opts.get("ramp_anyway")):
        steps = int(base.MAX_FORCE_N / (base.RATE_N_S * base.DT_ENV)) + 1
        for i in range(steps):
            f = base.RATE_N_S * base.DT_ENV * (i + 1)
            s.ctrl.load = f * d
            s.step()
            m_ = s.measure()
            disp = 1e3 * float(np.linalg.norm((m_["c"] - c0)[[0, 2]]))
            event = None
            k = int(np.argmax(m_["slip"]))
            if 1e3 * m_["slip"][k] > base.SLIP_MM_S:
                event = "slip"
                fn = m_["normal"][k]
                ft = float(np.linalg.norm(m_["force"][k] - fn * m_["n"][k]))
                limit["mu_eff_geo_at_slip"], limit["slip_pad"] = float(ft / max(abs(fn), 1e-9)), int(k)
            elif (m_["normal"] < base.LOSS_N).any():
                event = "loss"
            elif disp > base.COLLAPSE_MM:
                event = "collapse"
            if limit["roll_n"] is None and disp > base.ROLL_MM and event is None:
                limit["roll_n"] = float(f * base.FINGERS)
            if event or i % 10 == 9:
                c_ = s.fem_check()
                worst["drift_mm"] = max(worst["drift_mm"], max(c_["drift_mm"]))
                worst["vol_ratio_min"] = min(worst["vol_ratio_min"], min(c_["vol_ratio_min"]))
                if worst["drift_mm"] >= ATTACH_MM or worst["vol_ratio_min"] <= 0.0:
                    limit["event"], limit["f_limit_n"] = "fem_fail", None
                    limit["fem_fail_at_n"] = float(f * base.FINGERS)
                    break
            if event:
                limit["event"], limit["f_limit_n"] = event, float(f * base.FINGERS)
                break
    limit["fem_worst"] = worst
    return {"rho_mm": rho_mm, "q0_deg": g["q0_deg"], "x_c_mm": g["x_c_mm"], "direction": direction, "pre": pre,
            "gate0": gate, "limit": limit, "wall_s": time.time() - t_start}


def analyze(tag: str, hands=("mrmid_free", "conv_e25", "U"), out=None) -> dict:
    """E per hand by analyze.error (the e21 rule), plus the pairs' signed bias and O's effect, and the gate pass rates."""
    import analyze as A

    loader = lambda h, m, r: A.load_drake(h, m, "fem", tag, r)
    res = {"tag": tag, "material": MATERIAL, "hands": {}, "gates": {}}
    for hand in hands:
        rel, used = [], []
        e, n = A.error(loader, hand, used, rel)
        d_o, bias = [], []
        for r in A.RADII:  # the same pairs again, for the signed bias and O's effect
            by = {(h, m): {A.key(x): x for x in loader(h, m, r) or []} for h in ("O", hand) for m in A.MU}
            for k in by[("O", A.MU[0])]:
                es = [by[hm].get(k) for hm in by]
                if any(x is None or not x["gate0"]["pass"] or x["limit"]["f_limit_n"] is None for x in es):
                    continue
                f = lambda hm: by[hm][k]["limit"]["f_limit_n"]
                do, dh = f(("O", 2.0)) - f(("O", 1.3)), f((hand, 2.0)) - f((hand, 1.3))
                if abs(do) < 1e-9:
                    continue
                d_o.append(do)
                bias.append((dh - do) / do)
        res["hands"][hand] = {"E": e, "pairs": n, "O_effect_median_n": float(np.median(d_o)) if d_o else None,
                              "bias_median": float(np.median(bias)) if bias else None}
    for hand in ("O",) + tuple(hands):
        for m in A.MU:
            envs = [x for r in A.RADII for x in (loader(hand, m, r) or [])]
            if not envs:
                continue
            g = [x["gate0"] for x in envs]
            res["gates"][f"{hand}_mu{m:g}"] = {
                "runs": len(envs), "gate0_e21": sum(bool(x.get("e21")) for x in g),
                "fem_sanity": sum(bool(x.get("fem")) for x in g),
                "gate0_and_fem": sum(bool(x["pass"]) for x in g),
                "with_limit": sum(bool(x["gate0"]["pass"] and x["limit"]["f_limit_n"] is not None) for x in envs),
                "fem_fail_in_ramp": sum(x["limit"].get("event") == "fem_fail" for x in envs),
                "solver_fail": sum(x["limit"].get("event") == "solver_fail" for x in envs),
                "fails": {k: sum(1 for x in g if x.get("e21") and not x.get(k, True))
                          for k in ("attach", "invert", "quasi_static", "normals")},
                "wall_s_total": float(sum(x.get("wall_s", 0.0) for x in envs))}
    if out:
        Path(out).write_text(json.dumps(res, indent=1))
    return res


def main() -> int:
    global RES_HINT_MM
    p = argparse.ArgumentParser()
    p.add_argument("--hand", nargs="+", default=["O"], help="one or more hands (every hand x mu x radius in one pool)")
    p.add_argument("--mu", type=float, nargs="+", default=[1.3, 2.0])
    p.add_argument("--radius_mm", type=float, nargs="+", default=[15.0])
    p.add_argument("--time_step", type=float, default=TIME_STEP)
    p.add_argument("--delta_deg", type=float, default=5.0)
    p.add_argument("--min_q0", type=float, default=0.0, help="only placements with q0 >= this (deg)")
    p.add_argument("--q0", type=float, nargs="+", default=None, help="only these placements (q0, deg)")
    p.add_argument("--only", type=int, default=None, help="first N placements (after the q0 filters)")
    p.add_argument("--directions", default=",".join(base.DIRECTIONS),
                   help="comma-separated, e.g. --directions=-z,-x (default: all four)")
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--res_mm", type=float, default=RES_HINT_MM)
    p.add_argument("--ramp_anyway", action="store_true", help="probe: ramp even if a FEM gate fails")
    p.add_argument("--tag", default="")
    p.add_argument("--pairable_only", action="store_true",
                   help="only the (radius, placement, direction) keys where O's runs under --tag (both mu) pass Gate 0 "
                        "and have a limit with D(O) != 0: the only keys that can enter E")
    p.add_argument("--analyze", type=Path, default=None, help="no simulation: E per hand from the --tag logs, to this json")
    args = p.parse_args()
    if args.analyze:
        res = analyze(args.tag, out=args.analyze)
        print(json.dumps(res["hands"], indent=1))
        return 0
    RES_HINT_MM = args.res_mm
    MATERIAL["resolution_hint_mm"] = RES_HINT_MM
    MATERIAL["time_step_s"] = args.time_step
    opts = {"task": "limit", "ramp_anyway": args.ramp_anyway, "min_q0": args.min_q0, "material": MATERIAL,
            "gates": {"attach_mm": ATTACH_MM, "qs_frac": QS_FRAC, "normal_deg": NORMAL_DEG, "cone_slack": CONE_SLACK}}
    all_grasps = json.loads(base.GRASPS.read_text())["grasps"]
    pairable = None
    if args.pairable_only:
        import analyze as A
        pairable = set()
        for r in args.radius_mm:
            o = [{A.key(x): x for x in A.load_drake("O", m, "fem", args.tag, r)} for m in A.MU]
            for k, lo in o[0].items():
                hi = o[1].get(k)
                if hi is None or not (lo["gate0"]["pass"] and hi["gate0"]["pass"]):
                    continue
                if lo["limit"]["f_limit_n"] is None or hi["limit"]["f_limit_n"] is None:
                    continue
                if abs(hi["limit"]["f_limit_n"] - lo["limit"]["f_limit_n"]) >= 1e-9:
                    pairable.add(k)
    groups, tasks = {}, []
    for hand in args.hand:
        for mu in args.mu:
            for r in args.radius_mm:
                grasps = [g for g in all_grasps if g["rho_mm"] == r and g["q0_deg"] >= args.min_q0
                          and (args.q0 is None or g["q0_deg"] in args.q0)][: args.only]
                for g in grasps:
                    for d in args.directions.split(","):
                        if pairable is not None and (r, g["q0_deg"], round(float(g["x_c_mm"]), 3), d) not in pairable:
                            continue
                        groups.setdefault((hand, mu, r), []).append(len(tasks))
                        tasks.append((hand, mu, r, "fem", args.time_step, g, d, args.delta_deg, None, opts))
    # longest first: the +x pulls usually ramp to the cap
    order = sorted(range(len(tasks)), key=lambda i: tasks[i][6] != "+x")
    t0 = time.time()
    envs = [None] * len(tasks)
    with Pool(args.workers, initializer=_init, initargs=(RES_HINT_MM,)) as pool:
        for n, (i, e) in enumerate(pool.imap_unordered(_indexed, [(i, tasks[i]) for i in order], chunksize=1)):
            envs[i] = e
            if (n + 1) % 20 == 0:
                print(f"  {n + 1}/{len(tasks)} runs, {time.time() - t0:.0f} s", flush=True)
    base.OUT.mkdir(exist_ok=True)
    for (hand, mu, r), idx in groups.items():
        es = [envs[i] for i in idx]
        ok = [e for e in es if e["gate0"]["pass"]]
        e21 = [e for e in es if e["gate0"].get("e21")]
        print(f"{hand} mu {mu} r {r} fem: Gate 0 passed {len(ok)}/{len(es)} (e21 Gate 0 {len(e21)})", flush=True)
        name = f"dk_{hand}_mu{mu:g}_fem{('-' + args.tag) if args.tag else ''}_r{r:g}.json"
        (base.OUT / name).write_text(json.dumps({"hand": hand, "mu": mu, "contact": "fem",
                                                 "time_step": args.time_step, "delta_deg": args.delta_deg,
                                                 "material": MATERIAL, "opts": opts,
                                                 "wall_s": float(sum(e.get("wall_s", 0.0) for e in es)),
                                                 "envs": es}))
    print(f"all: {len(tasks)} runs in {time.time() - t0:.0f} s")
    return 0


def _indexed(it):
    i, task = it
    return i, run_env(task)


def _init(res_mm):
    global RES_HINT_MM
    RES_HINT_MM = res_mm


if __name__ == "__main__":
    raise SystemExit(main())
