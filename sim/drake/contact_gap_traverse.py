"""Stay in Touch, Phase I: a cylinder pressed onto an extended finger's palmar side and dragged across the gap between
the proximal and distal pads (experimental; docs/experimental/stay_in_touch/phase1_contact_benchmark.md).

Scene (planar, q = 0): two pads (boxes, PAD_L long, 20 mm wide, PAD_T thick, faces at z = 0) separated by a gap G, on
a rigid link floor at depth D below the faces (the joint region an object meets in the gap). A cylinder of radius rho
(axis along y) rides a carriage: x is driven along a ramp x_d(t) at speed v through a stiff PD (its force is the pull
force), z carries a constant load F into the pads (light damping), and the cylinder either spins freely ('roll') or
not ('slide'). Contact models: point (two_pad_drake.py's pad stiffness), hydroelastic (its pad modulus) and FEM pads
(two_pad_fem.py's silicone; the reference). Friction mu on every pair.

The rigid-geometry reference is analytic: the centre height of a rigid cylinder resting on the two pad edges (and on the
floor if the gap is wide enough): z_rig(x).

Per run: the centre's height against z_rig along x (excess sink = how far below the rigid-geometry path the cylinder
goes, beyond the face-centre sink measured on the pad's face), the peak pull force, the contact-force direction jumps,
the peak contact force against F (impulse spikes), trapped (the carriage lags its target by more than 5 mm at the end
or the cylinder ends below the floor), and the wall time.

    uv run python contact_gap_traverse.py --models point hydro --gaps 2 5 8 12 24 --modes roll slide --workers 4
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import two_pad_drake as T

MM = 1e-3
PAD_L, PAD_W, PAD_T = 20.0, 20.0, 3.0  # mm
LOAD_N = 1.0
SPEED = 20.0  # mm/s
X_SPAN = 14.0  # mm either side of the gap's centre... measured from the pad edges (start/end on the faces)
KP_X, KD_X = 2.0e3, 40.0
D_Z = 20.0
MASS = 0.03
FEM_RES_MM = 1.0


def z_rigid(x: np.ndarray, gap: float, rho: float, floor: float) -> np.ndarray:
    """The centre height (mm, above the pad faces) of a rigid cylinder resting on two coplanar pad faces with a gap
    [-gap/2, gap/2] and a floor at -floor: the highest support among the faces, the two edges and the floor."""
    out = []
    for xc in x:
        z = -np.inf
        for lo, hi in ((-np.inf, -gap / 2), (gap / 2, np.inf)):  # the faces
            if lo <= xc <= hi:
                z = max(z, rho)
        for ex in (-gap / 2, gap / 2):  # the edges (corners at z = 0)
            dx = abs(xc - ex)
            if dx < rho:
                z = max(z, math.sqrt(rho ** 2 - dx ** 2))
        z = max(z, rho - floor)  # the floor
        out.append(z)
    return np.array(out)


def run(task) -> dict:
    model, gap, rho, mode, mu, dt, floor, load, speed, shape, edge_r = task
    from pydrake.common import MemoryFile
    from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial, AddRigidHydroelasticProperties,
                                  Box, Cylinder, GeometryInstance, InMemoryMesh, Mesh, ProximityProperties)
    from pydrake.math import RigidTransform, RotationMatrix
    from pydrake.multibody.fem import DeformableBodyConfig, MaterialModel
    from pydrake.multibody.plant import (AddMultibodyPlantSceneGraph, ContactModel, CoulombFriction,
                                         DiscreteContactApproximation)
    from pydrake.multibody.tree import PdControllerGains, PrismaticJoint, RevoluteJoint, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    import two_pad_fem as F

    t0 = time.time()
    b = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(b, dt)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    plant.set_contact_model(ContactModel.kHydroelasticWithFallback if model == "hydro" else ContactModel.kPoint)
    fr = CoulombFriction(mu, mu)

    def props(kind):
        pr = ProximityProperties()
        if model == "hydro" and kind == "pad":
            AddCompliantHydroelasticProperties(resolution_hint=2 * MM, properties=pr,
                                               hydroelastic_modulus=T.MODULUS_PA / T.PAD_REFERENCE_M * PAD_T * MM / 2)
        elif model in ("hydro", "fem"):
            AddRigidHydroelasticProperties(resolution_hint=0.5 * MM, properties=pr)
        if model == "point":
            AddContactMaterial(point_stiffness=T.POINT_STIFFNESS if kind == "pad" else 1e8, friction=fr, properties=pr)
        else:
            AddContactMaterial(friction=fr, properties=pr)
        return pr

    w = plant.world_body()
    cx = [-(gap / 2 + PAD_L / 2), gap / 2 + PAD_L / 2]
    if model == "fem":
        cfg = DeformableBodyConfig()
        cfg.set_youngs_modulus(F.YOUNG_PA)
        cfg.set_poissons_ratio(F.POISSON)
        cfg.set_mass_density(F.DENSITY)
        cfg.set_stiffness_damping_coefficient(F.BETA_S)
        cfg.set_mass_damping_coefficient(0.0)
        cfg.set_material_model(MaterialModel.kLinearCorotated)
        dm = plant.mutable_deformable_model()
        for i, c in enumerate(cx):
            vtk = F.box_tet_vtk((PAD_L * MM, PAD_W * MM, PAD_T * MM), FEM_RES_MM * MM)
            gi = GeometryInstance(RigidTransform([c * MM, 0, -PAD_T / 2 * MM]),
                                  Mesh(InMemoryMesh(mesh_file=MemoryFile(vtk, ".vtk", f"pad{i}"))), f"pad{i}")
            pp = ProximityProperties()
            AddContactMaterial(friction=fr, properties=pp)
            gi.set_proximity_properties(pp)
            bid = dm.RegisterDeformableBody(gi, cfg, FEM_RES_MM * MM)
            dm.SetWallBoundaryCondition(bid, np.array([0.0, 0.0, -PAD_T * MM - 5e-5]), np.array([0.0, 0.0, -1.0]))
    else:
        for i, c in enumerate(cx):
            r = min(edge_r, PAD_T)
            if r <= 0:
                plant.RegisterCollisionGeometry(w, RigidTransform([c * MM, 0, -PAD_T / 2 * MM]),
                                                Box(PAD_L * MM, PAD_W * MM, PAD_T * MM), f"pad{i}", props("pad"))
                continue
            # a pad with its gap-side edge rounded by r: the box short of the edge by r, a strip below the round, and
            # a cylinder of radius r along y at the edge
            sgn = 1.0 if c < 0 else -1.0  # the gap side of pad i is +x for the left pad
            e = c + sgn * PAD_L / 2  # the edge's x
            plant.RegisterCollisionGeometry(w, RigidTransform([(c - sgn * r / 2) * MM, 0, -PAD_T / 2 * MM]),
                                            Box((PAD_L - r) * MM, PAD_W * MM, PAD_T * MM), f"pad{i}", props("pad"))
            if PAD_T - r > 1e-6:
                plant.RegisterCollisionGeometry(w, RigidTransform([(e - sgn * r / 2) * MM, 0, -(r + PAD_T) / 2 * MM]),
                                                Box(r * MM, PAD_W * MM, (PAD_T - r) * MM), f"pad{i}s", props("pad"))
            plant.RegisterCollisionGeometry(w, RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2),
                                                              [(e - sgn * r) * MM, 0, -r * MM]),
                                            Cylinder(r * MM, PAD_W * MM), f"pad{i}r", props("pad"))
    # the link floor in the gap (rigid; 2 mm thick, as wide as the gap plus the pads' bases)
    plant.RegisterCollisionGeometry(w, RigidTransform([0, 0, -(floor + 1.0) * MM]),
                                    Box((gap + 2 * PAD_L) * MM, PAD_W * MM, 2.0 * MM), "floor", props("link"))

    tiny = SpatialInertia(1e-3, np.zeros(3), UnitInertia.SolidSphere(0.005))
    carx, carz = plant.AddRigidBody("cx", tiny), plant.AddRigidBody("cz", tiny)
    cyl = plant.AddRigidBody("cyl", SpatialInertia(MASS, np.zeros(3),
                                                   UnitInertia.SolidCylinder(rho * MM, 0.04, [0, 1, 0])))
    jx = plant.AddJoint(PrismaticJoint("x", plant.world_frame(), carx.body_frame(), [1, 0, 0]))
    jz = plant.AddJoint(PrismaticJoint("z", carx.body_frame(), carz.body_frame(), [0, 0, 1], damping=D_Z))
    if mode == "roll":
        plant.AddJoint(RevoluteJoint("spin", carz.body_frame(), cyl.body_frame(), [0, 1, 0], damping=1e-5))
    else:
        plant.WeldFrames(carz.body_frame(), cyl.body_frame())
    plant.AddJointActuator("x", jx).set_controller_gains(PdControllerGains(p=KP_X, d=KD_X))
    plant.AddJointActuator("z", jz)
    if shape == "prism":  # policy_transfer.py's fix: a 128-sided convex prism instead of the smooth cylinder
        cyl_shape = _prism(rho * MM, 0.04, 128)
    else:
        cyl_shape = Cylinder(rho * MM, 0.04)
    plant.RegisterCollisionGeometry(cyl, RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2)),
                                    cyl_shape, "cyl", props("obj"))
    plant.Finalize()
    plant.mutable_gravity_field().set_gravity_vector(np.zeros(3))
    d = b.Build()
    sim = Simulator(d)
    ctx = sim.get_mutable_context()
    pctx = plant.GetMyMutableContextFromRoot(ctx)
    x0, x1 = -(gap / 2 + X_SPAN), gap / 2 + X_SPAN
    jx.set_translation(pctx, x0 * MM)
    jz.set_translation(pctx, rho * MM)  # touching the face
    settle = 0.3
    t_end = settle + (x1 - x0) / speed + 0.3

    act_u = plant.get_actuation_input_port()
    des = plant.get_desired_state_input_port(plant.GetModelInstanceByName("DefaultModelInstance"))

    def xd(t):
        return x0 + speed * max(0.0, min(t - settle, (x1 - x0) / speed))

    rows = []
    step = 2 * dt if model == "fem" else 1e-3
    t = 0.0
    out = {"model": model, "gap": gap, "rho": rho, "mode": mode, "mu": mu, "dt": dt, "floor": floor, "load": load,
           "speed": speed, "shape": shape, "edge_r": edge_r}
    try:
        while t < t_end - 1e-12:
            t = min(t + step, t_end)
            moving = settle < t < settle + (x1 - x0) / speed
            des.FixValue(pctx, [xd(t) * MM, 0.0, speed * MM if moving else 0.0, 0.0])  # z has no gains: unused
            act_u.FixValue(pctx, [0.0, -load])
            sim.AdvanceTo(t)
            x, z = jx.get_translation(pctx) / MM, jz.get_translation(pctx) / MM
            vx = jx.get_translation_rate(pctx)
            pull = KP_X * (xd(t) - x) * MM + KD_X * ((speed * MM if moving else 0.0) - vx)
            f = contact_force(plant, pctx, cyl)
            rows.append((t, x, z, pull, *f))
    except Exception as e:  # noqa: BLE001
        out["error"] = str(e)[:300]
    out["sec"] = time.time() - t0
    if len(rows) < 10 or not any(r[0] > 0.3 + 0.5 for r in rows):
        return out
    a = np.array(rows)
    out["series"] = a[::5].round(5).tolist()
    mv = (a[:, 0] > settle)
    xs, zs = a[mv, 1], a[mv, 2]
    zr = z_rigid(xs, gap, rho, floor)
    face = (np.abs(xs) > gap / 2 + rho) & (np.abs(xs) < gap / 2 + X_SPAN - 1)
    sink_face = float(np.median(zr[face] - zs[face])) if face.any() else float("nan")
    excess = zr - zs - sink_face
    fmag = np.hypot(a[mv, 4], a[mv, 6])
    out.update({"sink_face_mm": sink_face, "excess_max_mm": float(excess.max()),
                "excess_p95_mm": float(np.percentile(excess, 95)),
                "pull_peak_n": float(np.abs(a[mv, 3]).max()), "pull_face_n": float(np.median(np.abs(a[mv, 3][face])))
                if face.any() else float("nan"),
                "fmax_over_load": float(fmag.max() / load),
                "lag_end_mm": float(xd(t_end) - a[-1, 1]), "z_end_mm": float(a[-1, 2]),
                "trapped": bool(xd(t_end) - a[-1, 1] > 5.0 or a[-1, 2] < rho - floor - 0.5)})
    return out


def _prism(r: float, length: float, sides: int):
    """A convex prism about z (sides vertices on the circle of radius r), as a Drake Convex from an in-memory OBJ."""
    from pydrake.common import MemoryFile
    from pydrake.geometry import Convex, InMemoryMesh
    ang = np.arange(sides) * 2 * math.pi / sides
    v = [f"v {r * math.cos(a):.9g} {r * math.sin(a):.9g} {z:.9g}" for z in (-length / 2, length / 2) for a in ang]
    f = [f"f {i + 1} {(i + 1) % sides + 1} {(i + 1) % sides + 1 + sides} {i + 1 + sides}" for i in range(sides)]
    f += ["f " + " ".join(str(i + 1) for i in reversed(range(sides))), "f " + " ".join(str(i + 1 + sides) for i in range(sides))]
    return Convex(InMemoryMesh(mesh_file=MemoryFile("\n".join(v + f) + "\n", ".obj", "prism")))


def contact_force(plant, pctx, body) -> tuple[float, float, float]:
    """The total contact force on the body (world frame, N)."""
    res = plant.get_contact_results_output_port().Eval(pctx)
    f = np.zeros(3)
    bi = body.index()
    for i in range(res.num_point_pair_contacts()):
        c = res.point_pair_contact_info(i)
        if c.bodyB_index() == bi:
            f += c.contact_force()
        elif c.bodyA_index() == bi:
            f -= c.contact_force()
    for i in range(res.num_hydroelastic_contacts()):
        c = res.hydroelastic_contact_info(i)
        fi = np.asarray(c.F_Ac_W().translational())
        # F_Ac_W acts on the geometry M's body; find which side the cylinder is
        inspector = plant.get_geometry_query_input_port().Eval(pctx).inspector()
        m_body = plant.GetBodyFromFrameId(inspector.GetFrameId(c.contact_surface().id_M()))
        f += fi if m_body.index() == bi else -fi
    for i in range(res.num_deformable_contacts()):
        c = res.deformable_contact_info(i)
        f -= np.asarray(c.F_Ac_W().translational())  # on the deformable A; the rigid body gets the opposite
    return float(f[0]), float(f[1]), float(f[2])


_INSPECTOR = {}


def _inspector(plant, pctx):
    if "i" not in _INSPECTOR:
        sg_port = plant.get_geometry_query_input_port()
        _INSPECTOR["i"] = sg_port.Eval(pctx).inspector()
    return _INSPECTOR["i"]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="+", default=["point", "hydro"])
    ap.add_argument("--gaps", type=float, nargs="+", default=[2.0, 5.0, 8.0, 12.0, 24.0])
    ap.add_argument("--rhos", type=float, nargs="+", default=[10.0])
    ap.add_argument("--modes", nargs="+", default=["roll", "slide"])
    ap.add_argument("--mus", type=float, nargs="+", default=[0.5])
    ap.add_argument("--dts", type=float, nargs="+", default=[1e-3])
    ap.add_argument("--floors", type=float, nargs="+", default=[6.0])
    ap.add_argument("--loads", type=float, nargs="+", default=[LOAD_N])
    ap.add_argument("--speeds", type=float, nargs="+", default=[SPEED])
    ap.add_argument("--shapes", nargs="+", default=["cyl"])
    ap.add_argument("--edge_rs", type=float, nargs="+", default=[0.0])
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", type=Path, default=Path("logs/sit_gap_traverse.json"))
    args = ap.parse_args()
    tasks = list(itertools.product(args.models, args.gaps, args.rhos, args.modes, args.mus, args.dts, args.floors,
                                   args.loads, args.speeds, args.shapes, args.edge_rs))
    print(f"{len(tasks)} runs", flush=True)
    rows = []
    with Pool(args.workers) as pool:
        for r in pool.imap_unordered(run, tasks):
            rows.append(r)
            key = (f"{r['model']:5s} {r['shape']:5s} r_e {r['edge_r']:3.1f} G {r['gap']:4.1f} rho {r['rho']:4.1f} "
                   f"{r['mode']:5s} mu {r['mu']} dt {r['dt']:.0e} F {r['load']}")
            if "excess_max_mm" in r and "error" not in r:
                print(f"{key} | face sink {r['sink_face_mm']:5.2f} excess max {r['excess_max_mm']:5.2f} p95 "
                      f"{r['excess_p95_mm']:5.2f} mm | pull peak {r['pull_peak_n']:5.2f} (face {r['pull_face_n']:4.2f}) N"
                      f" | |F|max/F {r['fmax_over_load']:5.2f} | {'TRAPPED' if r['trapped'] else 'ok'}"
                      f" ({r['sec']:.0f} s){'  ERR ' + r['error'][:80] if 'error' in r else ''}", flush=True)
            else:
                print(f"{key} | ERROR {r.get('error')}", flush=True)
    args.out.parent.mkdir(exist_ok=True)
    args.out.write_text(json.dumps(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
