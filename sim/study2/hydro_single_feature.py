"""SiT co-design B5 / Track A: one surface feature pressed by a rigid plate, Newton and Drake hydroelastic against the
ideal pressure field, to settle the W / bump reference (findings F10).

Feature: one bump sphere (R 1.5 mm) or one W crest hull, from the pad SSoT (``collision_shapes``), compliant with a
pressure-per-depth k = 1e9 Pa/m (p = k x distance to the feature's surface: Newton's ``kh`` field; Drake: E = k x the
shape's inscribed depth, ``scenes.drake_pad``). A rigid plate (30 g + load) presses it with F per feature; depth = how
far the plate's face is below the feature's top.

Ideal field: p(x) = k * dist(x, boundary) inside the feature; the force at depth d is the integral of p over the
plate's plane cut through the feature, computed numerically (sphere: closed form). Each engine's depth is compared
with the ideal depth at the same force.

Newton: SDF max resolution 64 with narrow band +-6 mm (the Study 2 scenes), and finer bands/resolutions; one world on
the GPU. Drake: SAP, 1 ms, resolution hint 0.5 / 0.25 mm.

    uv run python study2/hydro_single_feature.py out.json
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq
from scipy.spatial import ConvexHull

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401

MM = 1e-3
K = 1.0e9
FORCES = (0.02, 0.05, 0.1, 0.2, 0.5)


def feature(kind):
    from core.contact_surface import collision_shapes, pad
    shapes = collision_shapes(pad("bump" if kind == "sphere" else "W"))
    s = [x for x in shapes if x.kind == ("sphere" if kind == "sphere" else "hull")][0]
    if kind == "sphere":
        return s, None
    v = np.asarray(s.vertices, float)
    return s, v


def ideal_force(kind, d, s, v):
    """Force [N] at plate depth d [m] below the feature's top, for p = K * dist to boundary."""
    if kind == "sphere":
        R = s.size[0]; h = R - d  # plane at height h above the centre
        a = np.sqrt(max(R * R - h * h, 0.0)); ss = np.linspace(0, a, 400)
        p = K * (R - np.sqrt(h * h + ss ** 2)); return float(np.trapezoid(p * 2 * np.pi * ss, ss))
    eq = ConvexHull(v).equations; top = v[:, 2].max(); z = top - d
    xs = np.linspace(v[:, 0].min(), v[:, 0].max(), 161); ys = np.linspace(v[:, 1].min(), v[:, 1].max(), 161)
    X, Y = np.meshgrid(xs, ys); P = np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1)
    dist = -(P @ eq[:, :3].T + eq[:, 3]).max(1)  # >0 inside: distance to the nearest face plane
    p = K * np.clip(dist, 0, None)
    return float(p.sum() * (xs[1] - xs[0]) * (ys[1] - ys[0]))


def ideal_depth(kind, F, s, v):
    top = s.size[0] if kind == "sphere" else (v[:, 2].max() - v[:, 2].min())
    hi = 0.99 * top if kind == "sphere" else 0.5 * top  # the crest hull reaches 0.8 mm into the base: bracket within the exposed relief
    return brentq(lambda d: ideal_force(kind, d, s, v) - F, 1e-9, hi)


def drake_depth(kind, F, res):
    from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial, AddRigidHydroelasticProperties, Box, Convex,
                                  ProximityProperties, Sphere)
    from pydrake.math import RigidTransform
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PrismaticJoint, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder
    from scenes.drake_pad import shape_depth
    s, v = feature(kind)
    builder = DiagramBuilder(); plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=1e-3)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    pr = ProximityProperties(); AddCompliantHydroelasticProperties(resolution_hint=res, hydroelastic_modulus=K * shape_depth(s), properties=pr)
    AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr)
    if kind == "sphere":
        geo = Sphere(s.size[0]); top = s.size[0]
    else:
        geo = Convex(np.asfortranarray(v.T), "crest"); top = v[:, 2].max()
    plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform(), geo, "feat", pr)
    plate = plant.AddRigidBody("plate", SpatialInertia(0.03, np.zeros(3), UnitInertia.SolidBox(0.01, 0.01, 0.002)))
    jz = plant.AddJoint(PrismaticJoint("z", plant.world_frame(), plate.body_frame(), [0, 0, 1], damping=0.5)); plant.AddJointActuator("f", jz)
    pr2 = ProximityProperties(); AddRigidHydroelasticProperties(resolution_hint=1e-3, properties=pr2); AddContactMaterial(friction=CoulombFriction(0.5, 0.5), properties=pr2)
    plant.RegisterCollisionGeometry(plate, RigidTransform([0, 0, 0.001]), Box(0.01, 0.01, 0.002), "plate", pr2)
    plant.Finalize(); d = builder.Build(); sim = Simulator(d); ctx = sim.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(ctx)
    jz.set_translation(pc, top + 0.02 * MM)
    plant.get_actuation_input_port().FixValue(pc, np.array([-(F - 0.03 * 9.81)]))
    zs = []
    for k in range(400):
        sim.AdvanceTo((k + 1) * 1e-3)
        if k >= 350:
            zs.append(jz.get_translation(pc))
    return float(top - np.mean(zs))


def newton_depth(kind, F, res, band):
    import newton
    import warp as wp
    from scipy.spatial import ConvexHull as CH
    from newton.geometry import HydroelasticSDF
    s, v = feature(kind)
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    def cfg(kind_, mesh=False):
        c = newton.ModelBuilder.ShapeConfig(mu=0.5, margin=0.0, gap=0.0005, density=1.0); c.is_hydroelastic = True
        c.kh = K if kind_ == "feat" else 1e11
        if not mesh:
            c.sdf_max_resolution = res if kind_ == "feat" else 64; c.sdf_narrow_band_range = (-band, band) if kind_ == "feat" else (-0.002, 0.002)
        return c
    if kind == "sphere":
        b.add_shape_sphere(-1, radius=s.size[0], cfg=cfg("feat")); top = s.size[0]
    else:
        m = newton.Mesh(v.astype(np.float32), CH(v).simplices.astype(np.int32).ravel())
        m.build_sdf(max_resolution=res, narrow_band_range=(-band, band), margin=min(band, 0.005))
        b.add_shape_convex_hull(-1, mesh=m, cfg=cfg("feat", mesh=True)); top = v[:, 2].max()
    mass = F / 9.81
    body = b.add_body(xform=wp.transform((0.0, 0.0, top + 0.001 + 0.02 * MM), wp.quat_identity()))
    b.add_shape_box(body, hx=0.005, hy=0.005, hz=0.001, cfg=cfg("plate"))
    b.body_mass[body] = mass; b.body_inv_mass[body] = 1 / mass
    b.body_inertia[body] = wp.mat33(10, 0, 0, 0, 10, 0, 0, 0, 10); b.body_inv_inertia[body] = wp.mat33(0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1)
    model = b.finalize()
    pipe = newton.CollisionPipeline(model, sdf_hydroelastic_config=HydroelasticSDF.Config())
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic",
                                         iterations=20, ls_iterations=50, impratio=10.0, njmax=600, nconmax=300)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts(); zs = []
    for k in range(1200):
        pipe.collide(s0, con); solver.step(s0, s1, ctl, con, 1 / 960); s0, s1 = s1, s0
        if k >= 1100:
            zs.append(float(s0.body_q.numpy()[0][2]))
    return float(top - (np.mean(zs) - 0.001))


def main():
    path = Path(sys.argv[1]); kinds = sys.argv[2].split(",") if len(sys.argv) > 2 else ["sphere", "crest"]
    out = json.loads(path.read_text()) if path.exists() else {}
    out["_meta"] = {"k_Pa_per_m": K, "forces_N": FORCES, "script": "sim/study2/hydro_single_feature.py"}
    for kind in kinds:
        s, v = feature(kind)
        ideal = [ideal_depth(kind, F, s, v) / MM for F in FORCES]
        out[f"{kind}|ideal"] = ideal
        print(f"{kind:6s} ideal           " + " ".join(f"{x:.3f}" for x in ideal), flush=True)
        for res in (0.5e-3, 0.25e-3):
            r = [drake_depth(kind, F, res) / MM for F in FORCES]; out[f"{kind}|drake|res{res * 1e3:g}"] = r
            print(f"{kind:6s} drake res {res * 1e3:.2f}  " + " ".join(f"{x:.3f}" for x in r), flush=True)
            path.write_text(json.dumps(out, indent=1))
        for res, band in ((64, 0.006), (64, 0.001), (128, 0.001), (32, 0.001)):
            try:
                r = [newton_depth(kind, F, res, band) / MM for F in FORCES]
            except Exception as e:  # noqa: BLE001
                r = f"{type(e).__name__}: {str(e)[:200]}"
            out[f"{kind}|newton|res{res}|band{band * 1e3:g}"] = r
            print(f"{kind:6s} newton {res} ±{band * 1e3:g}mm " + (" ".join(f"{x:.3f}" for x in r) if isinstance(r, list) else r), flush=True)
            path.write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
