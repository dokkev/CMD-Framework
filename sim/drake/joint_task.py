"""Stay in Touch: a scripted task over the joint in Drake, the realistic reference for rigid contact (point contact,
SAP; pads and bridge at the pads' contact stiffness, the rigid joint structure and the object at JOINT_RIGID_K with
SAP's near-rigid threshold off, so rigid parts stop the object within micrometres).

The finger flexes 0 -> 60 -> 0 deg in 2 s (joint_kin.q_of_t); the moving bodies of the joint region (the distal
phalanx with its pad, link and pin housing; the bar; the bridge capsules) are on x / z / rotation joints driven to
joint_kin's poses by implicit PD at servo stiffness (SAP), so a pinched object loads them instead of being crushed. The object (frictionless, x on a moving spring set point, pushed down by F) is squeezed at a placement or swept
across the joint during the flexion (joint_kin.SCENARIOS). Logged every 5 ms: t, q, set point, x, z, spring force,
force on rigid parts, and the object's speed.

    uv run python joint_task.py [--designs ...] [--workers 3]
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

import joint_geometry as J
import joint_kin as K

MM = 1e-3
DT = 1e-3
K_T, D_N, D_T, MASS = 1.0e4, 20.0, 40.0, 0.03
PAD_K = 1.0e4  # N/m: the training pads' effective stiffness in MJWarp (0.59 mm at 5 N, relaxation), so only the rigid parts differ
RIGID_K = 1e7
DEBUG = bool(__import__('os').environ.get('JOINT_TASK_DEBUG'))
# the moving bodies are held like servo-driven links (Isaac Lab's XM335: K_q 5 N m/rad, D_q 0.08 N m s/rad, armature
# 0.0031 kg m^2), reflected to a 20 mm lever for translation; the commanded motion is joint_kin's (velocity fed forward)
LEVER = 0.02
ARM, KQ, DQ = 0.0031, 5.0, 0.08
BODY_MASS, BODY_I = ARM / LEVER ** 2, ARM
KP_T, KD_T, KP_R, KD_R = KQ / LEVER ** 2, DQ / LEVER ** 2, KQ, DQ


def _rect(quad, tol=1e-6):
    """(centre, half x, half z, angle) if the quadrilateral is a rectangle, else None."""
    q = np.asarray(quad, float)
    e = [q[(i + 1) % 4] - q[i] for i in range(4)]
    if any(abs(np.dot(e[i], e[(i + 1) % 4])) > tol * np.linalg.norm(e[i]) * np.linalg.norm(e[(i + 1) % 4]) + 1e-9
           for i in range(4)):
        return None
    ang = math.atan2(e[0][1], e[0][0])
    return q.mean(0), np.linalg.norm(e[0]) / 2, np.linalg.norm(e[1]) / 2, ang


def run(task):
    design, obj, scen, force = task
    from pydrake.common import MemoryFile
    from pydrake.geometry import AddContactMaterial, Box, Capsule, Convex, Cylinder, InMemoryMesh, ProximityProperties, Sphere
    from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
    from pydrake.multibody.plant import AddMultibodyPlantSceneGraph, ContactModel, CoulombFriction, DiscreteContactApproximation
    from pydrake.multibody.tree import PdControllerGains, PrismaticJoint, RevoluteJoint, SpatialInertia, UnitInertia
    from pydrake.systems.analysis import Simulator
    from pydrake.systems.framework import DiagramBuilder

    from joint_press import _convex_obj

    t0 = time.time()
    b = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(b, DT)
    plant.set_discrete_contact_approximation(DiscreteContactApproximation.kSap)
    plant.set_sap_near_rigid_threshold(0.0)
    plant.set_contact_model(ContactModel.kPoint)
    nofric = CoulombFriction(0.0, 0.0)

    def props(k):
        pr = ProximityProperties()
        AddContactMaterial(point_stiffness=k, friction=nofric, properties=pr)
        return pr

    W_ = plant.world_body()
    hand = plant.AddModelInstance("hand")
    from pydrake.multibody.tree import UnitInertia as UI
    small = SpatialInertia(1e-3, np.zeros(3), UnitInertia.SolidSphere(0.01))
    bodies = {"world": W_}
    joints = {}
    for bn in K.moving_bodies(design):
        body = plant.AddRigidBody(bn, hand, SpatialInertia(BODY_MASS, np.zeros(3),
                                                           UI(BODY_I / BODY_MASS, BODY_I / BODY_MASS, BODY_I / BODY_MASS)))
        cx = plant.AddRigidBody(bn + "_cx", hand, small)
        cz = plant.AddRigidBody(bn + "_cz", hand, small)
        jx = plant.AddJoint(PrismaticJoint(bn + "_x", W_.body_frame(), cx.body_frame(), [1, 0, 0]))
        jz = plant.AddJoint(PrismaticJoint(bn + "_z", cx.body_frame(), cz.body_frame(), [0, 0, 1]))
        jr = plant.AddJoint(RevoluteJoint(bn + "_r", cz.body_frame(), body.body_frame(), [0, 1, 0]))
        for j_, (kp, kd) in zip((jx, jz, jr), ((KP_T, KD_T), (KP_T, KD_T), (KP_R, KD_R))):
            plant.AddJointActuator(j_.name(), j_).set_controller_gains(PdControllerGains(p=kp, d=kd))
        bodies[bn], joints[bn] = body, (jx, jz, jr)
    for name, kind, bn, shape in K.parts(design):
        k = RIGID_K if kind == "rigid" else PAD_K
        if shape[0] == "quad" and _rect(shape[1]) is not None:  # rectangles as boxes: exact point contact at corners
            c, hx, hz, ang = _rect(shape[1])
            geom, X = Box(2 * hx * MM, J.W * MM, 2 * hz * MM), RigidTransform(RotationMatrix.MakeYRotation(-ang),
                                                                             [c[0] * MM, 0, c[1] * MM])
        elif shape[0] == "quad":
            geom, X = Convex(InMemoryMesh(mesh_file=MemoryFile(_convex_obj(shape[1]), ".obj", name))), RigidTransform()
        elif shape[0] == "circle":
            c = shape[2]
            geom, X = Cylinder(shape[1] * MM, J.W * MM), RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2),
                                                                         [c[0] * MM, 0, c[1] * MM])
        elif shape[0] == "box":
            geom, X = Box(2 * shape[1][0] * MM, J.W * MM, 2 * shape[1][1] * MM), RigidTransform()
        else:
            geom, X = Capsule(shape[1] * MM, 2 * shape[2] * MM), RigidTransform(RotationMatrix.MakeYRotation(math.pi / 2))
        plant.RegisterCollisionGeometry(bodies[bn], X, geom, name, props(k))
    order = list(joints)
    from pydrake.geometry import CollisionFilterDeclaration, GeometrySet
    hand_geoms = [g for bn in bodies.values() for g in plant.GetCollisionGeometriesForBody(bn)]
    sg.collision_filter_manager().Apply(CollisionFilterDeclaration().ExcludeWithin(GeometrySet(hand_geoms)))
    # object
    tiny = SpatialInertia(1e-3, np.zeros(3), UnitInertia.SolidSphere(0.005))
    objm = plant.AddModelInstance("object")
    carriage = plant.AddRigidBody("carriage", objm, tiny)
    ob = plant.AddRigidBody("obj", objm, SpatialInertia(MASS, np.zeros(3), UnitInertia.SolidSphere(0.01)))
    jt = plant.AddJoint(PrismaticJoint("t", W_.body_frame(), carriage.body_frame(), [1, 0, 0], damping=D_T))
    jn = plant.AddJoint(PrismaticJoint("n", carriage.body_frame(), ob.body_frame(), [0, 0, 1], damping=D_N))
    plant.AddJointActuator("slide", jt).set_controller_gains(PdControllerGains(p=K_T, d=D_T))
    plant.AddJointActuator("push", jn)
    if obj == "sphere":
        shape, Xg = Sphere(J.OBJECTS[obj] * MM), RigidTransform()
    elif obj in ("cylinder", "bar"):
        shape, Xg = Cylinder(J.OBJECTS[obj] * MM, 0.04), RigidTransform(RotationMatrix.MakeXRotation(math.pi / 2))
    else:
        s = J.OBJECTS[obj] * MM
        shape, Xg = Box(s, s, s), RigidTransform(RollPitchYaw(0.0, math.pi / 4, 0.0), [0, 0, 0])
    plant.RegisterCollisionGeometry(ob, Xg, shape, "obj", props(RIGID_K))
    plant.Finalize()
    plant.mutable_gravity_field().set_gravity_vector(np.zeros(3))
    sim = Simulator(b.Build())
    ctx = sim.get_mutable_context()
    pc = plant.GetMyMutableContextFromRoot(ctx)
    S0 = K.section_at(design, 0)
    x0, _ = K.rest_of_t(design, scen, 0.0)
    z0 = K.touching_z(design, obj, x0)
    jt.set_translation(pc, x0 * MM)
    jn.set_translation(pc, z0 * MM)

    def hand_des(t):
        st = K.body_state(design, t, scen=scen)
        pos, vel = [], []
        for n in order:
            p, v = st[n]
            pos += [p[0] * MM, p[1] * MM, -p[2]]
            vel += [v[0] * MM, v[1] * MM, -v[2]]
        return pos, vel

    pos, vel = hand_des(0.0)
    for n, (val) in zip(order, np.array(pos).reshape(-1, 3)):
        jx, jz, jr = joints[n]
        jx.set_translation(pc, val[0])
        jz.set_translation(pc, val[1])
        jr.set_angle(pc, val[2])
    hport = plant.get_desired_state_input_port(hand)
    oport = plant.get_desired_state_input_port(objm)
    aport = plant.get_actuation_input_port(objm)
    aport.FixValue(pc, [0.0, K.fz_of_t(0.0, force, scen)])
    plant.get_actuation_input_port(hand).FixValue(pc, np.zeros(3 * len(order)))
    insp = sg.model_inspector()
    rigid = {n for n, k, _, _ in K.parts(design) if k == "rigid"}
    out = {"model": "drake_stiff", "design": design, "obj": obj, "scenario": scen, "force": force}
    traj = []
    try:
        t = 0.0
        while t < K.t_end(scen) - 1e-9:
            t = round(t + DT, 6)
            pos, vel = hand_des(t)
            aport.FixValue(pc, [0.0, K.fz_of_t(t, force, scen)])
            hport.FixValue(pc, pos + vel)
            r, rd = K.rest_of_t(design, scen, t)
            oport.FixValue(pc, [r * MM, 0.0, rd * MM, 0.0])
            sim.AdvanceTo(t)
            if int(round(t / DT)) % 5 == 0:
                fr, rd = 0.0, 0.0
                cr = plant.get_contact_results_output_port().Eval(pc)
                for i in range(cr.num_point_pair_contacts()):
                    info = cr.point_pair_contact_info(i)
                    pp = info.point_pair()
                    if {insp.GetName(pp.id_A).split("::")[-1], insp.GetName(pp.id_B).split("::")[-1]} & rigid:
                        fr += float(np.linalg.norm(info.contact_force()))
                        rd = max(rd, float(pp.depth) / MM)
                        if pp.depth > 5e-4 and DEBUG:
                            print("DBG", round(t, 3), insp.GetName(pp.id_A), insp.GetName(pp.id_B), "depth mm",
                                  round(pp.depth / MM, 3), "F", np.round(info.contact_force(), 3), "n", np.round(pp.nhat_BA_W, 3),
                                  "p", np.round(info.contact_point() / MM, 2), flush=True)
                xq, zq = jt.get_translation(pc), jn.get_translation(pc)
                v = plant.GetVelocities(pc, objm)
                bp = [v_ for bn in order for v_ in (joints[bn][0].get_translation(pc) / MM, joints[bn][1].get_translation(pc) / MM,
                                                    -joints[bn][2].get_angle(pc))]
                traj.append((t, K.q_of_t(t, scen)[0], r, xq / MM, zq / MM, -K_T * (xq - r * MM), fr, float(np.abs(v).max()), rd,
                             *bp))
        out["bodies"] = order
        out["traj"] = np.round(np.array(traj), 5).tolist()
    except Exception as e:  # noqa: BLE001
        out["error"] = str(e)[:200]
    out["sec"] = time.time() - t0
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--designs", nargs="+", default=["rev", "rev_knuckle", "cfl", "cfl_cont"])
    ap.add_argument("--scenarios", nargs="+", default=list(K.SCENARIOS))
    ap.add_argument("--objects", nargs="+", default=list(K.TASK_OBJECTS))
    ap.add_argument("--forces", type=float, nargs="+", default=list(K.TASK_FORCES))
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--out", type=Path, default=Path("logs/joint_task_drake.json"))
    args = ap.parse_args()
    tasks = list(itertools.product(args.designs, args.objects, args.scenarios, args.forces))
    rows = json.loads(args.out.read_text()) if args.out.exists() else []
    done = {(r["design"], r["obj"], r["scenario"], r["force"]) for r in rows}
    tasks = [t for t in tasks if t not in done]
    with ProcessPoolExecutor(args.workers) as ex:
        for r in ex.map(run, tasks):
            rows.append(r)
            print(json.dumps({k: v for k, v in r.items() if k != "traj"}), flush=True)
            args.out.write_text(json.dumps(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
