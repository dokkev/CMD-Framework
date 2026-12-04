# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""The ARISTO hand (``sim/assets/aristo_hand/aristo.urdf``) as a floating ``UsdPhysics`` articulation.

The URDF is a fixed-base tree (``base_link`` -> ``hand_mount`` -> ``hand_base`` and eight revolute joints). The USD
adds a floating base as six driven joints from the world: prismatic ``float_x``, ``float_y``, ``float_z`` along the
world axes, then revolute ``float_rx``, ``float_ry``, ``float_rz`` about the (moved) x, y and z axes, all through the
hand frame's origin (``base_link``), so the hand pose is ``T(x, y, z) Rx Ry Rz`` relative to the environment origin.
The five links in between are small dummy bodies without colliders.

Links without an inertial (``base_link``, ``hand_mount``, the ``*_tactile`` and ``*_fingertip`` frames) are not bodies:
``hand_base`` carries the hand frame, and the tactile and fingertip frames are given as offsets (:data:`TIP_FRAMES`).
Each link collides as one convex hull of at most ``hull_vertices`` vertices (the full mesh is drawn only); collisions between the hand's own links
are filtered out (the palm hull would otherwise overlap the proximal links). No external dependency beyond pxr, numpy
and trimesh.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path(__file__).resolve().parents[4] / "assets" / "aristo_hand" / "aristo.urdf"
FINGER_JOINTS = tuple(f"joint{i}" for i in range(1, 9))
"""Thumb joint1-4 (base rotation, abduction, MCP, IP), index joint5-6, middle joint7-8."""
FLOAT_JOINTS = ("float_x", "float_y", "float_z", "float_rx", "float_ry", "float_rz")
TIP_FRAMES: dict[str, tuple[str, np.ndarray]] = {}
"""``<finger>_tactile`` / ``<finger>_fingertip`` -> (body, 4x4 pose in that body's frame), filled by :func:`load`."""


def _rpy(r, p, y) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])  # fmt: skip


def _origin(el) -> np.ndarray:
    T = np.eye(4)
    o = el.find("origin") if el is not None else None
    if o is not None:
        T[:3, :3] = _rpy(*map(float, o.get("rpy", "0 0 0").split()))
        T[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
    return T


def _quat_wxyz(R: np.ndarray) -> tuple[float, float, float, float]:
    from scipy.spatial.transform import Rotation

    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return float(w), float(x), float(y), float(z)


def load(urdf: Path = URDF) -> dict:
    """Links (inertial, collision mesh and pose), joints and each link's pose at q = 0 in the hand frame."""
    root = ET.parse(urdf).getroot()
    links = {}
    for l in root.findall("link"):
        inertial = l.find("inertial")
        col = l.find("collision")
        links[l.get("name")] = {
            "mass": float(inertial.find("mass").get("value")) if inertial is not None else 0.0,
            "com": _origin(inertial)[:3, 3] if inertial is not None else np.zeros(3),
            "inertia": (lambda i: np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]],
                                            [i["ixz"], i["iyz"], i["izz"]]]))(
                {k: float(v) for k, v in inertial.find("inertia").attrib.items()}) if inertial is not None else None,
            "mesh": (urdf.parent / col.find("geometry/mesh").get("filename")) if col is not None else None,
            "mesh_T": _origin(col) if col is not None else None,
        }  # fmt: skip
    joints = []
    for j in root.findall("joint"):
        lim = j.find("limit")
        joints.append({"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                       "child": j.find("child").get("link"), "T": _origin(j),
                       "axis": np.array(list(map(float, (j.find("axis").get("xyz") if j.find("axis") is not None
                                                         else "1 0 0").split()))),
                       "lower": float(lim.get("lower")) if lim is not None else 0.0,
                       "upper": float(lim.get("upper")) if lim is not None else 0.0})  # fmt: skip
    pose = {"base_link": np.eye(4)}
    pending = list(joints)
    while pending:
        for j in list(pending):
            if j["parent"] in pose:
                pose[j["child"]] = pose[j["parent"]] @ j["T"]
                pending.remove(j)
    # massless fixed frames: merged into the nearest body with an inertial
    body_of = {}
    for name in pose:
        cur = name
        while links[cur]["mass"] == 0.0 and cur != "base_link":
            cur = next(j["parent"] for j in joints if j["child"] == cur)
        body_of[name] = cur if links[cur]["mass"] > 0.0 else "hand_base"
    for name in pose:
        if name.endswith("_tactile") or name.endswith("_fingertip"):
            b = body_of[name]
            TIP_FRAMES[name.replace("_distal", "")] = (b, np.linalg.inv(pose[b]) @ pose[name])
    return {"links": links, "joints": joints, "pose": pose, "body_of": body_of}


def _small_hull(mesh, n: int):
    """The mesh's convex hull with at most ``n`` vertices (farthest-point subset of the hull's vertices, re-hulled),
    so MuJoCo's convex collision stays cheap; the subset hull lies inside the full hull by at most a few tenths of a
    millimetre for these parts."""
    hull = mesh.convex_hull
    v = hull.vertices
    if len(v) <= n:
        return hull
    pick = [int(np.argmax(np.linalg.norm(v - v.mean(0), axis=1)))]
    d = np.linalg.norm(v - v[pick[0]], axis=1)
    while len(pick) < n:
        pick.append(int(np.argmax(d)))
        d = np.minimum(d, np.linalg.norm(v - v[pick[-1]], axis=1))
    import trimesh

    return trimesh.Trimesh(v[pick]).convex_hull


def write_usd(path: str | Path, *, drive_ke: float = 3.0, drive_kd: float = 0.1, hull_vertices: int = 64) -> Path:
    """Write the floating ARISTO hand to ``path`` (finger drives ``drive_ke`` N m/rad, ``drive_kd`` N m s/rad; the
    floating joints get the actuator config's gains)."""
    import trimesh
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    m = load()
    links, joints, pose = m["links"], m["joints"], m["pose"]
    bodies = [n for n, l in links.items() if l["mass"] > 0.0]
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/aristo")
    stage.SetDefaultPrim(root.GetPrim())
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())

    def body(name: str, T: np.ndarray, mass: float, com: np.ndarray, inertia: np.ndarray):
        xf = UsdGeom.Xform.Define(stage, f"/aristo/{name}")
        xf.AddTranslateOp().Set(Gf.Vec3d(*T[:3, 3]))
        xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(*_quat_wxyz(T[:3, :3])))
        UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        # MuJoCo gravity compensation (Newton reads mjc:gravcomp): the floating hand does not sag on its drives
        xf.GetPrim().CreateAttribute("mjc:gravcomp", Sdf.ValueTypeNames.Float).Set(1.0)
        api = UsdPhysics.MassAPI.Apply(xf.GetPrim())
        api.CreateMassAttr(float(mass))
        api.CreateCenterOfMassAttr(Gf.Vec3f(*com))
        w, V = np.linalg.eigh(inertia)
        if np.linalg.det(V) < 0:
            V[:, 0] *= -1
        api.CreateDiagonalInertiaAttr(Gf.Vec3f(*np.maximum(w, 1e-9)))
        q = _quat_wxyz(V)
        api.CreatePrincipalAxesAttr(Gf.Quatf(q[0], Gf.Vec3f(*q[1:])))
        return xf

    for i, name in enumerate(FLOAT_JOINTS[:-1]):  # five dummies; the sixth joint ends on hand_base
        body(f"{name}_link", np.eye(4), 0.05, np.zeros(3), np.eye(3) * 2e-5)
    for name in bodies:
        l = links[name]
        body(name, pose[name], l["mass"], l["com"], l["inertia"])
        if l["mesh"] is not None:
            mesh = trimesh.load(l["mesh"], process=True)
            mesh.apply_transform(l["mesh_T"])
            vis = UsdGeom.Mesh.Define(stage, f"/aristo/{name}/visual")  # drawing only
            vis.CreatePointsAttr([Gf.Vec3f(*p) for p in mesh.vertices])
            vis.CreateFaceVertexCountsAttr([3] * len(mesh.faces))
            vis.CreateFaceVertexIndicesAttr(mesh.faces.reshape(-1).tolist())
            vis.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            vis.CreateDisplayColorAttr([Gf.Vec3f(0.62, 0.63, 0.65)])
            hull = _small_hull(mesh, hull_vertices)
            geom = UsdGeom.Mesh.Define(stage, f"/aristo/{name}/collision")
            geom.CreatePointsAttr([Gf.Vec3f(*p) for p in hull.vertices])
            geom.CreateFaceVertexCountsAttr([3] * len(hull.faces))
            geom.CreateFaceVertexIndicesAttr(hull.faces.reshape(-1).tolist())
            geom.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            geom.CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(geom.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    for i, a in enumerate(bodies):  # no self-collision inside the hand
        rel = UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(f"/aristo/{a}")).CreateFilteredPairsRel()
        for b in bodies[i + 1:]:
            rel.AddTarget(Sdf.Path(f"/aristo/{b}"))

    chain = [None] + [f"{n}_link" for n in FLOAT_JOINTS[:-1]] + ["hand_base"]
    T_hb = pose["hand_base"]
    for i, name in enumerate(FLOAT_JOINTS):
        kind = UsdPhysics.PrismaticJoint if i < 3 else UsdPhysics.RevoluteJoint
        j = kind.Define(stage, f"/aristo/joints/{name}")
        if chain[i] is not None:
            j.CreateBody0Rel().SetTargets([Sdf.Path(f"/aristo/{chain[i]}")])
        j.CreateBody1Rel().SetTargets([Sdf.Path(f"/aristo/{chain[i + 1]}")])
        j.CreateAxisAttr("XYZ"[i % 3])
        j.CreateLocalPos0Attr(Gf.Vec3f(0.0))
        j.CreateLocalRot0Attr(Gf.Quatf(1.0))
        last = chain[i + 1] == "hand_base"
        j.CreateLocalPos1Attr(Gf.Vec3f(*(-T_hb[:3, :3].T @ T_hb[:3, 3])) if last else Gf.Vec3f(0.0))
        q = _quat_wxyz(T_hb[:3, :3].T) if last else (1.0, 0.0, 0.0, 0.0)
        j.CreateLocalRot1Attr(Gf.Quatf(q[0], Gf.Vec3f(*q[1:])))
        if i < 3:
            j.CreateLowerLimitAttr(-1.0)
            j.CreateUpperLimitAttr(1.0)
            drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
        else:
            j.CreateLowerLimitAttr(-180.0)
            j.CreateUpperLimitAttr(180.0)
            drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateTargetPositionAttr(0.0)

    for jd in joints:
        if jd["type"] != "revolute":
            continue
        j = UsdPhysics.RevoluteJoint.Define(stage, f"/aristo/joints/{jd['name']}")
        j.CreateBody0Rel().SetTargets([Sdf.Path(f"/aristo/{jd['parent']}")])
        j.CreateBody1Rel().SetTargets([Sdf.Path(f"/aristo/{jd['child']}")])
        assert np.allclose(jd["axis"], [0, 0, 1]), jd["name"]
        j.CreateAxisAttr("Z")
        j.CreateLocalPos0Attr(Gf.Vec3f(*jd["T"][:3, 3]))
        q = _quat_wxyz(jd["T"][:3, :3])
        j.CreateLocalRot0Attr(Gf.Quatf(q[0], Gf.Vec3f(*q[1:])))
        j.CreateLocalPos1Attr(Gf.Vec3f(0.0))
        j.CreateLocalRot1Attr(Gf.Quatf(1.0))
        j.CreateLowerLimitAttr(math.degrees(jd["lower"]))
        j.CreateUpperLimitAttr(math.degrees(jd["upper"]))
        drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(float(drive_ke * math.pi / 180.0))
        drive.CreateDampingAttr(float(drive_kd * math.pi / 180.0))
        drive.CreateTargetPositionAttr(0.0)
    stage.GetRootLayer().Save()
    return out


__all__ = ["FINGER_JOINTS", "FLOAT_JOINTS", "TIP_FRAMES", "URDF", "load", "write_usd"]
