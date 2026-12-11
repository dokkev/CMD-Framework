"""Stay in Touch: the joint region of three finger designs, shared by the Drake (joint_press.py) and the MuJoCo-Warp /
Newton (sim/isaaclab/scripts/stay_in_touch/{mjw,newton}_joint_press.py) experiments. Pure numpy, no simulator.

A planar section through the PIP joint (x along the finger, z out of the palmar surface towards the object, y across
the width W), the proximal pad's face at z = 0:

- ``cfl`` (discrete pads on the CFL): the prototype's crossed four-bar (portfolio_001 balanced, run_004; the poses of
  design/scripts/stay_in_touch/bridge_kinematics.py, copied to data/cfl_run004_poses.json). The proximal pad is
  fixed, the distal pad follows the four-bar; under the gap the pin housings A (fixed) and B (moving with the distal
  phalanx), radius PIVOT_R, and the bar A-B (BAR_W wide), all rigid. The face-end gap closes with flexion
  (21.7 / 14.6 / 8.4 mm at q = 0 / 30 / 60 deg).
- ``cfl_cont`` (a continuous pad on the CFL): the same, plus an elastomer bridge from the proximal face end to the
  distal one, a cubic tangent to both faces, T_BRIDGE thick, free over the joint structure.
- ``rev_knuckle`` (pad-rigid-pad): ``rev`` with the joint housing grown to the axis depth, its top flush with the
  faces (a servo or bearing knuckle on the palmar side); the gap becomes void-rigid-void (5.9 mm voids at q = 0).
- ``rev`` (discrete pads on a fixed-axis revolute joint): the same pads; the distal pad turns by q about a fixed axis
  at the depth of the CFL's pin housings, under one housing; the extension gap G0 = 2 h tan(q_req / 2) is the
  smallest that keeps the face ends apart to q_req (Keep in Touch Eq. 1).

Pads are slabs swept along their face polyline (inward normals, a thickness per sample); the rigid simulators get
them as convex pieces or one mesh per body, the FEM and hydroelastic models as tetrahedral meshes.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np

MM = 1e-3
W = 20.0  # mm, pad width
T_BRIDGE = 2.5  # mm
N_BRIDGE = 6  # convex pieces of the bridge for colliders that need convex shapes
BAR_W = 6.0  # mm, the prototype's bars
REV_Q_REQ = 120.0
QS = (0, 30, 60)
DESIGNS = ("rev", "cfl", "cfl_cont")
KNUCKLE = "rev_knuckle"  # pad-rigid-pad: the revolute joint's housing fills the gap up to the face (section())
_POSES = Path(__file__).resolve().parent / "data" / "cfl_run004_poses.json"


@lru_cache(maxsize=1)
def _poses():
    d = json.loads(_POSES.read_text())
    return d["reference"], {int(round(p["q"])): p for p in d["poses"]}


def _sec(p):
    """Prototype frame (z dorsal, faces at z = -8) -> section frame (z towards the object, proximal face at 0)."""
    p = np.asarray(p, float)
    return np.stack([p[..., 0], -p[..., 1] - 8.0], -1)


def _rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def _quad(face_a, face_b, n_a, n_b, t_a, t_b):
    q = np.array([face_a, face_b, face_b + t_b * n_b, face_a + t_a * n_a])
    c = q.mean(0)
    return q[np.argsort([math.atan2(v[1] - c[1], v[0] - c[0]) for v in q])]


@dataclass
class Slab:
    name: str
    body: str  # the deformable / mesh body it belongs to
    kind: str  # 'pad' or 'bridge'
    face: np.ndarray  # (n, 2) face points (mm), in order
    normal: np.ndarray  # (n, 2) inward unit normals (into the slab, away from the object)
    thick: np.ndarray  # (n,) mm


@dataclass
class Section:
    design: str
    q: int
    slabs: list
    circles: list  # [(name, centre (2,), r)]
    boxes: list  # [(name, centre (2,), half (2,), angle rad)]
    p_face: np.ndarray
    d_face: np.ndarray
    gap: float
    extra: dict = field(default_factory=dict)

    def pieces(self):
        """Convex quadrilaterals for rigid colliders: [(name, quad (4, 2) mm, kind, body)]; a pad is one piece, the
        bridge N_BRIDGE pieces sharing faces."""
        out = []
        for s in self.slabs:
            n = len(s.face) - 1
            idx = [0, n] if s.kind == "pad" else sorted(set(np.linspace(0, n, N_BRIDGE + 1).round().astype(int)))
            for i, (a, b) in enumerate(zip(idx[:-1], idx[1:])):
                quad = _quad(s.face[a], s.face[b], s.normal[a], s.normal[b], s.thick[a], s.thick[b])
                out.append((s.name if s.kind == "pad" else f"{s.name}_{i}", quad, s.kind, s.body))
        return out

    def bodies(self):
        return sorted({s.body for s in self.slabs})

    def placements(self):
        """Object x positions over the joint (mm): on the proximal face 6 and 2 mm before its end, at the end, a
        quarter and half of the way to the distal face end."""
        px, dx = float(self.p_face[0]), float(self.d_face[0])
        return {"face-6": px - 6, "face-2": px - 2, "end": px, "quarter": px + 0.25 * (dx - px),
                "middle": px + 0.5 * (dx - px)}

    def overlaps(self, obj, centre):
        pts = object_outline(obj) + centre
        poly = object_outline(obj, 180) + centre
        for _, quad, _, _ in self.pieces():
            if _inside_convex(pts, quad).any():
                return True
            edge = np.vstack([np.linspace(quad[i], quad[(i + 1) % 4], 30) for i in range(4)])
            if _inside_convex(edge, poly).any():
                return True
        t = np.linspace(0, 2 * math.pi, 120, endpoint=False)
        for _, c, r in self.circles:
            if (np.linalg.norm(pts - c, axis=1) < r).any():
                return True
            if _inside_convex(c + r * np.stack([np.cos(t), np.sin(t)], 1), poly).any():
                return True
        for _, c, h, a in self.boxes:
            R = _rot(a)
            loc = (pts - c) @ R
            if ((np.abs(loc[:, 0]) < h[0]) & (np.abs(loc[:, 1]) < h[1])).any():
                return True
            corners = c + np.array([[-h[0], -h[1]], [h[0], -h[1]], [h[0], h[1]], [-h[0], h[1]]]) @ R.T
            edge = np.vstack([np.linspace(corners[i], corners[(i + 1) % 4], 30) for i in range(4)])
            if _inside_convex(edge, poly).any():
                return True
        return False

    def touching_z(self, obj, x):
        """The object's centre height at x where it first touches anything coming down vertically (mm)."""
        lo, hi = -40.0, 80.0
        if self.overlaps(obj, np.array([x, hi])):
            raise ValueError("start too low")
        for _ in range(50):
            mid = (lo + hi) / 2
            if self.overlaps(obj, np.array([x, mid])):
                lo = mid
            else:
                hi = mid
        return hi

    def rigid_overlap(self, obj, centre):
        """Deepest overlap (mm) of the object's outline with the rigid joint structure (housings, bar), sampled."""
        pts = object_outline(obj) + centre
        d = 0.0
        for _, c, r in self.circles:
            dist = np.linalg.norm(pts - c, axis=1)
            if (dist < r).any():
                d = max(d, float(r - dist.min()))
        for _, c, h, a in self.boxes:
            loc = (pts - c) @ _rot(a)
            inside = (np.abs(loc[:, 0]) < h[0]) & (np.abs(loc[:, 1]) < h[1])
            if inside.any():
                d = max(d, float(np.max(np.minimum(h[0] - np.abs(loc[inside, 0]), h[1] - np.abs(loc[inside, 1])))))
        return d

    def _body_profile(self, body):
        order = {"pad_l": 0, "bridge": 1, "pad_r": 2}
        slabs = sorted([s for s in self.slabs if s.body == body], key=lambda s: order[s.name])
        face, nrm, th = [], [], []
        for s in slabs:
            for i in range(len(s.face)):
                if face and np.linalg.norm(s.face[i] - face[-1]) < 1e-6:
                    continue
                face.append(s.face[i])
                nrm.append(s.normal[i])
                th.append(s.thick[i])
        return np.array(face), np.array(nrm), np.array(th)

    def tet_mesh(self, body, res_mm=1.0):
        """Legacy VTK text (metres) of a body swept from its face profile."""
        face, nrm, th = _resample(*self._body_profile(body), res_mm)
        nk = max(3, int(math.ceil(max(th) / res_mm)) + 1)
        ys = np.linspace(-W / 2, W / 2, max(2, int(math.ceil(W / res_mm))) + 1)
        P = np.zeros((len(face), len(ys), nk, 3))
        for i in range(len(face)):
            for k, frac in enumerate(np.linspace(0, 1, nk)):
                p2 = face[i] + frac * th[i] * nrm[i]
                P[i, :, k, 0], P[i, :, k, 2], P[i, :, k, 1] = p2[0], p2[1], ys
        tets = _tets_from_grid(P)
        pts = P.reshape(-1, 3) * MM
        lines = ["# vtk DataFile Version 3.0", "pad", "ASCII", "DATASET UNSTRUCTURED_GRID", f"POINTS {len(pts)} double"]
        lines += [f"{p[0]:.9f} {p[1]:.9f} {p[2]:.9f}" for p in pts]
        lines += [f"CELLS {len(tets)} {5 * len(tets)}"] + [f"4 {a} {b} {c} {d}" for a, b, c, d in tets]
        lines += [f"CELL_TYPES {len(tets)}"] + ["10"] * len(tets)
        return "\n".join(lines) + "\n"

    def slab_surface(self, body, ds_mm=0.5):
        """Closed triangle surface (vertices mm, faces) of a body; orient with trimesh.repair.fix_normals."""
        face, nrm, th = _resample(*self._body_profile(body), ds_mm)
        bottom = face + th[:, None] * nrm
        m = len(face)
        verts = np.array([(p[0], y, p[1]) for y in (-W / 2, W / 2) for p in np.vstack([face, bottom])])
        F_ = lambda s, i: s * 2 * m + i  # noqa: E731
        B_ = lambda s, i: s * 2 * m + m + i  # noqa: E731
        tris = []
        for i in range(m - 1):
            tris += [(F_(0, i), F_(1, i), F_(1, i + 1)), (F_(0, i), F_(1, i + 1), F_(0, i + 1))]
            tris += [(B_(0, i), B_(0, i + 1), B_(1, i + 1)), (B_(0, i), B_(1, i + 1), B_(1, i))]
            tris += [(F_(0, i), F_(0, i + 1), B_(0, i + 1)), (F_(0, i), B_(0, i + 1), B_(0, i))]
            tris += [(F_(1, i), B_(1, i + 1), F_(1, i + 1)), (F_(1, i), B_(1, i), B_(1, i + 1))]
        for i in (0, m - 1):
            tris += [(F_(0, i), B_(0, i), B_(1, i)), (F_(0, i), B_(1, i), F_(1, i))]
        return verts, np.array(tris)

    def mount_planes(self, body):
        """Wall planes (Q m, inward normal) fixing the mounting layer of each pad slab of ``body`` (the bridge hangs
        free): Q 0.05 mm short of the mounting face; Drake fixes n_wall . (p - Q) < 0, so pass n_wall = -inward."""
        out = []
        for s in self.slabs:
            if s.body != body or s.kind != "pad":
                continue
            mid = len(s.face) // 2
            p = s.face[mid] + (s.thick[mid] - 0.05) * s.normal[mid]
            out.append((np.array([p[0], 0.0, p[1]]) * MM, np.array([s.normal[mid][0], 0.0, s.normal[mid][1]])))
        return out


def _pad_slab(name, body, face_a, face_b, inward, thick):
    n = max(2, int(math.ceil(np.linalg.norm(face_b - face_a))) + 1)
    return Slab(name, body, "pad", np.linspace(face_a, face_b, n), np.tile(inward, (n, 1)), np.full(n, thick))


def _bezier(p0, t0, p1, t1, n=60):
    """A cubic from p0 (tangent t0) to p1 (tangent t1); inward normals to the right of travel (away from the object)."""
    c = np.linalg.norm(p1 - p0) / 3
    P = [p0, p0 + c * t0, p1 - c * t1, p1]
    s = np.linspace(0, 1, n)[:, None]
    pts = (1 - s) ** 3 * P[0] + 3 * (1 - s) ** 2 * s * P[1] + 3 * (1 - s) * s ** 2 * P[2] + s ** 3 * P[3]
    d = 3 * (1 - s) ** 2 * (P[1] - P[0]) + 6 * (1 - s) * s * (P[2] - P[1]) + 3 * s ** 2 * (P[3] - P[2])
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    return pts, np.stack([d[:, 1], -d[:, 0]], 1)


@lru_cache(maxsize=64)
def section(design: str, q: int) -> Section:
    return section_from_pose(design, q, _poses()[1][int(q)])


def section_from_pose(design: str, q, p) -> Section:
    """The section from a pose record (the tabulated run_004 poses, or joint_kin's interpolated ones)."""
    ref = _poses()[0]
    thick = float(os.environ.get("JOINT_PAD_T_MM", ref["pad_height_mm"]))  # override: the pad-thickness condition
    pr = float(ref["pivot_radius_mm"])
    P_face = _sec(p["P_face"])
    left = _pad_slab("pad_l", "pad_l", _sec(np.array(p["prox_pad"])[3]), P_face, np.array([0.0, -1.0]), thick)
    if design in ("cfl", "cfl_cont"):
        d = _sec(np.array(p["dist_pad"]))  # [mount at B'', mount far, face far, face at B'']
        D_face, D_far = d[3], d[2]
        u = (D_far - D_face) / np.linalg.norm(D_far - D_face)
        inward = (d[0] - d[3]) / np.linalg.norm(d[0] - d[3])
        right = _pad_slab("pad_r", "pad_r", D_face, D_far, inward, thick)
        A, B = _sec(p["A"]), _sec(p["B"])
        ab = B - A
        circles = [("housing_a", A, pr), ("housing_b", B, pr)]
        boxes = [("bar_ab", (A + B) / 2, np.array([np.linalg.norm(ab) / 2, BAR_W / 2]), math.atan2(ab[1], ab[0]))]
        slabs = [left, right]
        if design == "cfl_cont":
            pts, nrm = _bezier(P_face, np.array([1.0, 0.0]), D_face, u)
            slabs = [Slab("pad_l", "all", "pad", left.face, left.normal, left.thick),
                     Slab("bridge", "all", "bridge", pts, nrm, np.full(len(pts), T_BRIDGE)),
                     Slab("pad_r", "all", "pad", right.face, right.normal, right.thick)]
        return Section(design, q, slabs, circles, boxes, P_face, D_face, float(np.linalg.norm(D_face - P_face)))
    if design not in ("rev", KNUCKLE):
        raise ValueError(design)
    h = -float(_sec(p["A"])[1])  # axis depth below the faces (8 mm: the CFL's pin housings)
    g0 = 2 * h * math.tan(math.radians(REV_Q_REQ) / 2)
    axis = P_face + np.array([g0 / 2, -h])
    dp = np.array(p["dist_pad"])
    L_d = float(np.linalg.norm(dp[2] - dp[3]))
    R = _rot(math.radians(float(q)))
    D_face = axis + R @ (P_face + np.array([g0, 0.0]) - axis)
    D_far = axis + R @ (P_face + np.array([g0 + L_d, 0.0]) - axis)
    right = _pad_slab("pad_r", "pad_r", D_face, D_far, R @ np.array([0.0, -1.0]), thick)
    r_h = h if design == KNUCKLE else pr
    return Section(design, q, [left, right], [("housing", axis, r_h)], [], P_face, D_face,
                   float(np.linalg.norm(D_face - P_face)), {"g0": g0, "axis": axis.tolist()})


# --------------------------------------------------------------------------------------------- objects (x-z section)
OBJECTS = {"sphere": 10.0, "cylinder": 15.0, "cube_edge": 20.0, "bar": 5.0}  # radius or cube edge (mm); bar: a thin cylinder


@lru_cache(maxsize=16)
def object_outline(obj: str, n=720):
    """Boundary points (mm) of the object's x-z section around its centre, counter-clockwise (the cube rotated
    45 deg about y, an edge down)."""
    if obj in ("sphere", "cylinder", "bar"):
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        r = OBJECTS[obj]
        return np.stack([r * np.cos(t), r * np.sin(t)], 1)
    s = OBJECTS[obj] / math.sqrt(2)
    corners = np.array([[0, -s], [s, 0], [0, s], [-s, 0]])
    return np.array([corners[i] + u * (corners[(i + 1) % 4] - corners[i]) for i in range(4)
                     for u in np.linspace(0, 1, n // 4, endpoint=False)])


def _inside_convex(p, poly):
    s = None
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cr = (b[0] - a[0]) * (p[:, 1] - a[1]) - (b[1] - a[1]) * (p[:, 0] - a[0])
        s = cr >= 0 if s is None else s & (cr >= 0)
    return s


def _resample(face, nrm, th, ds):
    seg = np.linalg.norm(np.diff(face, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    n = max(2, int(math.ceil(s[-1] / ds)) + 1)
    si = np.linspace(0, s[-1], n)
    f = np.stack([np.interp(si, s, face[:, k]) for k in range(2)], 1)
    nn = np.stack([np.interp(si, s, nrm[:, k]) for k in range(2)], 1)
    nn /= np.linalg.norm(nn, axis=1, keepdims=True)
    return f, nn, np.interp(si, s, th)


def _tets_from_grid(P):
    ni, nj, nk = P.shape[:3]
    idx = lambda i, j, k: (i * nj + j) * nk + k  # noqa: E731
    flat = P.reshape(-1, 3)
    tets = []
    for i in range(ni - 1):
        for j in range(nj - 1):
            for k in range(nk - 1):
                c = [idx(i + a, j + b, k + cc) for a in (0, 1) for b in (0, 1) for cc in (0, 1)]
                v000, v001, v010, v011, v100, v101, v110, v111 = c
                for t in ((v000, v100, v110, v111), (v000, v100, v101, v111), (v000, v010, v110, v111),
                          (v000, v010, v011, v111), (v000, v001, v101, v111), (v000, v001, v011, v111)):
                    a, b, cc_, d = (flat[n] for n in t)
                    vol = np.dot(np.cross(b - a, cc_ - a), d - a)
                    tets.append(t if vol > 0 else (t[0], t[2], t[1], t[3]))
    return tets
