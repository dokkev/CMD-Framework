"""Stay in Touch: the joint region in motion, for scripted tasks (joint_task.py in Drake, mjw_joint_task.py in
MuJoCo-Warp). The finger flexes continuously: the run_004 poses (every 15 deg) are interpolated as rigid motions.

- CFL: the distal phalanx is a rigid body carried by pin B (on the circle about the fixed pin A) and its rotation; both
  B's angle about A and the rotation are interpolated linearly in q between the tabulated poses. The bar A-B turns
  about A. ``section_at(design, q)`` rebuilds joint_geometry's Section at any q from these poses (the geometric
  checker uses it).
- rev / rev_knuckle: the distal pad turns about the fixed axis by q (exact).
- cfl_cont: the bridge is the Bezier of joint_geometry at q; in the simulators it is a chain of N_CAPS capsules
  (radius T_BRIDGE / 2) along its mid-surface, each a kinematic part with a fixed length (the longest segment over q,
  so they overlap where the arc is shorter). The top of the chain is the bridge face to within the capsules' scallop.

``parts(design)`` lists the kinematic parts with their constant local shapes; ``poses(design, q)`` gives each part's
planar pose (x, z mm, angle rad) at q. Pure numpy.
"""
from __future__ import annotations

import math
import os
from functools import lru_cache

import numpy as np

import joint_geometry as J

N_CAPS = 12
COVER = float(os.environ.get("JOINT_COVER_MM", "2.0"))  # mm: the sleeve of ``cfl_cover`` on the bar and the housings
SETBACK = float(os.environ.get("JOINT_LINK_SETBACK_MM", "0.0"))  # mm: links stop short of the pad's joint end
ENDCAP = bool(int(os.environ.get("JOINT_ENDCAP", "0")))
TIPCAP = bool(int(os.environ.get("JOINT_TIPCAP", "0")))  # every design: the fingertip end of the distal pad and link
# covered by 3 mm of pad, as a real fingertip (the section's distal link otherwise ends bare at the pad's tip)  # cfl_cover: elastomer on the links' joint-side end faces too
BASE = {"cfl_cover": "cfl_cont", "cfl_slide": "cfl", "cfl_slide_cover": "cfl"}  # cfl_cover = the continuous pad plus the sleeves (hand OC's
# cover, section 13); cfl_slide = the CFL's pads each extended flat across the gap (the full hand's V1C): two rigid
# extensions that overlap and slide past each other instead of a bridge that bends
SLIDE_EXT = float(os.environ.get("JOINT_SLIDE_EXT_MM", "11.0"))  # mm each (21.7 mm gap at extension)
LINK_T = 6.0  # mm: the phalanx (rigid) under each pad, as long as the pad


def _interp(q, key):
    ref, poses = J._poses()
    qs = sorted(poses)
    q = float(np.clip(q, qs[0], qs[-1]))
    i = max(0, min(len(qs) - 2, int(np.searchsorted(qs, q, side="right")) - 1))
    a, b = poses[qs[i]], poses[qs[i + 1]]
    w = (q - qs[i]) / (qs[i + 1] - qs[i])
    return a, b, w


def _distal_tf(q):
    """Prototype-frame rigid transform of the distal phalanx at q relative to q = 0: (R, t) with p_q = R p_0 + t."""
    a, b, w = _interp(q, None)
    A = np.array(a["A"])
    phi = lambda p: math.atan2(p["B"][1] - A[1], p["B"][0] - A[0])  # noqa: E731
    pa, pb = phi(a), phi(b)
    ph = pa + w * ((pb - pa + math.pi) % (2 * math.pi) - math.pi)
    r = float(np.linalg.norm(np.array(a["B"]) - A))
    B = A + r * np.array([math.cos(ph), math.sin(ph)])
    th = math.radians(a["distal_rot_deg"] + w * (b["distal_rot_deg"] - a["distal_rot_deg"]))
    p0 = J._poses()[1][0]
    th0 = math.radians(p0["distal_rot_deg"])
    R = J._rot(th - th0)
    return R, B - R @ np.array(p0["B"]), B


@lru_cache(maxsize=4096)
def _pose_cfl(qk):
    q = qk / 10.0
    p0 = J._poses()[1][0]
    R, t, B = _distal_tf(q)
    p = dict(p0)
    p["q"] = q
    p["B"] = B.tolist()
    p["dist_pad"] = [(R @ np.array(v) + t).tolist() for v in p0["dist_pad"]]
    return p


def section_at(design, q):
    """joint_geometry.Section at any q (0.1 deg resolution)."""
    design = BASE.get(design, design)
    qk = int(round(q * 10))
    return _section_cached(design, qk)


@lru_cache(maxsize=8192)
def _section_cached(design, qk):
    p = _pose_cfl(qk)
    return J.section_from_pose(design, qk / 10.0, p)


def _sec_angle(a_proto):
    """An angle in the prototype frame -> the section frame (y flipped)."""
    return -a_proto


@lru_cache(maxsize=8)
def parts(design):
    """[(name, kind, body, shape)] with shapes in their body's frame: kind 'pad' / 'bridge' / 'rigid'; body 'world'
    (the proximal side: pad_l, link_l, housing / housing_a), 'distal' (pad_r, link_r, housing_b; frame = the q = 0
    section, so its pose is the motion from q = 0), 'bar_ab' and 'cap_i' (centred frames). Shapes: ('quad', (4, 2))
    / ('circle', r, centre) / ('box', half, centre, angle) / ('capsule', r, half_len)."""
    S0 = section_at(design, 0)
    out = []
    for name, quad, kind, _ in S0.pieces():
        if kind == "pad":
            out.append((name, "pad", "world" if name == "pad_l" else "distal", ("quad", quad)))
    if design in ("cfl_slide", "cfl_slide_cover"):  # flat extensions of the pads' faces into the gap, 1 mm thinner (flush with the crowned
        # ends of the full hand's pads is not modelled here: the section's pads are flat)
        for sl in S0.slabs:
            if sl.kind != "pad":
                continue
            u = (sl.face[-1] - sl.face[0]) / np.linalg.norm(sl.face[-1] - sl.face[0])
            n = sl.normal[0]
            f0 = sl.face[-1] if sl.name == "pad_l" else sl.face[0]
            d_ = u if sl.name == "pad_l" else -u
            t = float(sl.thick[0])
            q4 = np.array([f0, f0 + SLIDE_EXT * d_, f0 + SLIDE_EXT * d_ + t * n, f0 + t * n])
            out.append((sl.name.replace("pad", "ext"), "pad", "world" if sl.name == "pad_l" else "distal", ("quad", q4)))
    for sl in S0.slabs:
        if sl.kind == "pad":
            a, b = sl.face[0] + sl.thick[0] * sl.normal[0], sl.face[-1] + sl.thick[-1] * sl.normal[-1]
            if SETBACK > 0:  # the joint-side end: pad_l's last point, pad_r's first
                u = (b - a) / np.linalg.norm(b - a)
                if sl.name == "pad_l":
                    b = b - SETBACK * u
                else:
                    a = a + SETBACK * u
            out.append((sl.name.replace("pad", "link"), "rigid", "world" if sl.name == "pad_l" else "distal",
                        ("quad", J._quad(a, b, sl.normal[0], sl.normal[-1], LINK_T, LINK_T))))
            if TIPCAP and sl.name == "pad_r":  # the fingertip end face of pad and link
                u = (b - a) / np.linalg.norm(b - a)
                p0, p1 = sl.face[-1], b + LINK_T * sl.normal[-1]
                out.append(("tip_cap", "pad", "distal", ("quad", np.array([p0, p1, p1 + 3.0 * u, p0 + 3.0 * u]))))
            if design == "cfl_cover" and ENDCAP:  # a cap COVER thick over the joint-side end face (pad + link)
                u = (b - a) / np.linalg.norm(b - a)
                e0 = (b if sl.name == "pad_l" else a)  # the link's joint-side corner at the pad's mounting face
                f0 = (sl.face[-1] if sl.name == "pad_l" else sl.face[0])  # the pad's joint-side face corner
                out_dir = u if sl.name == "pad_l" else -u
                n_in = sl.normal[0]
                p0, p1 = f0 + 0.3 * n_in, e0 + LINK_T * n_in  # from just under the pad face to the link's far corner
                out.append((sl.name.replace("pad", "cap_end"), "pad", "world" if sl.name == "pad_l" else "distal",
                            ("quad", np.array([p0, p1, p1 + COVER * out_dir, p0 + COVER * out_dir]))))
    for name, c, r in S0.circles:
        out.append((name, "rigid", "distal" if name == "housing_b" else "world", ("circle", r, np.array(c))))
    if design == "rev":  # the clevis under the housing closes the void below the links (a 2-D section has no sides)
        ax = np.array(S0.extra["axis"])
        x0, x1 = float(S0.p_face[0]), float(S0.d_face[0])
        out.append(("clevis", "rigid", "world", ("quad", np.array([[x0, ax[1] - 4 - 6], [x1, ax[1] - 4 - 6],
                                                                   [x1, ax[1] - 4], [x0, ax[1] - 4]]))))
    for name, _, h, _ in S0.boxes:
        out.append((name, "rigid", name, ("box", h, np.zeros(2), 0.0)))
    if design in ("cfl_cover", "cfl_slide_cover"):
        for name, c, r in S0.circles:
            out.append((name + "_sleeve", "pad", "distal" if name == "housing_b" else "world",
                        ("circle", r + COVER, np.array(c))))
        for name, _, h, _ in S0.boxes:
            out.append((name + "_sleeve", "pad", name, ("box", np.asarray(h) + COVER, np.zeros(2), 0.0)))
    if BASE.get(design, design) == "cfl_cont":
        L = max(_bridge_nodes(q)[1] for q in np.arange(0, 90.01, 1.0))
        for i in range(N_CAPS):
            out.append((f"cap_{i}", "bridge", f"cap_{i}", ("capsule", J.T_BRIDGE / 2, L / 2)))
    return tuple(out)


def moving_bodies(design):
    return [b for b in dict.fromkeys(b for _, _, b, _ in parts(design)) if b != "world"]


def _bridge_nodes(q):
    S = section_at("cfl_cont", q)
    br = [s for s in S.slabs if s.kind == "bridge"][0]
    mid = br.face + 0.5 * br.thick[:, None] * br.normal
    seg = np.linalg.norm(np.diff(mid, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    u = np.linspace(0, s[-1], N_CAPS + 1)
    nodes = np.stack([np.interp(u, s, mid[:, 0]), np.interp(u, s, mid[:, 1])], 1)
    return nodes, float(np.max(np.linalg.norm(np.diff(nodes, axis=0), axis=1)))


def poses(design, q):
    """{body: (x, z, angle)} at q (mm, rad): world (0, 0, 0), distal (the motion from q = 0), bar_ab and caps
    (centre and angle)."""
    out = {"world": (0.0, 0.0, 0.0)}
    S = section_at(design, q)
    if design == "rev" or design == J.KNUCKLE:
        ax = np.array(S.extra["axis"])
        a = math.radians(q)
        t = ax - J._rot(a) @ ax
        out["distal"] = (float(t[0]), float(t[1]), a)
        return out
    R, t, _ = _distal_tf(q)
    th = -math.atan2(R[1, 0], R[0, 0])  # prototype -> section: y flipped, rotations reversed
    p0_proto = np.array(J._poses()[1][0]["B"])
    ts = J._sec(R @ p0_proto + t) - J._rot(th) @ J._sec(p0_proto)
    out["distal"] = (float(ts[0]), float(ts[1]), th)
    for name, c, _, a in S.boxes:
        out[name] = (float(c[0]), float(c[1]), float(a))
    if BASE.get(design, design) == "cfl_cont":
        nodes, _ = _bridge_nodes(q)
        for i in range(N_CAPS):
            m = (nodes[i] + nodes[i + 1]) / 2
            d = nodes[i + 1] - nodes[i]
            out[f"cap_{i}"] = (float(m[0]), float(m[1]), math.atan2(d[1], d[0]))
    return out


def place(shape_quad, pose):
    x, z, a = pose
    return shape_quad @ J._rot(a).T + np.array([x, z])


# ----------------------------------------------------------------------------------------- scripted task (shared)
T_SETTLE = 0.3
T_CYCLE = float(os.environ.get("JOINT_T_CYCLE", "2.0"))  # s: the flex cycle (speed condition)
T_END = T_SETTLE + T_CYCLE + 0.3
Q_MAX = 60.0
# scripted tasks: q 'cycle' (0 -> qmax -> 0 over T_CYCLE) or 'close' (0 -> qmax over T_CLOSE, then held); the object's
# spring set point from a placement or a sweep; the normal force pressing (negative z) or, for the hook, pressing
# while the finger closes; the hook then drags the set point towards the distal pad (load K_T x drag at most)
T_CLOSE, HOOK_PULL = 1.5, 4.0
SCEN = {
    "squeeze_end": {"q": "cycle", "qmax": 60.0, "at": "end"},
    "squeeze_quarter": {"q": "cycle", "qmax": 60.0, "at": "quarter"},
    "squeeze_middle": {"q": "cycle", "qmax": 60.0, "at": "middle"},
    "sweep": {"q": "cycle", "qmax": 60.0, "at": "sweep"},
    "wrap_quarter": {"q": "close", "qmax": 90.0, "at": "quarter"},
    "wrap_middle": {"q": "close", "qmax": 90.0, "at": "middle"},
    "hook": {"q": "close", "qmax": 75.0, "at": "middle", "drag": 8.0},
}
SCENARIOS = ("squeeze_end", "squeeze_quarter", "squeeze_middle", "sweep")
TASK_OBJECTS = ("sphere", "cylinder", "cube_edge")
TASK_FORCES = (1.0, 5.0)


def t_end(scen="sweep"):
    return 3.2 if SCEN[scen].get("drag") else T_END


def q_of_t(t, scen="sweep"):
    """Flexion (deg) and its rate (deg/s)."""
    sp = SCEN[scen]
    if sp["q"] == "cycle":
        s = (t - T_SETTLE) / T_CYCLE
        if s <= 0 or s >= 1:
            return 0.0, 0.0
        w = 2 * math.pi / T_CYCLE
        return sp["qmax"] / 2 * (1 - math.cos(2 * math.pi * s)), sp["qmax"] / 2 * w * math.sin(2 * math.pi * s)
    s = (t - T_SETTLE) / T_CLOSE
    if s <= 0:
        return 0.0, 0.0
    if s >= 1:
        return sp["qmax"], 0.0
    return sp["qmax"] / 2 * (1 - math.cos(math.pi * s)), sp["qmax"] / 2 * math.pi / T_CLOSE * math.sin(math.pi * s)


def fz_of_t(t, force, scen="sweep"):
    """The normal force on the object (N, + away from the finger)."""
    return -force


def rest_of_t(design, scenario, t):
    """The object's horizontal spring set point (mm) and its rate (mm/s); placements from the q = 0 section."""
    pl = section_at(design, 0).placements()
    sp = SCEN[scenario]
    at = sp["at"]
    if sp.get("drag"):  # the hook's load: once closed, the set point moves towards the distal pad by drag mm
        t0, t1 = T_SETTLE + T_CLOSE + 0.1, t_end(scenario) - 0.2
        s = min(max((t - t0) / (t1 - t0), 0.0), 1.0)
        return pl[at] + s * sp["drag"], (sp["drag"] / (t1 - t0) if 0 < s < 1 else 0.0)
    if at != "sweep":
        return pl[at], 0.0
    x0, x1 = pl["face-6"], 2 * pl["middle"] - pl["face-6"]
    s = (t - T_SETTLE) / T_CYCLE
    if s <= 0:
        return x0, 0.0
    if s >= 1:
        return x1, 0.0
    return x0 + s * (x1 - x0), (x1 - x0) / T_CYCLE


def body_state(design, t, h=1e-4, scen="sweep"):
    """{moving body: (pose (3,), velocity (3,))} at t: mm, rad and per second (the commanded motion)."""
    q, _ = q_of_t(t, scen)
    qa, _ = q_of_t(t - h, scen)
    qb, _ = q_of_t(t + h, scen)
    P, Pa, Pb = poses(design, q), poses(design, qa), poses(design, qb)
    out = {}
    for k in moving_bodies(design):
        v = (np.array(Pb[k]) - np.array(Pa[k])) / (2 * h)
        v[2] = ((Pb[k][2] - Pa[k][2] + math.pi) % (2 * math.pi) - math.pi) / (2 * h)
        out[k] = (np.array(P[k]), v)
    return out


def _depth_in_convex(pts, poly):
    """Deepest penetration (mm) of points into a convex polygon (counter-clockwise or not)."""
    c = poly.mean(0)
    best = 0.0
    ds = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        e = b - a
        n = np.array([e[1], -e[0]]) / np.linalg.norm(e)
        if np.dot(c - a, n) > 0:
            n = -n  # outward
        ds.append((pts - a) @ n)  # negative inside
    D = np.stack(ds, 1)
    inside = (D < 0).all(1)
    if inside.any():
        best = float(np.max(np.min(-D[inside], axis=1)))
    return best


def contact_depths(design, q, obj, centre, body_poses=None, per_part=False):
    """Deepest overlap (mm) of the object (outline at centre) with the parts, by kind ('rigid', 'pad': pads and
    bridge), the bodies at ``body_poses`` (default: the commanded poses at q); the simulator-independent checker."""
    pts = J.object_outline(obj) + np.asarray(centre)
    P = body_poses or poses(design, q)
    out = {"rigid": 0.0, "pad": 0.0}
    each = {}
    for name, kind, body, shape in parts(design):
        x, z, a = P[body]
        loc = (pts - np.array([x, z])) @ J._rot(a)
        if shape[0] == "quad":
            d = _depth_in_convex(loc, shape[1])
        elif shape[0] == "circle":
            d = max(0.0, float(shape[1] - np.linalg.norm(loc - shape[2], axis=1).min()))
        elif shape[0] == "box":
            h = shape[1]
            ins = (np.abs(loc[:, 0]) < h[0]) & (np.abs(loc[:, 1]) < h[1])
            d = float(np.max(np.minimum(h[0] - np.abs(loc[ins, 0]), h[1] - np.abs(loc[ins, 1])))) if ins.any() else 0.0
        else:
            r, hl = shape[1], shape[2]
            cx = np.clip(loc[:, 0], -hl, hl)
            d = max(0.0, float(r - np.hypot(loc[:, 0] - cx, loc[:, 1]).min()))
        k = "rigid" if kind == "rigid" else "pad"
        out[k] = max(out[k], d)
        each[name] = d
    return (out, each) if per_part else out


def touching_z(design, obj, x, q=0.0):
    """The object's centre height at x where it first touches any part at q coming down (mm)."""
    hit = lambda z: max(contact_depths(design, q, obj, [x, z]).values()) > 0  # noqa: E731
    hi = 80.0
    lo = hi - 0.5
    while not hit(lo):  # step down (the parts are not below everything: a plain bisection can miss them)
        hi, lo = lo, lo - 0.5
        if lo < -60:
            raise ValueError("nothing below")
    for _ in range(30):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if hit(mid) else (lo, mid)
    return hi
