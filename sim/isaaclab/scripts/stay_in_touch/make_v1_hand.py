# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: CoDe v1 (the prototype: pivot 8 mm, pad extension 0, convergence run_004) for the Isaac Lab tasks,
from design/output/stay_in_touch/hand/sit_hand_p8e0.json (design/scripts/stay_in_touch/make_sit_hand.py).

The export draws each four-bar link as one capsule in the finger's mid-plane. CoDe v1 (Onshape) has
- the driver links (export ``servo_link``, A'-B, turned by the PIP servo) on both sides of the finger: two plates at
  y = +-DRIVER_Y (outside the PIP servo body, on its horns, as the CAD), DRIVER_T thick;
- the coupler (export ``driver_link``, A-B', kept clear of the PIP servo body by the optimization) in the middle: one
  plate COUPLER_T thick.
Plates are BAR_H high (the prototype's 6 mm bars) and bowed as the optimization chose them (seeds.csv
``bar_a_bp_sagitta_mm`` for the coupler A-B', ``bar_ap_b_sagitta_mm`` for the driver A'-B; positive bows to the left of
start -> end in x-z, core.morphology.mechanism.linkage.motion.arc_points): each plate is ARC_SEGMENTS boxes along the
arc, extended by the pins' radius at both ends. The links' capsules shrink to a placeholder (no contact).

Variants (hand keys):
- V1  (M0): as built;
- V1P (Baoding's M0): V1 with the palm shell only (the task needs a palm); V1S (Baoding's M3): skin(V1C).
- V1C (M3): the pads extended across the 21.7 mm gap by L_PROX + L_DIST, face flush with the domed pad ends; the
  proximal and distal bodies stop colliding with each other (the extensions slide past each other); and every link
  plate (driver and coupler) sleeved in SLEEVE of elastomer (pad boxes around the plate's boxes): in the planar section
  the flat extensions alone leave the coupler exposed at 55-60 deg (off-pad 42% of squeeze/sweep runs), and with the
  sleeves no run reaches rigid structure off the pads (section 21).
- V1R (pad-rigid-pad): V1's hand with 2R-DD fingers, the serial 2R with its PIP servo on the joint, from the study's
  native design at CoDe v1's pad height (:func:`rev`; ``code_v1_rev.json``).

    uv run python scripts/stay_in_touch/make_v1_hand.py
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
SRC = ROOT / "design/output/stay_in_touch/hand/sit_hand_p8e0.json"
OUT = Path(__file__).resolve().parents[2] / "logs" / "stay_in_touch" / "hands"
FINGERS = ("index", "middle", "ring")
BAR_H, PIN_R = 6.0e-3, 4.0e-3
DRIVER_Y, DRIVER_T, COUPLER_T = 12.0e-3, 1.5e-3, 4.0e-3  # drivers outside the PIP servo (body +-11 mm along its shaft), as the CAD; 25 mm finger pitch
L_PROX, L_DIST, CROWN = 11.0e-3, 11.0e-3, 1.0e-3
LINKAGE_COLLISION = False  # user, 2026-12-10: the linkage (driver and coupler) does not collide in any CoDe v1 variant;
# the plate and sleeve code below stays for reference (LINKAGE_COLLISION = True rebuilds the bowed plates)
ARC_SEGMENTS = 3  # boxes per bowed plate
SLEEVE = 2.0e-3
LINKS = ("proximal", "distal", "servo_link", "driver_link")  # the fingers' segments and links: with the MCP joints
# held (the walk), different fingers move in parallel planes and never meet, so their pairs are filtered, in V1 and V1C
# alike (otherwise MJWarp's narrowphase buffers, sized by geom pairs x worlds, ran out of GPU memory at 4096 environments
# with bowed plates and the bridge pads). Object contacts are unchanged.
SEEDS = ROOT / "design/output/linkage/config/convergence/portfolio_001/seeds.csv"


def arc_xz(s, e, sagitta, n=ARC_SEGMENTS):
    """Points (x, z) along the arc from s to e whose middle is ``sagitta`` off the chord, to its left when positive
    (the design's convention)."""
    s2, e2 = np.array([s[0], s[2]]), np.array([e[0], e[2]])
    t = np.linspace(0.0, 1.0, n + 1)
    if abs(sagitta) < 1e-12:
        return s2[None] + (e2 - s2)[None] * t[:, None]
    ch = e2 - s2
    L = float(np.linalg.norm(ch))
    left = np.array([-ch[1], ch[0]]) / L
    r = (L ** 2 / 4 + sagitta ** 2) / (2 * abs(sagitta))
    c = (s2 + e2) / 2 + left * (sagitta - math.copysign(r, sagitta))
    a0 = math.atan2(*(s2 - c)[::-1])
    a1 = math.atan2(*(e2 - c)[::-1])
    sw = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    ang = a0 + sw * t
    return c[None] + r * np.stack([np.cos(ang), np.sin(ang)], 1)


def plate(name, s, e, y, t, sagitta=0.0):
    """A bowed plate as boxes along the arc s -> e (hand frame, m), y offset across the finger, t thick."""
    pts = arc_xz(s, e, sagitta)
    out = []
    for k in range(len(pts) - 1):
        a, b = pts[k], pts[k + 1]
        u = b - a
        L = float(np.linalg.norm(u))
        ext0 = PIN_R if k == 0 else 0.0
        ext1 = PIN_R if k == len(pts) - 2 else 0.0
        un = u / L
        a, b = a - un * ext0, b + un * ext1
        th = math.atan2(-un[1], un[0])
        c = (a + b) / 2
        out.append({"name": f"{name}_{k}", "center": [float(c[0]), float(s[1] + y), float(c[1])],
                    "quat_wxyz": [math.cos(th / 2), 0.0, math.sin(th / 2), 0.0],
                    "half_extents": [float(np.linalg.norm(b - a)) / 2 + 2.0e-4, t / 2, BAR_H / 2]})
    return out


def sagittas():
    import csv
    row = next(r for r in csv.DictReader(SEEDS.open()) if "balanced" in r["seed_role"].split(";"))
    return float(row["bar_a_bp_sagitta_mm"]) * 1e-3, float(row["bar_ap_b_sagitta_mm"]) * 1e-3


def v1(d):
    d = copy.deepcopy(d)
    bodies = {b["name"]: b for b in d["bodies"]}
    sag_coupler, sag_driver = sagittas()
    for f in FINGERS:
        for seg, sag, plates in (("servo_link", sag_driver, [("driver_plate_l", +DRIVER_Y, DRIVER_T),
                                                             ("driver_plate_r", -DRIVER_Y, DRIVER_T)]),
                                 ("driver_link", sag_coupler, [("coupler_plate", 0.0, COUPLER_T)])):
            b = bodies[f"{f}_{seg}"]
            cap = b["capsule"]
            s, e = np.array(cap["start"], float), np.array(cap["end"], float)
            b.setdefault("boxes", [])
            if LINKAGE_COLLISION:
                for nm, y, t in plates:
                    b["boxes"] += plate(f"{f}_{nm}", s, e, y, t, sag)
            cap["radius"] = 2.0e-4  # placeholder: the plates collide
    for i, f1 in enumerate(FINGERS):
        for f2 in FINGERS[i + 1:]:
            for l1 in LINKS:
                for l2 in LINKS:
                    d["collision"]["filtered_pairs"].append([f"{f1}_{l1}", f"{f2}_{l2}"])
    d["code_v1"] = {"from": str(SRC.relative_to(ROOT)), "driver_links": "both sides (export servo_link, A'-B)",
                    "coupler": "middle (export driver_link, A-B')", "bar_h_mm": BAR_H * 1e3,
                    "driver_y_mm": DRIVER_Y * 1e3,
                    "sagitta_mm": {"coupler_a_bp": sag_coupler * 1e3, "driver_ap_b": sag_driver * 1e3},
                    "linkage_collision": LINKAGE_COLLISION, "original_pads": [f"{f}_{s}_pad" for f in FINGERS
                                                                   for s in ("proximal", "distal")]}
    return d


def cover(d, crown=CROWN):
    """``crown``: how far the bridge face sits below the pads' nominal face (the walk's domed pads end CROWN lower;
    the skin's pads, crowned across their width only, keep their full height at the ends: 0)."""
    d = copy.deepcopy(d)
    bodies = {b["name"]: b for b in d["bodies"]}
    for f in FINGERS:
        for seg, sign, L in (("proximal", +1, L_PROX), ("distal", -1, L_DIST)):
            b = bodies[f"{f}_{seg}"]
            pad = next(x for x in b["boxes"] if x["name"] == f"{f}_{seg}_pad")
            c = np.array(pad["center"], float)
            c[0] += sign * (pad["half_extents"][0] + L / 2)
            c[2] += crown / 2
            b["boxes"].append({"name": f"{f}_{seg}_bridge_pad", "center": c.tolist(), "quat_wxyz": pad["quat_wxyz"],
                               "half_extents": [L / 2, pad["half_extents"][1] - crown / 2, pad["half_extents"][2]]})
        d["collision"]["filtered_pairs"].append([f"{f}_proximal", f"{f}_distal"])
        sag_coupler, sag_driver = sagittas()
        for seg, sag, plates in () if not LINKAGE_COLLISION else (("servo_link", sag_driver, (("driver_plate_l", +DRIVER_Y, DRIVER_T),
                                                             ("driver_plate_r", -DRIVER_Y, DRIVER_T))),
                                 ("driver_link", sag_coupler, (("coupler_plate", 0.0, COUPLER_T),))):
            b = bodies[f"{f}_{seg}"]
            cap = b["capsule"]
            s_, e_ = np.array(cap["start"], float), np.array(cap["end"], float)
            u = e_ - s_
            L = float(np.linalg.norm(u))
            th = math.atan2(-u[2], u[0])
            left = np.array([-u[2], 0.0, u[0]]) / L  # the bow's side in x-z (the design's left of start -> end)
            for nm, y, t in plates:  # one box per plate around its whole bowed extent (fewer geoms)
                c = (s_ + e_) / 2 + left * sag / 2
                c[1] += y
                b["boxes"].append({"name": f"{f}_{nm}_sleeve_pad", "center": c.tolist(),
                                   "quat_wxyz": [math.cos(th / 2), 0.0, math.sin(th / 2), 0.0],
                                   "half_extents": [L / 2 + PIN_R + SLEEVE, t / 2 + SLEEVE,
                                                    BAR_H / 2 + abs(sag) / 2 + SLEEVE]})
    d["code_v1"]["bridge_mm"] = [L_PROX * 1e3, L_DIST * 1e3]
    d["code_v1"]["sleeve_mm"] = SLEEVE * 1e3
    return d


MCP_COVER_X, MCP_COVER_T, TIP_CAP = (-0.0100, 0.0100), 3.0e-3, 6.0e-3  # m


def envelope(d):
    """V1E: V1C with the pad chain's two ends closed (section 28, hypothesis 1): a pad over each MCP flexion servo
    housing, which stands 1.5 mm proud of the proximal pad's face over the pad's first 9.5 mm (MCP_COVER_X about the
    pad's start, MCP_COVER_T of elastomer on the housing's face; on the MCP body), and a cap around the fingertip, where
    the distal bone's capsule passes the distal pad's end by its radius (TIP_CAP long, from the pad's face to the bone's
    back; on the distal body)."""
    d = copy.deepcopy(d)
    bodies = {b["name"]: b for b in d["bodies"]}
    for f in FINGERS:
        pad = next(x for x in bodies[f"{f}_proximal"]["boxes"] if x["name"] == f"{f}_proximal_pad")
        c, h = np.array(pad["center"], float), pad["half_extents"]
        start, face = c[0] - h[0], c[2] - h[1]  # the pad's start and its nominal face (palmar: -z)
        proud = 1.5e-3
        bodies[f"{f}_mcp"].setdefault("boxes", []).append({
            "name": f"{f}_mcp_cover_pad", "quat_wxyz": pad["quat_wxyz"],
            "center": [start + sum(MCP_COVER_X) / 2, c[1], face - proud - MCP_COVER_T / 2],
            "half_extents": [(MCP_COVER_X[1] - MCP_COVER_X[0]) / 2, MCP_COVER_T / 2, h[2]]})
        pad = next(x for x in bodies[f"{f}_distal"]["boxes"] if x["name"] == f"{f}_distal_pad")
        c, h = np.array(pad["center"], float), pad["half_extents"]
        cap = bodies[f"{f}_distal"]["capsule"]
        lo, hi = c[2] - h[1], max(cap["start"][2], cap["end"][2]) + cap["radius"]  # pad face .. the bone's back
        bodies[f"{f}_distal"]["boxes"].append({
            "name": f"{f}_tip_cap_pad", "quat_wxyz": pad["quat_wxyz"],
            "center": [c[0] + h[0] + TIP_CAP / 2, c[1], (lo + hi) / 2], "half_extents": [TIP_CAP / 2, (hi - lo) / 2, h[2]]})
    d["code_v1"]["envelope"] = {"mcp_cover_x_mm": [v * 1e3 for v in MCP_COVER_X], "mcp_cover_t_mm": MCP_COVER_T * 1e3,
                                "tip_cap_mm": TIP_CAP * 1e3}
    return d


TIP_BACK, TIP_DORSAL = 3.0e-3, 10.0e-3  # m


def tip_pad(d):
    """A fingertip pad like a human finger's (user, 2026-12-10, with the Onshape v1 finger, whose distal pad goes
    round the fingertip): the front half of an ellipsoid on the distal body, pad class. Its centre is in the pad's
    mounting plane TIP_BACK before the pad's end; its lateral and forward semi-axes are the pad's half width (a
    half circle seen from the palm), its palmar semi-axis the pad's thickness (so its section where it starts is the
    pad's own half-ellipse section, ``PadProfile(ellipse_mm=thickness, across_width=True)``, and the two join without
    a step), its dorsal semi-axis TIP_DORSAL (over the bone's end). The distal pad's box ends where the tip starts."""
    d = copy.deepcopy(d)
    bodies = {b["name"]: b for b in d["bodies"]}
    az = np.radians(np.linspace(-90.0, 90.0, 7))
    for f in FINGERS:
        body = bodies[f"{f}_distal"]
        pad = next(x for x in body["boxes"] if x["name"] == f"{f}_distal_pad")
        c, h = np.array(pad["center"], float), list(pad["half_extents"])
        xs, mount = c[0] + h[0] - TIP_BACK, c[2] + h[1]  # where the tip starts; the mounting plane (palmar: -z)
        pad["center"], pad["half_extents"] = [c[0] - TIP_BACK / 2, c[1], c[2]], [h[0] - TIP_BACK / 2, h[1], h[2]]
        pts = [[xs, c[1], mount - 2 * h[1]], [xs, c[1], mount + TIP_DORSAL]]  # the palmar and dorsal poles
        for el, sz in [(e, -2 * h[1]) for e in np.radians((70.0, 45.0, 20.0))] + [(0.0, 0.0)] + [(e, TIP_DORSAL) for e in np.radians((25.0, 50.0, 72.0))]:
            for a in az:
                pts.append([xs + h[2] * math.cos(el) * math.cos(a), c[1] + h[2] * math.cos(el) * math.sin(a), mount + sz * math.sin(el)])
        body.setdefault("hulls", []).append({"name": f"{f}_tip_pad", "points": pts})
    d["code_v1"]["tip_pad"] = {"back_mm": TIP_BACK * 1e3, "dorsal_mm": TIP_DORSAL * 1e3, "shape": "front half of an ellipsoid"}
    return d


MCP_CLEAR = 9.5e-3  # m


def cad_start(d):
    """The proximal pad started where the Onshape v1 finger starts it, after the MCP flexion servo housing's bracket
    (section 33: in the description the pad overlaps the housing by MCP_CLEAR; in the CAD it does not). The pad is
    shortened from its MCP end; nothing else moves. A test variant: the description's pad start comes from the design
    export and is not changed there."""
    d = copy.deepcopy(d)
    for body in d["bodies"]:
        for box in body.get("boxes", []):
            if box["name"].endswith("_proximal_pad") and not box["name"].startswith("thumb"):
                box["center"] = [box["center"][0] + MCP_CLEAR / 2, box["center"][1], box["center"][2]]
                box["half_extents"] = [box["half_extents"][0] - MCP_CLEAR / 2, box["half_extents"][1], box["half_extents"][2]]
    d["code_v1"]["cad_start_mm"] = MCP_CLEAR * 1e3
    return d


WAVE_LAMBDA, WAVE_AMP = 8.0e-3, 0.4e-3  # m


def wave(d, lam=WAVE_LAMBDA, amp=WAVE_AMP):
    """V1W: V1E with the pad faces (the six pads and their bridges, bridges flush) as a sine wave
    z = amp sin(2 pi x / lam) sin(2 pi y / lam) (user, 2026-12-10; section 32). The simulator collides convex pieces
    only, so the troughs cannot be hollow: every positive crest is its own pad, a dome 2 amp high on a half-wavelength
    cell that comes down to the base at the cell's edges, and the base is a flat pad at the trough level, which keeps
    the pad's name (the tasks' face frame reads it: heights are from the trough level). The face is
    2 amp max(0, sin sin): crests as the wave's, 2 amp of relief, continuous, flat between the crests. Crest tops stay
    at the pad's nominal face. The cells are fitted to each pad's length and width (cell size <= lam / 2)."""
    d = copy.deepcopy(d)
    crests = []
    for body in d["bodies"]:
        out = []
        for box in body.get("boxes", []):
            if not (box["name"].endswith("_proximal_pad") or box["name"].endswith("_distal_pad") or box["name"].endswith("_bridge_pad")):
                out.append(box)
                continue
            c, (hx, hy, hz) = np.array(box["center"], float), box["half_extents"]
            face = c[2] - hy  # palmar: -z
            stem = box["name"][:-4]
            out.append({**box, "center": [c[0], c[1], c[2] + amp], "half_extents": [hx, hy - amp, hz]})
            nx, ny = math.ceil(2 * hx / (lam / 2)), math.ceil(2 * hz / (lam / 2))
            cx, cy = 2 * hx / nx, 2 * hz / ny
            for i in range(nx):
                for j in range(ny):
                    if (i + j) % 2:
                        continue
                    name = f"{stem}_w{i}_{j}_pad"
                    out.append({"name": name, "quat_wxyz": box["quat_wxyz"],
                                "center": [c[0] - hx + (i + 0.5) * cx, c[1] - hz + (j + 0.5) * cy, face + 2 * amp + 1e-4],
                                "half_extents": [cx / 2, 2 * amp + 1e-4, cy / 2]})
                    crests.append(name)
        if "boxes" in body:
            body["boxes"] = out
    d["code_v1"]["original_pads"] = crests
    d["code_v1"]["wave"] = {"lambda_mm": lam * 1e3, "amp_mm": amp * 1e3, "crests": len(crests)}
    return d


def bumps(d, pitch=6.0, radius=1.5, relief=0.8, arrangement="staggered"):
    """SiT Study 2 Experiment D: V1E with the pad faces (six pads and bridges) as sphere-bump arrays (the coupon's
    ``bump_s6``: staggered, pitch 6 mm, R 1.5 mm, relief 0.8 mm). Each pad box keeps its name and becomes the base,
    its palmar face raised by the relief; the bumps are sphere primitives whose apexes sit on the pad's nominal face.
    Bump centres from the geometry SSoT (``core.contact_surface.surface.bump_centres``) for each pad's own length and
    width, so the layout rule is the coupon's."""
    import sys as _sys
    _sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "design"))
    from core.contact_surface import PadGeometry
    from core.contact_surface.surface import bump_centres
    d = copy.deepcopy(d)
    names, mm = [], 1e-3
    for body in d["bodies"]:
        out, sph = [], []
        for box in body.get("boxes", []):
            if not (box["name"].endswith("_proximal_pad") or box["name"].endswith("_distal_pad") or box["name"].endswith("_bridge_pad")):
                out.append(box)
                continue
            c, (hx, hy, hz) = np.array(box["center"], float), box["half_extents"]
            face = c[2] - hy  # palmar: -z
            out.append({**box, "center": [c[0], c[1], c[2] + relief * mm / 2], "half_extents": [hx, hy - relief * mm / 2, hz]})
            nx = int(np.floor((hx / mm - radius) / pitch)); ny = int(np.floor((hz / mm - radius) / pitch))
            g = PadGeometry("bump", length_mm=2 * hx / mm, width_mm=2 * hz / mm, thickness_mm=2 * hy / mm, bump_radius_mm=radius, relief_mm=relief,
                            pitch_mm=pitch, bump_grid_mm=(-nx * pitch, nx * pitch, -ny * pitch, ny * pitch), arrangement=arrangement)
            stem = box["name"][:-4]
            for i, (x, y) in enumerate(bump_centres(g)):
                name = f"{stem}_b{i}_pad"
                sph.append({"name": name, "center": [c[0] + x * mm, c[1] + y * mm, face + radius * mm], "radius": radius * mm})
                names.append(name)
        if "boxes" in body:
            body["boxes"] = out
        if sph:
            body["spheres"] = body.get("spheres", []) + sph
    d["code_v1"]["original_pads"] = names
    d["code_v1"]["bumps"] = {"pitch_mm": pitch, "radius_mm": radius, "relief_mm": relief, "arrangement": arrangement, "count": len(names)}
    return d


PALM_X, PALM_Y, PALM_T = (-0.064, 0.024), (-0.062, 0.012), 4.0e-3  # m: the palm pad footprint (to 6 mm short of the MCP axes) and thickness


def palm_cut(d):
    """The palm pad's boxes, void rectangles and covered share for ``d``'s swept base segments, the ones that cannot
    avoid the palm (:func:`palm_pad`)."""
    heel = next(h for b in d["bodies"] if b["name"] == "palm" for h in b["housing"] if h["name"] == "palm_heel")
    z_face = heel["center"][2] - heel["half_extents"][2]
    import palm_clearance as pc
    full = pc.body_points

    def base_only(d_, name):
        if name.endswith(("_mcp", "_proximal", "_cmc", "_metacarpal")) and name != "thumb_proximal":
            return full(d_, name)
        return np.zeros((0, 3)), np.zeros(0)
    pc.body_points = base_only
    try:
        return pc.palm_pad_rect_cut(d, PALM_X, PALM_Y, z_face, PALM_T)
    finally:
        pc.body_points = full


def palm_pad(d):
    """The palm pad every CoDe v1 variant has (user, 2026-12-10): PALM_T of elastomer under the heel's palmar face over
    the footprint PALM_X x PALM_Y, with a void wherever the digits' base segments sweep (MCP bodies and proximal
    phalanges with their servos over MCP abduction/flexion and PIP; the thumb's CMC and metacarpal over their limits;
    2 mm clear, ``palm_clearance.py``), cut as plain rectangles (user), as the Atlas hand's palm is recessed for its digits. The distal phalanges and
    the thumb's outer segments may still meet it (a fist), as on a real hand."""  # noqa: D401
    d = copy.deepcopy(d)
    palm = next(b for b in d["bodies"] if b["name"] == "palm")
    heel = next(h for h in palm["housing"] if h["name"] == "palm_heel")
    z_face = heel["center"][2] - heel["half_extents"][2]  # the heel's palmar face (hand -z)
    boxes, cuts, covered = palm_cut(d)
    import palm_clearance as pc
    palm.setdefault("boxes", []).extend(boxes)
    d["code_v1"]["palm_pad"] = {"x_mm": [v * 1e3 for v in PALM_X], "y_mm": [v * 1e3 for v in PALM_Y],
                                "t_mm": PALM_T * 1e3, "face_z_mm": (z_face - PALM_T) * 1e3, "boxes": len(boxes),
                                "cuts_mm": [[round(v * 1e3, 1) for v in c] for c in cuts], "covered": float(covered),
                                "clear_mm": pc.CLEAR * 1e3}
    return d


def skin(d, servo=True):
    """CoDe v1 skin (Atlas-like; the linkage (driver and coupler) does not collide; the tasks give every pad a 2 mm crown across its width only, so the surface stays
    level along the finger and over the joint): V1C with full-height bridges plus a palm shell (one pad over the palmar side of the palm housing, heel to the
    MCPs, the fingers' full width including the driver links, PALM_T thick under the heel's palmar face) and an
    elastomer skin on the PIP servo housings (their colliders take the pad contact class)."""
    d = copy.deepcopy(d)
    for body in d["bodies"]:  # the linkage does not collide (user, 2026-12-10): no plates, no sleeves; the links'
        # capsules stay 0.2 mm placeholders
        if body["name"].endswith(("_servo_link", "_driver_link")):
            body["boxes"] = []
    d["servo_collider_pad"] = bool(servo)
    d["code_v1"]["skin"] = {"servo_skin": bool(servo), "linkage_collision": False}
    return d


REV_SRC = ROOT / "design/output/stay_in_touch/hand/2r_dd_q120_h4.json"  # design/scripts/stay_in_touch/make_2r_dd_finger.py
BONE_R = 4.0e-3  # the phalanges' bone capsules, as CoDe v1's


def servo_quat(tilt_deg):
    """The description's servo frame (shaft +Z, body along -Y) with the shaft along hand +y and the body lying back
    along -x turned dorsally by ``tilt_deg`` (the design's ``servo_rear``): Ry(tilt - 90 deg) Rx(-90 deg), as the
    export's PIP servo items."""
    b, a = math.radians(tilt_deg - 90.0) / 2, -math.pi / 4
    return [math.cos(b) * math.cos(a), math.cos(b) * math.sin(a), math.sin(b) * math.cos(a), -math.sin(b) * math.sin(a)]


def rev(d):
    """V1R (pad-rigid-pad): CoDe v1's hand with the fingers the 2R-DD's, the serial 2R whose PIP servo sits on the
    joint, as the study's native search finds it at CoDe v1's pad height and flexion (``REV_SRC``; the solids are the
    design code's, ``core.optimization.revolute.evaluate.geometry``). Per finger, from the MCP flexion axis O (CoDe
    v1's) along the link line: the PIP axis at the design's |OA|; the distal phalanx of the design's |AC|, turning by
    q about the axis; each pad at the design's span and mounting depth below its link line, with CoDe v1's width (and
    the design's height, CoDe v1's 4 mm); the PIP servo body on the proximal phalanx, its shaft on the axis and its
    body laid back at the design's tilt: the description's ``<f>_pip_servo_body`` item moved there, so the builder
    makes it a rigid convex collider (its D-shaped section is the design's servo outline, checked here) and the
    visuals draw it. The housing's round front stands proud of both pad faces at the joint: the joint surface is
    pad-rigid-pad. The four-bar's links, their joints and loops go; ``<f>_pip_servo`` (proximal -> distal) keeps its
    name and actuator, and ``four_bar[f]`` becomes the identity (ap = pip; a = b = 0, no such joints) so that flexion
    commands map 1:1. The proximal and distal phalanges do not collide with each other (the design keeps the distal
    pad off the housing and off the proximal pad up to its q_max). Bone capsules of BONE_R along each phalanx, moved
    dorsally where the pad mounts shallower than BONE_R so that the bone lies on the pad's back as CoDe v1's does
    (the distal pad mounts on the link line). Masses are CoDe v1's proximal and distal ones (the two dropped 3 g
    links are not redistributed); the centres of mass at the middle of O-A (the servo's shaft now on A) and of A-C."""
    d = copy.deepcopy(d)
    g = json.loads(REV_SRC.read_text())
    drop = {f"{f}_{s}" for f in FINGERS for s in ("servo_link", "driver_link")}
    bodies = {b["name"]: b for b in d["bodies"]}
    joints = {j["name"]: j for j in d["joints"]}
    pp_, dp_, sv = g["proximal_pad"], g["distal_pad"], g["pip_servo"]
    shape = d["servo"]["shape"]
    if (sv["attached_to"] != "proximal" or shape["type"] != "d_extrusion" or sv["front_mm"] != 0.0
            or max(abs(shape["radius"] * 1e3 - sv["radius_mm"]), abs(shape["radius"] * 1e3 - sv["cap_mm"]),
                   abs(shape["rear_extent"] * 1e3 - sv["rear_extent_mm"]), abs(shape["depth"] * 1e3 - sv["depth_mm"])) > 1e-9):
        raise SystemExit("the description's servo shape is not the design's PIP servo body")
    quat = servo_quat(sv["tilt_deg"])
    w, x, y, z = quat  # the design's outline against the collider's section (the servo frame's x-y plane, in x-z)
    ex = np.array([1 - 2 * (y * y + z * z), 2 * (x * z - y * w)])
    ey = np.array([2 * (x * y - z * w), 2 * (y * z + x * w)])
    out = (np.asarray(sv["outline"]) - np.asarray(sv["pivot"])) @ np.stack([ex, ey], 1)  # in the servo frame's x, y
    r_, rear_ = sv["radius_mm"], sv["rear_extent_mm"]
    inside = np.where(out[:, 1] > 0, np.hypot(out[:, 0], out[:, 1]) - r_,
                      np.maximum(np.abs(out[:, 0]) - r_, -out[:, 1] - rear_))
    if inside.max() > 1e-6 or out[:, 1].min() > -rear_ + 1e-6 or np.hypot(out[:, 0], out[:, 1]).max() < r_ - 1e-6:
        raise SystemExit(f"the servo collider's section is not the design's outline ({inside.max():.3g} mm)")
    h_pad = {"proximal": pp_["height_mm"], "distal": dp_["height_mm"]}
    if any(abs(h - d["pads"]["thickness_mm"]) > 1e-9 for h in h_pad.values()):
        raise SystemExit("the design's pad height is not CoDe v1's")
    rec = {"from": str(REV_SRC.relative_to(ROOT)), "source": g["source"], "design": g["design"],
           "l1_mm": g["l1_mm"], "l2_mm": g["l2_mm"], "finger_length_mm": g["finger_length_mm"],
           "proximal_pad_mm": {k: pp_[k] for k in ("start_mm", "end_mm", "length_mm", "mount_depth_mm", "face_depth_mm")},
           "distal_pad_mm": {k: dp_[k] for k in ("start_from_axis_mm", "end_from_axis_mm", "length_mm",
                                                 "mount_depth_mm", "face_depth_mm")},
           "pip_servo": {"body": "proximal", "tilt_deg": sv["tilt_deg"], "depth_mm": sv["depth_mm"],
                         "past_proximal_face_mm": sv["past_proximal_face_mm"],
                         "past_distal_face_mm": sv["past_distal_face_mm"],
                         "collider": "<f>_pip_servo_body (rigid convex hull of the servo body, shaft on the axis)"},
           "c_pad_mean": g["c_pad_mean"], "q_max_deg": g["q_max_deg"],
           "pad_length_over_finger_length": g["pad_length_over_finger_length"],
           "face_end_gap_q0_mm": g["kinematics"][0]["face_end_gap_mm"], "face_end_gap_x_q0_mm": g["face_end_gap_x_mm"],
           "kinematics": g["kinematics"], "contact_starts_deg": g["contact_starts_deg"],
           "bone_radius_mm": BONE_R * 1e3, "axis_mm": {}, "tip_mm": {},
           "mass": "CoDe v1's proximal and distal masses; com at the middle of O-A and of A-C"}
    half_w = d["pads"]["width_mm"] * 1e-3 / 2
    for f in FINGERS:
        prox, dist = bodies[f"{f}_proximal"], bodies[f"{f}_distal"]
        O = np.array(joints[f"{f}_fe"]["anchor"], float)  # noqa: E741

        def at(x_mm, z_mm, O=O):
            return [float(v) for v in O + np.array([x_mm, 0.0, z_mm]) * 1e-3]
        axis, tip = at(g["axis"][0], g["axis"][1]), at(g["l1_mm"] + g["l2_mm"], g["axis"][1])
        for body, pad, x0, x1, x_off in ((prox, pp_, pp_["start_mm"], pp_["end_mm"], 0.0),
                                         (dist, dp_, dp_["start_from_axis_mm"], dp_["end_from_axis_mm"], g["l1_mm"])):
            seg = body["name"].split("_")[-1]
            box = next(b for b in body["boxes"] if b["name"] == f"{f}_{seg}_pad")
            if len(body["boxes"]) != 1:
                raise SystemExit(f"{body['name']}: boxes other than its pad")
            box["center"] = at(x_off + (x0 + x1) / 2, g["axis"][1] * (seg == "distal") - pad["mount_depth_mm"] - pad["height_mm"] / 2)
            box["half_extents"] = [(x1 - x0) * 1e-3 / 2, pad["height_mm"] * 1e-3 / 2, half_w]
            lift = max(0.0, BONE_R * 1e3 - pad["mount_depth_mm"])  # the bone on the pad's back
            s_, e_ = ((0.0, g["l1_mm"]) if seg == "proximal" else (g["l1_mm"], g["l1_mm"] + g["l2_mm"]))
            body["capsule"] = {"start": at(s_, lift), "end": at(e_, lift), "radius": BONE_R}
            body["com"] = at((s_ + e_) / 2, 0.0)
            rec.setdefault("bone_lift_mm", {})[seg] = lift
        dist["origin"] = axis
        d["tips"][f] = tip
        item = next(v for v in d["visuals"] if v.get("servo") == f"{f}/pip")
        item.update(body=prox["name"], position=axis, quat_wxyz=[round(v, 9) for v in quat])
        js = joints[f"{f}_pip_servo"]
        js.update(parent=prox["name"], child=dist["name"], anchor=axis, axis=[0.0, 1.0, 0.0])
        t = d["four_bar"][f]
        js["limits_deg"] = [float(t["pip_deg"][0]), float(t["pip_deg"][-1])]  # the table's range, as V1's servo limits
        js["actuator"] = {**js["actuator"], "zero_deg": 0.0}
        t["ap_deg"] = list(t["pip_deg"])
        t["a_deg"] = [0.0] * len(t["pip_deg"])
        t["b_deg"] = [0.0] * len(t["pip_deg"])
        rec["axis_mm"][f] = [round(v * 1e3, 4) for v in axis]
        rec["tip_mm"][f] = [round(v * 1e3, 4) for v in tip]
    d["pads"] = {**d["pads"], "proximal_start_mm": pp_["start_mm"], "proximal_end_mm": pp_["end_mm"],
                 "distal_start_mm": dp_["start_from_axis_mm"], "distal_end_mm": dp_["end_from_axis_mm"],
                 "mount_offset_mm": pp_["mount_depth_mm"], "distal_mount_offset_mm": dp_["mount_depth_mm"]}
    # the palm pad against V1R's own base segments (the four-bar's bodies and joints still there for the sweep; they
    # carry nothing that counts): V1's void if it is the same, else V1R's own by the same rule
    palm = bodies["palm"]
    boxes, cuts, covered = palm_cut(d)
    cuts_mm = [[round(v * 1e3, 1) for v in c] for c in cuts]
    rec["palm_pad"] = {"cuts_mm": cuts_mm, "same_as_v1": cuts_mm == d["code_v1"]["palm_pad"]["cuts_mm"]}
    if not rec["palm_pad"]["same_as_v1"]:
        palm["boxes"] = [b for b in palm["boxes"] if not b["name"].startswith("palm_pad")] + boxes
        d["code_v1"]["palm_pad"] = {**d["code_v1"]["palm_pad"], "boxes": len(boxes), "cuts_mm": cuts_mm,
                                    "covered": float(covered)}
    gone = {f"{f}_{j}" for f in FINGERS for j in ("a", "b")}
    d["joints"] = [j for j in d["joints"] if j["name"] not in gone]
    d["bodies"] = [b for b in d["bodies"] if b["name"] not in drop]
    d["loops"] = []
    pairs = [p for p in d["collision"]["filtered_pairs"] if not (set(p) & drop)]
    pairs += [[f"{f}_proximal", f"{f}_distal"] for f in FINGERS]
    d["collision"]["filtered_pairs"] = pairs
    d["servo_colliders"] = ["pip", "fe"]  # the PIP servo's housing at the joint, and the MCP flexion servos as V1's
    d["code_v1"]["rev"] = rec
    return d


def main() -> int:
    base = palm_pad(v1(json.loads(SRC.read_text())))
    base["servo_colliders"] = ["pip", "fe"]  # the MCP flexion servos collide too (user, 2026-12-10)
    OUT.mkdir(parents=True, exist_ok=True)
    for name, d in (("code_v1.json", base), ("code_v1_cont.json", cover(base)), ("code_v1_env.json", envelope(cover(base))), ("code_v1_wave.json", wave(envelope(cover(base, crown=0.0)))),
                    ("code_v1_bump_s6.json", bumps(envelope(cover(base, crown=0.0)))),
                    # the pad-shape comparison (section 32): the bridge's face at the pad ends' height for a flat pad
                    # (crown 0) and a 3 mm dome; run with CODE_WALK_CROWN_MM=0 / 3
                    ("code_v1_env_flat.json", envelope(cover(base, crown=0.0))), ("code_v1_env_dome3.json", envelope(cover(base, crown=3.0e-3))),
                    ("code_v1_skin.json", skin(cover(base, crown=0.0))),
                    # set B (section 33): the CAD's fingertip pad on every hand, no MCP cover, bridges at the pads' height
                    ("code_v1b.json", tip_pad(base)), ("code_v1b_cont.json", tip_pad(cover(base, crown=0.0))),
                    ("code_v1b_rev.json", tip_pad(rev(base))),
                    ("code_v1b_cont_cadstart.json", cad_start(tip_pad(cover(base, crown=0.0)))),
                    ("code_v1_rev.json", rev(base))):
        (OUT / name).write_text(json.dumps(d, indent=1))
        print(OUT / name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
