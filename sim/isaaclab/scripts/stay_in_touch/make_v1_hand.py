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
- V1R (pad-rigid-pad): V1 with the PIP a fixed-axis revolute joint under a rigid knuckle flush with the pads
  (:func:`rev`; ``code_v1_rev.json``).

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


PALM_X, PALM_Y, PALM_T = (-0.064, 0.024), (-0.062, 0.012), 4.0e-3  # m: the palm pad footprint (to 6 mm short of the MCP axes) and thickness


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
    import palm_clearance as pc
    full = pc.body_points

    def base_only(d_, name):  # the segments that cannot avoid the palm
        if name.endswith(("_mcp", "_proximal", "_cmc", "_metacarpal")) and name != "thumb_proximal":
            return full(d_, name)
        return np.zeros((0, 3)), np.zeros(0)
    pc.body_points = base_only
    try:
        boxes, cuts, covered = pc.palm_pad_rect_cut(d, PALM_X, PALM_Y, z_face, PALM_T)
    finally:
        pc.body_points = full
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


REV_H, REV_Q_REQ = 8.0e-3, 120.0  # the axis depth below the pad faces (the CFL's pin housings) and the required flexion


def rev(d):
    """V1R (pad-rigid-pad): CoDe v1's finger and hand with the PIP a plain fixed-axis revolute joint, the full-hand
    version of ``sim/drake/joint_geometry.py``'s ``rev_knuckle``. Per finger: the axis REV_H below the pad faces, at the
    middle of the extension gap g0 = 2 REV_H tan(REV_Q_REQ / 2) between the proximal pad's face end and the distal
    pad's face start at q = 0 (the smallest gap that keeps the face ends apart to REV_Q_REQ); the distal phalanx (its
    pad as CoDe v1's, link, tip) moved so, turning by q about the axis; a rigid knuckle on the proximal phalanx, a
    cylinder of radius REV_H about the axis (its palmar side flush with the faces), as wide as the pads: the housing of
    the PIP servo, which a direct-drive joint carries at the axis, so CoDe v1's PIP servo body (visual and collider)
    goes. The four-bar's links, their joints and loops go too; ``<f>_pip_servo`` (proximal -> distal) keeps its name
    and actuator, and ``four_bar[f]`` becomes the identity (ap = pip; a = b = 0, no such joints) so that flexion
    commands map 1:1. The proximal and distal phalanges do not collide with each other (the knuckle reaches into the
    distal link's capsule at the axis; the distal pad stays clear of the knuckle at any angle)."""
    d = copy.deepcopy(d)
    drop = {f"{f}_{s}" for f in FINGERS for s in ("servo_link", "driver_link")}
    bodies = {b["name"]: b for b in d["bodies"]}
    joints = {j["name"]: j for j in d["joints"]}
    g0 = 2 * REV_H * math.tan(math.radians(REV_Q_REQ) / 2)
    rec = {"h_mm": REV_H * 1e3, "q_req_deg": REV_Q_REQ, "g0_mm": g0 * 1e3, "axis_mm": {}, "distal_shift_mm": {},
           "knuckle": "proximal cylinder <f>_knuckle (rigid), radius h, as wide as the pads"}
    for f in FINGERS:
        prox, dist = bodies[f"{f}_proximal"], bodies[f"{f}_distal"]
        pp = next(x for x in prox["boxes"] if x["name"] == f"{f}_proximal_pad")
        dp = next(x for x in dist["boxes"] if x["name"] == f"{f}_distal_pad")
        p_end = np.array([pp["center"][0] + pp["half_extents"][0], pp["center"][1],
                          pp["center"][2] - pp["half_extents"][1]])  # the proximal face's end (palmar face: hand -z)
        d_start = np.array([dp["center"][0] - dp["half_extents"][0], dp["center"][1],
                            dp["center"][2] - dp["half_extents"][1]])
        axis = p_end + np.array([g0 / 2, 0.0, REV_H])
        shift = p_end + np.array([g0, 0.0, 0.0]) - d_start  # the distal face flush with the proximal one, g0 on

        def moved(p):
            return [float(v) for v in np.asarray(p, float) + shift]
        tip = moved(d["tips"][f])
        dist.update(origin=[float(v) for v in axis], com=moved(dist["com"]),
                    capsule={"start": [float(v) for v in axis], "end": moved(dist["capsule"]["end"]),
                             "radius": dist["capsule"]["radius"]})
        for box in dist.get("boxes", []):
            box["center"] = moved(box["center"])
        for item in d.get("visuals") or []:
            if item["body"] == dist["name"]:
                item["position"] = moved(item["position"])
        d["tips"][f] = tip
        prox["cylinders"] = [{"name": f"{f}_knuckle", "center": [float(v) for v in axis], "axis": [0.0, 1.0, 0.0],
                              "radius": REV_H, "half_length": float(pp["half_extents"][2])}]
        js = joints[f"{f}_pip_servo"]
        js.update(parent=prox["name"], child=dist["name"], anchor=[float(v) for v in axis], axis=[0.0, 1.0, 0.0])
        t = d["four_bar"][f]
        js["limits_deg"] = [float(t["pip_deg"][0]), float(t["pip_deg"][-1])]  # the table's range, as V1's servo limits
        js["actuator"] = {**js["actuator"], "zero_deg": 0.0}
        t["ap_deg"] = list(t["pip_deg"])
        t["a_deg"] = [0.0] * len(t["pip_deg"])
        t["b_deg"] = [0.0] * len(t["pip_deg"])
        rec["axis_mm"][f] = [round(float(v) * 1e3, 4) for v in axis]
        rec["distal_shift_mm"][f] = [round(float(v) * 1e3, 4) for v in shift]
    gone = {f"{f}_{j}" for f in FINGERS for j in ("a", "b")}
    d["joints"] = [j for j in d["joints"] if j["name"] not in gone]
    d["bodies"] = [b for b in d["bodies"] if b["name"] not in drop]
    d["loops"] = []
    d["visuals"] = [v for v in d.get("visuals") or [] if not v.get("servo", "").endswith("/pip")]
    pairs = [p for p in d["collision"]["filtered_pairs"] if not (set(p) & drop)]
    pairs += [[f"{f}_proximal", f"{f}_distal"] for f in FINGERS]
    d["collision"]["filtered_pairs"] = pairs
    d["servo_colliders"] = ["fe"]  # the PIP servo is the knuckle now
    d["code_v1"]["rev"] = rec
    return d


def main() -> int:
    base = palm_pad(v1(json.loads(SRC.read_text())))
    base["servo_colliders"] = ["pip", "fe"]  # the MCP flexion servos collide too (user, 2026-12-10)
    OUT.mkdir(parents=True, exist_ok=True)
    for name, d in (("code_v1.json", base), ("code_v1_cont.json", cover(base)), ("code_v1_skin.json", skin(cover(base, crown=0.0))),
                    ("code_v1_rev.json", rev(base))):
        (OUT / name).write_text(json.dumps(d, indent=1))
        print(OUT / name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
