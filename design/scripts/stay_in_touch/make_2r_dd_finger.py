#!/usr/bin/env python3
"""Stay in Touch: the 2R-DD finger (serial 2R, its PIP servo on the joint) for the revolute baseline hand V1R, as the
study's native search finds it at CoDe v1's pad (pad height 4 mm, required flexion 120 deg, finger length 90 mm):

    OPTIMIZE_WORKERS=4 python scripts/optimize/run.py scripts/study/2r_dd.yaml \
        --set goal.motion.required_flexion_deg=120 --set goal.pads.proximal.height_mm=4 \
        --set goal.pads.distal.height_mm=4 --set goal.alignment.contact_faces=true --set output=output/stay_in_touch/2r_dd --tag sit_q120_h4_aligned
    conda run -n cmd python scripts/stay_in_touch/make_2r_dd_finger.py

Reads the portfolio's balanced seed (the best C_pad), re-evaluates it under the run's own config and writes the
finger's solids as the design code has them (``core.optimization.revolute.evaluate.geometry``) to
``output/stay_in_touch/hand/2r_dd_q120_h4.json``: the simulated hand (``sim/isaaclab/scripts/stay_in_touch/
make_v1_hand.py``, ``rev``) reads the pads, the joint and the servo housing from it. Frame: the design's side view,
``O`` (the MCP flexion axis) at the origin, ``x`` along the proximal link line toward the fingertip, ``z`` dorsal; mm.
The distal pad is given in the distal frame (``u`` from the joint ``A`` along ``A -> C``, ``v`` dorsal), which is the
proximal frame moved to ``A`` at q = 0. The servo body is fixed to the proximal segment.
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from core.morphology.mechanism.revolute import solids  # noqa: E402
from core.morphology.mechanism.revolute.solids import VARIABLE_NAMES  # noqa: E402
from core.optimization.linkage.mechanism import resolve_preset  # noqa: E402
from core.optimization.mechanism import mechanism, read_config_file  # noqa: E402
from core.optimization.revolute.evaluate import evaluate, geometry, joint_checks  # noqa: E402

RUN = ROOT / "output" / "stay_in_touch" / "2r_dd" / "revolute" / "2r_dd_sit_q120_h4_aligned"  # contact faces aligned, as CoDe v1 (goal.alignment.contact_faces=true)
OUT = ROOT / "output" / "stay_in_touch" / "hand" / "2r_dd_q120_h4.json"
ROLE = "balanced"
TABLE_DEG = (0.0, 30.0, 60.0, 90.0, 120.0)


def segment_gap(p0, p1, q0, q1) -> float:
    """Least distance between the segments p0-p1 and q0-q1 (2D; 0 when they cross)."""

    def point(p, a, b):
        ab = b - a
        t = float(np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0))
        return float(np.linalg.norm(p - (a + t * ab)))

    def side(a, b, c):
        return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))

    if side(p0, p1, q0) * side(p0, p1, q1) < 0 and side(q0, q1, p0) * side(q0, q1, p1) < 0:
        return 0.0
    return min(point(p0, q0, q1), point(p1, q0, q1), point(q0, p0, p1), point(q1, p0, p1))


def main() -> int:
    portfolio = sorted(RUN.glob("portfolio_*"))[-1]
    meta = json.loads((portfolio / "portfolio.json").read_text())
    row = next(r for r in csv.DictReader((portfolio / "seeds.csv").open()) if ROLE in r["seed_role"].split(";"))
    x = [float(row[name]) for name in VARIABLE_NAMES]
    values = read_config_file(ROOT / meta["config"], tuple(meta["overrides"]))
    model = values["goal"]["hardware"]["pip_servo"]["model"]
    found = mechanism(values.pop("mechanism"))
    values.pop("output", None)
    resolve_preset(values)
    values, _ = found.split_settings(values)
    config = found.config_from_mapping(values)
    ev = evaluate(x, config)
    if not ev.feasible or abs(ev.c_pad_mean - float(row["c_pad_mean"])) > 1e-9:
        raise SystemExit(f"the seed does not re-evaluate: feasible {ev.feasible}, C_pad {ev.c_pad_mean} "
                         f"vs {row['c_pad_mean']}")
    geo = geometry(x, config)
    packaging = config.goal.packaging
    servo = geo.distal_servo
    body = packaging.pip_servo
    outline = np.asarray(servo.outline)
    prox, dist = np.asarray(geo.proximal_pad), np.asarray(geo.distal_pad_local)
    p_face, d_face = float(prox[:, 1].min()), float(dist[:, 1].min())
    p_end = np.array((prox[:, 0].max(), p_face))  # the proximal face's joint-side end
    d_start_local = np.array((dist[:, 0].min(), d_face))  # the distal face's joint-side end, distal frame
    d_far_local = np.array((dist[:, 0].max(), d_face))
    p_start = np.array((prox[:, 0].min(), p_face))

    def poses(deg):
        return np.radians(np.atleast_1d(np.asarray(deg, float)))

    def margins_at(deg):
        found_ = solids.margins(geo, poses(deg), joint_checks(config), include_static_pairs=False)
        return {"/".join(pair): gap for pair, gap in found_.items()}

    table = []
    for q in TABLE_DEG:
        m = margins_at(q)
        d_start, d_far = geo.posed(np.array((d_start_local, d_far_local)), poses(q))[0]
        table.append({
            "q_deg": q,
            "face_end_gap_mm": float(np.linalg.norm(d_start - p_end)),
            "face_gap_mm": segment_gap(p_start, p_end, d_start, d_far),
            "pad_pad_clearance_mm": float(m["distal_pad/proximal_pad"][0]),
            "distal_pad_servo_clearance_mm": float(m["distal_pad/pip_servo"][0]),
        })
    fine = np.arange(0.0, 150.0 + 1e-9, 0.05)
    m = margins_at(fine)
    contact = {}
    for pair in ("distal_pad/proximal_pad", "distal_pad/pip_servo"):
        hit = np.flatnonzero(m[pair] <= 0.0)
        contact[pair] = float(fine[hit[0]]) if hit.size else None
    lp, ld = geo.proximal_length_mm, geo.distal_length_mm
    doc = {
        "source": {"run": str(RUN.relative_to(ROOT)), "portfolio": portfolio.name, "seed_run": row["run"],
                   "candidate": row["candidate"], "role": row["seed_role"], "config": meta["config"],
                   "overrides": meta["overrides"], "source_git_commit": meta.get("source_git_commit")},
        "frame": "side view, mm: O (MCP flexion axis) at the origin, x along the proximal link line, z dorsal; the "
                 "distal frame is the proximal one moved to the joint A at q = 0 (u along A -> C, v dorsal)",
        "design": dict(zip(VARIABLE_NAMES, x)),
        "l1_mm": geo.a_x_mm, "l2_mm": geo.ac_length_mm, "finger_length_mm": geo.finger_length_mm,
        "axis": [geo.a_x_mm, geo.a_z_mm],
        "proximal_pad": {"start_mm": float(prox[:, 0].min()), "end_mm": float(prox[:, 0].max()), "length_mm": lp,
                         "mount_depth_mm": geo.proximal_drop_mm, "face_depth_mm": -p_face,
                         "height_mm": packaging.proximal_pad.height_mm, "outline": prox.tolist()},
        "distal_pad": {"start_from_axis_mm": float(dist[:, 0].min()), "end_from_axis_mm": float(dist[:, 0].max()),
                       "length_mm": ld, "mount_depth_mm": geo.distal_drop_mm, "face_depth_mm": -d_face,
                       "height_mm": packaging.distal_pad.height_mm, "outline_local": dist.tolist()},
        "pip_servo": {"attached_to": "proximal", "model": model, "pivot": list(servo.pivot),
                      "rear": list(servo.rear), "tilt_deg": x[VARIABLE_NAMES.index("servo_tilt_deg")],
                      "radius_mm": servo.radius_mm, "rear_extent_mm": servo.rear_extent_mm, "front_mm": servo.front_mm,
                      "cap_mm": servo.cap, "depth_mm": float(body.depth_mm), "outline": outline.tolist(),
                      "lowest_z_mm": servo.lowest_z_mm,
                      # at q = 0, how far the housing reaches palmar of each pad's face plane (positive: it stands
                      # proud of the face; negative: recessed)
                      "past_proximal_face_mm": float(p_face - servo.lowest_z_mm),
                      "past_distal_face_mm": float(d_face - servo.lowest_z_mm)},
        "c_pad_mean": ev.c_pad_mean, "q_max_deg": ev.q_max_deg, "stop_reason": ev.stop_reason,
        "collision_pair": ev.collision_pair, "pad_clearance_mm": ev.pad_clearance_mm,
        "coverage_poses": [{"q_deg": math.degrees(p.q_rad), "c_pad": p.c_pad, "common_mm": p.common_mm,
                            "lf_mm": p.finger_length_mm} for p in ev.poses],
        "pad_length_over_finger_length": (lp + ld) / geo.finger_length_mm,
        "face_end_gap_x_mm": float(geo.a_x_mm + d_start_local[0] - p_end[0]),
        "kinematics": table, "contact_starts_deg": contact,
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(doc, indent=1) + "\n")
    print(OUT)
    print("design", doc["design"], "C_pad", round(ev.c_pad_mean, 4), "q_max", round(ev.q_max_deg, 2))
    for r in table:
        print({k: round(v, 2) for k, v in r.items()})
    print("contact starts", contact)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
