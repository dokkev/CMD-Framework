#!/usr/bin/env python3
"""Stay in Touch, Track D: what a bridge between the proximal and the distal pad has to accept, on the CFL
prototype (run_004, from ``output/stay_in_touch/bridge/trajectory.json``, ``bridge_kinematics.py``) and on fixed-axis
(revolute) joints with the same pads at q = 0 (proximal face end (39.8, -8), distal face start (61.5, -8), proximal
frame, mm, z dorsal, faces 4 mm below the mounts). A revolute joint is 2R-DD or 2R-remote: the same motion; they
differ in what fills the gap (2R-DD: the PIP servo housing, 3.1 mm past the faces in the simulated 2R-DD finger).

Per flexion q, for each articulation:
- chord: distance between the two face edges the bridge joins;
- phi: relative rotation of the distal face;
- bend chord: the chord an inextensible strip of the rest length L0 would have if it only bent uniformly by phi
  (2 L0 sin(phi/2) / phi); chord / bend chord < 1 means the bridge must shorten (fold or compress);
- misfit: distance between the distal edge and where that uniformly bent strip, tangent to the proximal face, ends;
- interference: the first q at which the rigid pads (4 mm thick) overlap.

    conda run -n cmd python scripts/stay_in_touch/articulation_bridge.py
"""
from __future__ import annotations
import json, math, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
TRAJ = ROOT / "output" / "stay_in_touch" / "bridge" / "trajectory.json"
OUT = ROOT.parent / "report" / "SiT" / "data" / "articulation_bridge.json"
P, D0, T = np.array([39.8, -8.0]), np.array([61.5, -8.0]), 4.0
L0 = float(np.linalg.norm(D0 - P))

def rot(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s], [s, c]])

def bend_end(phi):  # uniformly bent inextensible strip from P along +x, turning toward -z by phi
    if abs(phi) < 1e-9: return P + np.array([L0, 0.0])
    r = L0 / phi; return P + r * np.array([math.sin(phi), -(1 - math.cos(phi))])

def row(q, D, phi):
    chord = float(np.linalg.norm(D - P)); bc = 2 * L0 * math.sin(phi / 2) / phi if phi > 1e-9 else L0
    return {"q_deg": q, "chord_mm": chord, "phi_deg": math.degrees(phi), "bend_chord_mm": bc, "chord_ratio": chord / bc, "misfit_mm": float(np.linalg.norm(bend_end(phi) - D))}

def pads_overlap(D, phi):  # rigid pads as rectangles: proximal [9.5, 39.8] x [-8, -4]; distal from its face start, 29.4 long
    from shapely.geometry import Polygon
    pp = Polygon([(9.5, -8), (39.8, -8), (39.8, -4), (9.5, -4)])
    u, v = rot(-phi) @ np.array([1.0, 0.0]), rot(-phi) @ np.array([0.0, 1.0])
    dp = Polygon([tuple(D), tuple(D + 29.4 * u), tuple(D + 29.4 * u + T * v), tuple(D + T * v)])
    return pp.intersection(dp).area > 1e-6

def main():
    data = json.loads(TRAJ.read_text()); out = {"L0_mm": L0, "articulations": {}}
    cfl = []
    for p in data["poses"]:
        D = np.array(p["D_face"]); phi = -math.radians(p["distal_rot_deg"]); r = row(p["q"], D, phi); r["overlap"] = pads_overlap(D, phi); cfl.append(r)
    out["articulations"]["CFL run_004"] = cfl
    for name, axis in (("revolute, axis on the link line (2R-DD finger: z 0)", (50.65, 0.0)), ("revolute, axis at the mounts (z -4)", (50.65, -4.0)),
                       ("revolute, axis at the faces (z -8)", (50.65, -8.0)), ("revolute, axis 4 mm dorsal of the link line (z +4)", (50.65, 4.0))):
        A = np.array(axis); rows = []
        for q in range(0, 181):
            phi = math.radians(q); D = A + rot(-phi) @ (D0 - A); r = row(q, D, phi); r["overlap"] = pads_overlap(D, phi); rows.append(r)
        out["articulations"][name] = rows
    for name, rows in out["articulations"].items():
        first = next((r["q_deg"] for r in rows if r["overlap"]), None)
        out.setdefault("interference_q_deg", {})[name] = first
        pick = {r["q_deg"]: r for r in rows}
        print(f"{name:52s} pads overlap from {first} deg")
        for q in (30, 60, 90, 120):
            r = pick.get(q) or min(rows, key=lambda x: abs(x["q_deg"] - q))
            print(f"   q {q:3d}: chord {r['chord_mm']:5.1f} mm  bend chord {r['bend_chord_mm']:5.1f}  ratio {r['chord_ratio']:.2f}  misfit {r['misfit_mm']:5.1f} mm")
    OUT.write_text(json.dumps(out, indent=1)); print("wrote", OUT)

if __name__ == "__main__":
    main()
