#!/usr/bin/env python3
"""Stay in Touch, Track D: the same compliant bridge (bridge_elastica.py: planar extensible elastica, TPU E = 26 MPa,
width 20 mm, wall 0.8 mm; straight P1 and dorsally dipped P3-u3 / P3-u6 rest shapes) clamped to the same pads, moved
by the CFL prototype's motion and by fixed-axis (revolute) motions with the axis on the link line (z = 0: the lowest
axis an 8 mm pin with a 1 mm wall allows above the pads' mounts at z = -4 is z = +1, so z = 0 is already generous) and,
as an infeasible bound, at the mounts (z = -4). Up to q = 150 deg or the first pose whose rigid pads overlap.

    conda run -n cmd python scripts/stay_in_touch/articulation_elastica.py
"""
import json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import bridge_elastica as be
import articulation_bridge as ab

def revolute_traj(axis_z, q_end):
    A = np.array([50.65, axis_z]); poses = []
    for q in range(0, q_end + 1):
        phi = math.radians(q); D = A + ab.rot(-phi) @ (ab.D0 - A)
        poses.append({"q": float(q), "distal_rot_deg": -float(q), "B": A.tolist(), "P_face": ab.P.tolist(), "D_face": D.tolist()})
    return {"poses": poses}

def main():
    cfl = json.loads(be.TRAJ.read_text()); data = json.loads(ab.OUT.read_text()); stop = data["interference_q_deg"]
    motions = {"CFL run_004": (cfl, 150), "revolute, axis on the link line (z 0)": (None, 0.0), "revolute, axis at the mounts (z -4, infeasible bound)": (None, -4.0)}
    out = {}
    for name, (traj, z) in motions.items():
        key = [k for k in stop if k.startswith(name.split(",")[0]) and (("link line" in k) == ("link line" in name)) and (("mounts" in k) == ("mounts" in name))]
        qmax = int(min(150, (stop[key[0]] or 181) - 1)) if key and stop[key[0]] else 150
        if traj is None: traj = revolute_traj(z, qmax)
        else: traj = {"poses": [p for p in traj["poses"] if p["q"] <= qmax]}
        for cand in ({"id": "P1", "u": 0.0}, {"id": "P3-u3", "u": 3.0}, {"id": "P3-u6", "u": 6.0}):
            r = be.solve(cand, 0.8, traj)
            row = {"q_end_deg": qmax, "strain_max": max(o["strain"] for o in r), "tau_max_Nmm": max(abs(o["tau_Nmm"]) for o in r), "bulge_max_mm": max(o["bulge_mm"] for o in r),
                   "nonconverged": sum(not o["converged"] for o in r), "at_q": {int(o["q"]): {"strain": o["strain"], "tau_Nmm": o["tau_Nmm"], "bulge_mm": o["bulge_mm"]} for o in r if int(o["q"]) in (30, 60, 90, 104, 120, 138, 150)}}
            out[f"{name} | {cand['id']}"] = row
            print(f"{name:52s} {cand['id']:6s} to {qmax:3d} deg: peak strain {100 * row['strain_max']:5.1f}%  peak |tau| {row['tau_max_Nmm']:6.1f} N mm  bulge {row['bulge_max_mm']:4.1f} mm  nonconv {row['nonconverged']}", flush=True)
    (ab.OUT.parent / "articulation_elastica.json").write_text(json.dumps(out, indent=1))

if __name__ == "__main__":
    main()
