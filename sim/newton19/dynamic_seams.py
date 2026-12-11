"""Stay in Touch Phase II P0.2 (Study 3.3): the collider-decomposition scene of decomposition.py in motion: rolling
across the seams forth and back with the pads' friction, and twisting a flat block on a seam or on a collider's middle.
Run with Newton 1.9."""
import json, sys
sys.path.insert(0, "/home/dk/workspace/cmd_framework/sim/newton19")
import decomposition as d
import os
out = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}
for mode in sys.argv[2].split(",") if len(sys.argv) > 2 else ("point", "hydro"):
    for obj in ("sphere", "cylinder"):
        for n in (1, 2, 4, 8):
            k = f"roll_{mode}_{obj}_n{n}"; out[k] = r = d.roll(n, obj, mode)
            print(k, "LOST" if r["lost"] else f"depth range {r['depth_range_mm']:.2f} drive std {r['drive_std_N']:.2f} peak {r['drive_peak_N']:.2f} fn std {r['fn_std_N']:.2f} contacts {r['contacts']}", flush=True)
    for n in (1, 2, 4, 8):
        for where, x0 in (("mid", -2.5e-3), ("seam", 0.0)):
            k = f"twist_{mode}_n{n}_{where}"; out[k] = r = d.twist(n, mode, x0)
            print(k, r, flush=True)
        json.dump(out, open(sys.argv[1], "w"), indent=1)
json.dump(out, open(sys.argv[1], "w"), indent=1)
