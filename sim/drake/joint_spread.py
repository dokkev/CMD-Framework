"""Stay in Touch: sim-to-sim spread in the joint press (no reference needed): per condition, the range across
simulators (Drake point, Drake hydro, MuJoCo-Warp convex pieces, Newton one-mesh) of the force direction and the sink,
and whether they agree on the outcome (housing contact, lost). rev vs cfl vs cfl_cont."""
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from joint_press_analyze import housing, load

rows = [r for r in load() if r["model"] != "fem" and r.get("mode") != "traverse"]
sims = sorted({r["model"] for r in rows})
by = defaultdict(dict)
for r in rows:
    by[(r["variant"], r["q"], r["obj"], r["placement"], r["force"])][r["model"]] = r
res = defaultdict(list)
for k, d in by.items():
    if len(d) < len(sims):
        continue
    a = [d[s]["angle_deg"] for s in sims]
    z = [d[s]["sink_mm"] for s in sims]
    out = {tuple(sorted({housing(d[s]) for s in sims})), tuple(sorted({d[s]["lost"] for s in sims}))}
    disagree = any(len(o) > 1 for o in out)
    res[k[0]].append({"q": k[1], "obj": k[2], "placement": k[3], "force": k[4], "angle_range": max(a) - min(a),
                      "sink_range": max(z) - min(z), "disagree": disagree})
print("simulators:", sims)
for v, lst in res.items():
    ar = np.array([x["angle_range"] for x in lst]); sr = np.array([x["sink_range"] for x in lst])
    print(f"{v:22s} n {len(lst):3d} | angle range p50 {np.median(ar):5.1f} p90 {np.percentile(ar, 90):5.1f} deg | "
          f"sink range p50 {np.median(sr):5.2f} p90 {np.percentile(sr, 90):5.2f} mm | outcome disagreement {100*np.mean([x['disagree'] for x in lst]):5.1f}%")
print("\nby factor (rev | cfl | cfl_cont): sink range p50 mm / outcome disagreement")
for f in ("q", "obj", "placement", "force"):
    levels = sorted({x[f] for x in res["cfl"]}, key=str)
    for lev in levels:
        cells = []
        for v in ("rev", "cfl", "cfl_cont"):
            l = [x for x in res[v] if x[f] == lev]
            cells.append(f"{np.median([x['sink_range'] for x in l]):5.2f} / {100*np.mean([x['disagree'] for x in l]):4.0f}%")
        print(f"  {f:9s} {str(lev):9s} {' | '.join(cells)}")
Path("../../report/stay_in_touch/data").mkdir(parents=True, exist_ok=True)
Path("../../report/stay_in_touch/data/joint_spread.json").write_text(json.dumps({"sims": sims, "rows": res}, indent=1))
