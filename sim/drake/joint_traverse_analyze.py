"""Stay in Touch: the joint traverse, reference-free. The object (pushed down by F, frictionless) is dragged slowly
across the joint; a rigid-geometry contact would follow z_geo(x), the height at which it touches the surface from
above at x (joint_geometry.touching_z, the same geometry every simulator gets). Per run, after the 0.3 s settle:
- e(x) = z_geo(x) - z(x): how far the object sits below the rigid surface (penetration along z);
- steady: the median of e (the contact model's sink at F); excess: max e - steady (mm), the sink beyond the model's
  own steady state, which a smooth, rigid-backed surface does not produce;
- jumps: samples where z changes by more than 0.5 mm within one 5 ms log step at 20 mm/s (0.1 mm of travel);
- housing: contact with the pin housing.
Inputs: Drake logs/joint_traverse.json, MuJoCo-Warp and Newton (mesh) traverse logs."""
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

import joint_geometry as J

ISAAC = Path(__file__).resolve().parent.parent / "isaaclab" / "logs" / "stay_in_touch"


def load():
    rows = []
    for p in (Path("logs/joint_traverse.json"), ISAAC / "mjw_joint_traverse.json", ISAAC / "newton_joint_traverse_mesh.json"):
        if p.exists():
            rows += [r for r in json.loads(p.read_text()) if "traj" in r]
    return rows


def metrics(r):
    a = np.array(r["traj"])
    a = a[a[:, 0] > 0.3]
    S = J.section(r["variant"], r["q"])
    zg = np.array([S.touching_z(r["obj"], x) for x in a[:, 2]])
    e = zg - a[:, 3]
    steady = float(np.median(e))
    jumps = int(np.sum(np.abs(np.diff(a[:, 3])) > 0.5))
    hk = 5 if a.shape[1] > 5 else None
    housing = float(a[:, 5].max()) > (0.05 if "housing_max_N" in r else 0.0)
    return {"steady": steady, "excess": float(e.max() - steady), "jumps": jumps, "housing": housing,
            "fx_peak_over_F": float(np.abs(a[:, 4]).max() / r["force"])}


if __name__ == "__main__":
    rows = load()
    res = defaultdict(list)
    for r in rows:
        m = metrics(r)
        res[(r["model"], r["variant"])].append({**{k: r[k] for k in ("q", "obj", "force")}, **m,
                                               "mat": r.get("mat", "na")})
    print(f"{'model':12s} {'variant':22s} {'n':>3s} | excess p50/p90/max mm | jump runs | housing runs | fx/F p90")
    for (m, v), lst in sorted(res.items()):
        ex = np.array([x["excess"] for x in lst])
        print(f"{m:12s} {v:22s} {len(lst):3d} | {np.median(ex):5.2f} {np.percentile(ex, 90):5.2f} {ex.max():5.2f} | "
              f"{100 * np.mean([x['jumps'] > 0 for x in lst]):5.0f}% | {100 * np.mean([x['housing'] for x in lst]):5.0f}% | "
              f"{np.percentile([x['fx_peak_over_F'] for x in lst], 90):5.2f}")
    out = Path("../../report/stay_in_touch/data/joint_traverse_metrics.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"|".join(k): v for k, v in res.items()}, indent=1))
