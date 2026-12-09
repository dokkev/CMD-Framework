"""Stay in Touch: the traverse error conditioned on where the object is. Each logged sample (after the settle) is
'joint' when the object's lowest point is over the joint region (between the pad ends, plus ZONE_MM beyond each end)
and 'face' otherwise. Per model, variant and zone: the sample excess e - steady (steady = the run's median over its
face samples), its p50 / p90 / max, and the share of joint-zone samples deeper than 0.5 mm beyond steady."""
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

import joint_geometry as J
from joint_traverse_analyze import load

ZONE_MM = 3.0


def zone_of(x, S):
    lo, hi = sorted((float(S.p_face[0]), float(S.d_face[0])))
    return "joint" if lo - ZONE_MM <= x <= hi + ZONE_MM else "face"


rows = load()
acc = defaultdict(list)
per_run = defaultdict(list)
for r in rows:
    a = np.array(r["traj"])
    a = a[a[:, 0] > 0.3]
    S = J.section(r["variant"], r["q"])
    zg = np.array([S.touching_z(r["obj"], x) for x in a[:, 2]])
    e = zg - a[:, 3]
    zones = np.array([zone_of(x, S) for x in a[:, 2]])
    steady = np.median(e[zones == "face"]) if (zones == "face").any() else np.median(e)
    ex = e - steady
    for zname in ("face", "joint"):
        sel = zones == zname
        acc[(r["model"], r["variant"], zname)] += ex[sel].tolist()
    per_run[(r["model"], r["variant"])].append(float(ex[zones == "joint"].max()) if (zones == "joint").any() else 0.0)
print(f"{'model':12s} {'variant':11s} {'zone':6s} {'samples':>7s} | excess p50 / p90 / max mm | share > 0.5 mm")
for k in sorted(acc):
    x = np.array(acc[k])
    if len(x):
        print(f"{k[0]:12s} {k[1]:11s} {k[2]:6s} {len(x):7d} | {np.median(x):5.2f} {np.percentile(x, 90):5.2f} "
              f"{x.max():5.2f} | {100 * np.mean(x > 0.5):5.1f}%")
print("\nper run, the worst joint-zone excess (mm): p50 / p90 / max")
for k, v in sorted(per_run.items()):
    v = np.array(v)
    print(f"  {k[0]:12s} {k[1]:11s} {np.median(v):5.2f} {np.percentile(v, 90):5.2f} {v.max():5.2f}")
Path("../../report/stay_in_touch/data/joint_traverse_conditional.json").write_text(
    json.dumps({"|".join(k): np.round(v, 4).tolist() for k, v in acc.items()}))
