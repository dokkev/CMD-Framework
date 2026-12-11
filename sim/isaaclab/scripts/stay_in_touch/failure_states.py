# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch Phase II P0.3 / Study 7.3: failure-state mining from a policy audit. For every (step, env) where
the object is pressed past a pad's thickness (through-pad, overlap > 4 mm), record what else touches the object at
that step (pads and rigid shapes with overlap > 0.02 mm), the object's tilt from its start axis and speed, and the
deepest point on the deepest pad; then count the contact configurations.

    uv run python scripts/stay_in_touch/failure_states.py logs/stay_in_touch/walk_V1C/audit_walk_V1C_s20 out.json
"""
import collections, json, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, "scripts/stay_in_touch")
from audit_regions import region

base, out = sys.argv[1], sys.argv[2]
z = np.load(base + "_check.npz", allow_pickle=True); raw = np.load(base + ".npz", allow_pickle=True)
al = z["alive"].astype(bool); d = z["depth"]; WHERE = z["where"]; lab = [str(l) for l in z["labels"]]; reg = [region(l) for l in lab]
pads = [k for k, r in enumerate(reg) if r == "pad"]; rig = [k for k, r in enumerate(reg) if r in ("mcp", "pip", "palm", "thumb")]
op = raw["obj_pose"]; T = min(len(op), len(d))
ax = R.from_quat(op[:T].reshape(-1, 7)[:, 3:]).apply([0, 1, 0]).reshape(T, -1, 3); ax0 = ax[0]
tilt = np.degrees(np.arccos(np.clip(np.abs(np.einsum("tei,ei->te", ax, ax0)), 0, 1)))
v = np.zeros(tilt.shape); v[1:] = np.linalg.norm(np.diff(op[:T, :, :3], axis=0), axis=2) * 30 * 1e3
pd = d[:T][:, :, pads]; deep = (pd.max(2) > 4.0) & al[:T]
short = lambda l: l.split("/")[-1].replace("_pad", "")
configs = collections.Counter(); onset = collections.Counter(); rows = []
for t, e in zip(*np.nonzero(deep)):
    k = pads[int(np.argmax(pd[t, e]))]
    touching = sorted(short(lab[j]) for j in pads if d[t, e, j] > 0.02)
    rigid = sorted(short(lab[j]) for j in rig if d[t, e, j] > 0.02)
    fingers = sorted({s.split("_")[0] for s in touching})
    kinds = sorted({"proximal" if "proximal" in s else "distal" if "distal" in s else "palm" if "palm" in s else s for s in touching})
    key = (short(lab[k]), len(fingers), "+".join(kinds), "rigid" if rigid else "no rigid")
    configs[key] += 1
    if t > 0 and not deep[t - 1, e]: onset[key] += 1
    rows.append({"step": int(t), "env": int(e), "deepest_pad": short(lab[k]), "depth_mm": float(pd[t, e].max()), "touching_pads": touching, "touching_rigid": rigid,
                 "tilt_deg": float(tilt[t, e]), "speed_mm_s": float(v[t, e]), "where_local_mm": (WHERE[t, e, k] * 1e3).round(2).tolist()})
n = int(deep.sum())
print(f"{base}: through-pad steps {n} of {int(al[:T].sum())}; onsets {sum(onset.values())}")
print("deepest pad | fingers touching | pad kinds touching | rigid  ->  steps (share), onsets")
for key, c in configs.most_common(14):
    print(f"  {key[0]:22s} {key[1]} finger(s)  {key[2]:28s} {key[3]:9s} {c:6d} ({c / n:5.1%})  onsets {onset[key]}")
tl = np.array([r["tilt_deg"] for r in rows]); sp = np.array([r["speed_mm_s"] for r in rows])
print(f"tilt p50 {np.median(tl):.0f} p90 {np.percentile(tl, 90):.0f} deg (others {np.median(tilt[~deep & al[:T]]):.0f}); speed p50 {np.median(sp):.0f} mm/s")
w = np.array([r["where_local_mm"] for r in rows]); print("deepest point, pad-local mm: x p10/50/90", np.percentile(w[:, 0], [10, 50, 90]).round(1), " z (width)", np.percentile(w[:, 2], [10, 50, 90]).round(1))
json.dump({"base": base, "steps": n, "configs": [{"deepest_pad": k[0], "fingers": k[1], "pad_kinds": k[2], "rigid": k[3], "steps": c, "onsets": onset[k]} for k, c in configs.most_common()],
           "tilt_p50": float(np.median(tl)), "examples": rows[:: max(1, n // 200)]}, open(out, "w"), indent=1)
