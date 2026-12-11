# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch P0.3: the matched-command runs of set B re-read at matched load. Every (step, env) is binned by the
total normal force on the object (from the solver's contacts, ``audit_walk.py --contacts``); within a bin the three
joint surfaces are compared on the rigid share of that force, the rigid overlap and the pad overlap (from
``audit_check.py``). Same runs, same steps; only the conditioning changes.

    uv run python scripts/stay_in_touch/matched_load.py out.json
"""
import json, pickle, sys
import numpy as np
sys.path.insert(0, "scripts/stay_in_touch")
from audit_regions import region

RUNS = ["cyl10", "bar10", "bar10edge", "bar20", "squeeze_bar10", "squeeze_bar20", "squeeze_cyl10", "pinch_cyl15", "pinch_cyl10", "down10_cyl15", "cyl15"]
HANDS = {"V1B": "pad-void-pad", "V1RB": "pad-joint-pad", "V1CB": "continuous pad"}
BINS = [0.5, 2, 5, 10, 20, 50, 1000]

def load(run, H):
    f = f"logs/stay_in_touch/setB_force/{run}_{H}"
    log = pickle.load(open(f + ".contacts.pkl", "rb")); al = np.load(f + ".npz", allow_pickle=True)["alive"].astype(bool)
    chk = np.load(f"logs/stay_in_touch/setB/{run}_{H}_check.npz", allow_pickle=True)
    g2s, labels = log[0]["geom_to_shape"], log[0]["labels"]
    kind = np.array([("obj" if "/object" in l else "pad" if l.endswith("_pad") else "rig" if "/Robot/" in l and region(l.split("Robot/")[-1]) in ("mcp", "pip", "palm", "thumb") else "x") for l in labels])
    T, n = len(log), al.shape[1]; Fp, Fr = np.zeros((T, n)), np.zeros((T, n))
    for t, rec in enumerate(log):
        if not len(rec["fn"]): continue
        w = rec["world"]; sh = g2s[w[:, None], rec["geom"]] if g2s.ndim == 2 else g2s[rec["geom"]]
        k0, k1 = kind[sh[:, 0]], kind[sh[:, 1]]; isobj = (k0 == "obj") | (k1 == "obj"); other = np.where(k0 == "obj", k1, k0); f = np.maximum(rec["fn"], 0)
        np.add.at(Fp[t], w[isobj & (other == "pad")], f[isobj & (other == "pad")]); np.add.at(Fr[t], w[isobj & (other == "rig")], f[isobj & (other == "rig")])
    reg = [region(str(l)) for l in chk["labels"]]; d = chk["depth"]
    rd = d[:, :, [k for k, r in enumerate(reg) if r in ("mcp", "pip", "palm", "thumb")]].max(2); pd = d[:, :, [k for k, r in enumerate(reg) if r == "pad"]].max(2)
    m = min(T, len(rd)); a = al[:m]
    return (Fp[:m] + Fr[:m])[a], Fr[:m][a], rd[:m][a], pd[:m][a]

out = {}
for H in HANDS:
    cols = [load(r, H) for r in RUNS]; F, Fr, rd, pd = (np.concatenate([c[i] for c in cols]) for i in range(4))
    out[H] = []
    for lo, hi in zip(BINS[:-1], BINS[1:]):
        m = (F >= lo) & (F < hi)
        if m.sum() < 50: out[H].append(None); continue
        out[H].append({"bin_N": [lo, hi], "steps": int(m.sum()), "load_mean_N": float(F[m].mean()), "rigid_share": float(Fr[m].sum() / F[m].sum()),
                       "steps_rigid_loaded": float(np.mean(Fr[m] > 0.05 * F[m])), "rigid_overlap_p95_mm": float(np.percentile(rd[m], 95)),
                       "rigid_overlap_gt0.5": float(np.mean(rd[m] > 0.5)), "pad_overlap_p50_mm": float(np.median(pd[m])), "pad_overlap_p95_mm": float(np.percentile(pd[m], 95))})
    print(HANDS[H])
    for r in out[H]:
        if r: print(f"  {r['bin_N'][0]:5g}-{r['bin_N'][1]:<5g} N  steps {r['steps']:7d}  rigid share {r['rigid_share']:6.1%}  rigid-loaded steps {r['steps_rigid_loaded']:6.1%}  rigid p95 {r['rigid_overlap_p95_mm']:.2f}  >0.5 {r['rigid_overlap_gt0.5']:5.1%}  pad p50/p95 {r['pad_overlap_p50_mm']:.2f}/{r['pad_overlap_p95_mm']:.2f}")
json.dump({"runs": RUNS, "hands": HANDS, "bins": out}, open(sys.argv[1], "w"), indent=1)
