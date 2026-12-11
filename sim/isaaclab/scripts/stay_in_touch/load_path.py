# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: the load path of an object from the solver's own contacts (``audit_walk.py --contacts``): the normal
impulse on the object by what carries it (pads, or rigid parts by region), and the loaded steps in which a pad and a
rigid part share the load. Reads ``logs/stay_in_touch/setB_force/<run>_<hand>.contacts.pkl``.

    uv run python scripts/stay_in_touch/load_path.py out.json
"""
import sys, json, pickle, numpy as np
sys.path.insert(0, "scripts/stay_in_touch")
from audit_regions import region
import os
RUNS = os.environ.get("LOAD_PATH_RUNS", "").split(",") if os.environ.get("LOAD_PATH_RUNS") else ["cyl15", "cyl10", "bar10", "bar10edge", "bar20", "squeeze_bar10", "squeeze_bar20", "squeeze_cyl10", "pinch_cyl15", "pinch_cyl10", "down10_cyl15", "up10_cyl10"]
out = {}
for run in RUNS:
    for H in os.environ.get("LOAD_PATH_HANDS", "V1B,V1RB,V1CB").split(","):
        f = f"logs/stay_in_touch/{os.environ.get('LOAD_PATH_DIR', 'setB_force')}/{run}_{H}"
        try: log = pickle.load(open(f + ".contacts.pkl", "rb")); al = np.load(f + ".npz", allow_pickle=True)["alive"].astype(bool)
        except Exception as e: print(run, H, "missing", str(e)[:60]); continue
        g2s, labels = log[0]["geom_to_shape"], log[0]["labels"]; nW = al.shape[1]
        kind = np.array([("obj" if "/object" in l else "pad" if l.endswith("_pad") else (region(l.split("Robot/")[-1]) or "link") if "/Robot/" in l else "other") for l in labels])
        reg = {"pad": 0, "mcp": 1, "pip": 2, "palm": 3, "thumb": 4, "link": 5}
        F = np.zeros((len(log), nW, 6))
        for t, rec in enumerate(log):
            if not len(rec["fn"]): continue
            w = rec["world"]; g = rec["geom"]; sh = g2s[w[:, None], g] if g2s.ndim == 2 else g2s[g]
            k0, k1 = kind[sh[:, 0]], kind[sh[:, 1]]
            isobj = (k0 == "obj") | (k1 == "obj"); other = np.where(k0 == "obj", k1, k0)
            for name, j in reg.items():
                m = isobj & (other == name) & (rec["fn"] > 0)
                np.add.at(F[t, :, j], w[m], rec["fn"][m])
        T = min(len(F), len(al)); F = F[:T] * al[:T, :, None]
        tot = F.sum(2); rig = F[:, :, 1:5].sum(2); pad = F[:, :, 0]
        imp = F.sum((0, 1)); share = imp / max(imp.sum(), 1e-9)
        loaded = tot > 0.05
        mixed = ((pad > 0.05 * tot) & (rig > 0.05 * tot) & loaded).sum() / max(loaded.sum(), 1)
        offonly = ((rig > 0.95 * tot) & loaded).sum() / max(loaded.sum(), 1)
        ep = (np.where(loaded, rig / np.maximum(tot, 1e-9), 0).max(0) > 0.05).mean()
        row = {"off_interface_impulse": float(share[1:5].sum()), "pip": float(share[2]), "mcp": float(share[1]), "palm_thumb": float(share[3] + share[4]), "mixed_steps": float(mixed), "rigid_only_steps": float(offonly), "episodes_any_rigid_load": float(ep), "mean_total_N": float(tot[loaded].mean()) if loaded.any() else 0.0}
        out[f"{run}_{H}"] = row
        print(f"{run:14s} {H:5s} off-interface impulse {row['off_interface_impulse']:6.1%} (pip {row['pip']:5.1%} mcp {row['mcp']:5.1%}) | loaded steps: mixed {row['mixed_steps']:5.1%} rigid only {row['rigid_only_steps']:5.1%} | episodes with rigid load {row['episodes_any_rigid_load']:4.0%} | mean load {row['mean_total_N']:.1f} N")
json.dump(out, open(sys.argv[1], "w"), indent=1)
