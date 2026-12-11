# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch P0.4 (Track F): task progress and physical validity of the walk policies at every saved segment
checkpoint (``logs/stay_in_touch/rl_ckpt/walk_<hand>_s<seed>_it<iteration>_check.npz`` from ``audit_walk.py`` and
``audit_check.py``; walked distance from the segment evaluations ``logs/stay_in_touch/walk_<hand>/checks<seed>_seg<k>_seed9{4,5}000.json``).

    uv run python scripts/stay_in_touch/rl_checkpoints.py out.json
"""
import glob, json, re, sys
import numpy as np
sys.path.insert(0, "scripts/stay_in_touch")
from audit_regions import region

out = []
for f in sorted(glob.glob("logs/stay_in_touch/rl_ckpt/walk_*_check.npz")):
    m = re.search(r"walk_(V1[A-Z]*)_s(\d+)_it(\d+)_check", f); H, sd, it = m.group(1), int(m.group(2)), int(m.group(3))
    z = np.load(f, allow_pickle=True); al = z["alive"].astype(bool); d = np.where(al[:, :, None], z["depth"], 0); reg = [region(str(l)) for l in z["labels"]]
    g = lambda names: d[:, :, [k for k, r in enumerate(reg) if r in names]].max(2)
    pd, rg, pip, mcp = g(("pad",)), g(("mcp", "pip", "palm", "thumb")), g(("pip",)), g(("mcp",))
    n = al.sum(); seg = (it + 1) // 199 if it % 199 == 0 else None
    seg = {199: 1, 398: 2, 597: 3, 796: 4, 995: 5, 1194: 6, 1393: 7, 1592: 8}.get(it)
    ev = [json.load(open(p))["walked_mm_mean"] for p in glob.glob(f"logs/stay_in_touch/walk_{H}/checks{sd}_seg{seg}_seed9*000.json")] if seg else []
    raw = np.load(f.replace("_check.npz", ".npz"), allow_pickle=True)
    r = {"hand": H, "seed": sd, "iteration": it, "walked_mm_eval": float(np.mean(ev)) if ev else None, "episodes_ended_early": float(1 - al[-1].mean()),
         "rigid_gt1_episodes": float(np.mean(rg.max(0) > 1.0)), "rigid_gt1_steps": float((rg > 1.0).sum() / n), "pip_gt1_steps": float((pip > 1.0).sum() / n), "mcp_gt1_steps": float((mcp > 1.0).sum() / n),
         "through_pad_steps": float((pd > 4.0).sum() / n), "rigid_max_mm": float(rg.max()), "pad_max_mm": float(pd.max()), "mixed_steps": float(((pd > 0.02) & (rg > 0.02) & al).sum() / n)}
    out.append(r)
    print(f"{H:4s} s{sd} it{it:5d} walked {r['walked_mm_eval'] or float('nan'):6.0f} mm | rigid>1mm steps {r['rigid_gt1_steps']:6.1%} (pip {r['pip_gt1_steps']:5.1%}, mcp {r['mcp_gt1_steps']:5.1%}) | through-pad steps {r['through_pad_steps']:6.1%} | mixed {r['mixed_steps']:5.1%} | early end {r['episodes_ended_early']:4.0%}")
json.dump(out, open(sys.argv[1], "w"), indent=1)
