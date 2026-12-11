"""Per-task Spearman rho of the RL task deviation |Y_H/Y_O - 1| (mean over training seeds 20 and 21, MJWarp, the
original interface) against each 7 mm redesign's motion changes from O: Delta_prox, Delta_base, Delta_skel (max over
q in [0, 120 deg], as fig1_paths.py) and Delta t (proximal face depth change). Existing evals only (rl_sync.score);
the dial has 9 redesigns, rolling and cube 11. Writes report/KiT/study3/data/rl_task_rho.json.

    cd sim/drake && uv run python ../../paper-rss/figures/rl_task_rho.py
"""
import json, math, sys
from pathlib import Path
import numpy as np
from scipy.stats import spearmanr
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'sim' / 'drake'), str(ROOT / 'paper-rss' / 'figures')]
import two_pad_drake as T
import rl_sync as RS
NAME = {"R": "R", "U": "U", "MR": "mr_free", "MRM": "mrmid_free", "MRbz": "mr_bz", "MRMbz": "mrmid_bz",
        "MRS": "mrs_e22", "MS": "ms_e22", "S2F": "s2free_s2f", "SK": "conv_e25", "SKF": "conv_e25f"}
def paths(hand):
    g = T.finger_geometry(hand); qs, th = T.servo_table(g); p = g["pads"]
    t = p["mount_offset_mm"] + p["thickness_mm"]; td = p.get("distal_face_mm", t); cx = p["distal_end_mm"]
    c, cb, s = [], [], []
    for d in np.linspace(0, 120, 121):
        q = math.radians(d); theta = float(np.interp(q, qs, th))
        B = g["ap"] + T.rot(theta) @ (g["b"] - g["ap"])
        cbase = B + T.rot(q) @ np.array([cx, -td])
        cb.append(cbase); c.append(cbase - np.array([0.0, -t])); s.append(B + T.rot(q) @ np.array([cx, 0.0]))
    return np.array(c), np.array(cb), np.array(s), t
O = paths("O")
met = {}
for k, v in NAME.items():
    c, cb, s, t = paths(v)
    met[k] = dict(prox=np.max(np.linalg.norm(c - O[0], axis=1)), base=np.max(np.linalg.norm(cb - O[1], axis=1)),
                  skel=np.max(np.linalg.norm(s - O[2], axis=1)), dt=t - O[3])
for k in ("MRM", "SK", "U"):
    print(k, {a: round(b, 2) for a, b in met[k].items()})
out = {"metrics": {k: {a: float(b) for a, b in v.items()} for k, v in met.items()}, "tasks": {}}
for task in ("walk", "relay", "cube"):
    rows = []
    for k in NAME:
        devs = []
        for seed in (20, 21):
            o, h = RS.score(task, "O", seed), RS.score(task, k, seed)
            if o is None or h is None: continue
            devs.append(abs(h / o - 1))
        if devs: rows.append((k, float(np.mean(devs)), len(devs)))
    print(f"\n{task}: n={len(rows)}  " + " ".join(f"{k}:{d:.2f}" for k, d, _ in rows))
    y = [d for _, d, _ in rows]
    for m in ("prox", "base", "skel", "dt"):
        x = [met[k][m] for k, _, _ in rows]
        r, pv = spearmanr(x, y); print(f"  rho(dev, {m:4s}) = {r:+.2f}  p={pv:.3f}")
        out["tasks"].setdefault(task, {"hands": {k: d for k, d, _ in rows}, "rho": {}})["rho"][m] = {"rho": float(r), "p": float(pv)}
(ROOT / "report" / "KiT" / "study3" / "data" / "rl_task_rho.json").write_text(json.dumps(out, indent=1))
