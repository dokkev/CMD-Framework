"""SiT Study 3-D: screen bump arrangements (20 bumps, S6's radius/relief) by a mechanics-informed descriptor found in
Study 3-C — the expected number of bumps whose centre lies within 0.75 mm of an object's edge line (edge coincidence,
r = 0.81 with the CoP error) — over random object positions (block 16 mm and cube 10 mm, centre uniform where the
object stays on the pad), subject to coverage: the largest unsupported gap under a block (<= 5 mm: S6 has 3.6-4.6) and
the minimum spacing (>= 4 mm). Candidates: jitter seeds 0-199 at amplitude 1.5 and 2.0 mm, plus the Study 3 set.

    uv run python scripts/stay_in_touch/study3_edge_screen.py  ->  report/SiT/data/study3/edge_screen.json
"""
import json
from pathlib import Path

import numpy as np

from core.contact_surface import arrangements as A

OUT = Path(__file__).resolve().parents[3] / "report/SiT/data/study3/edge_screen.json"
RNG = np.random.default_rng(12345)
POS = {h: np.stack([RNG.uniform(-20 + h, 20 - h, 300), RNG.uniform(-9.5 + h, 9.5 - h if h < 9.5 else 0, 300)], 1) if h < 9.5 else
       np.stack([RNG.uniform(-20 + h, 20 - h, 300), RNG.uniform(-1.5, 1.5, 300)], 1) for h in (5.0, 8.0)}


def score(c):
    c = np.asarray(c); s = {}
    for h, P in POS.items():
        dx = np.abs(np.abs(c[None, :, 0] - P[:, None, 0]) - h); dy = np.abs(np.abs(c[None, :, 1] - P[:, None, 1]) - h)
        inside = (np.abs(c[None, :, 0] - P[:, None, 0]) <= h + 0.75) & (np.abs(c[None, :, 1] - P[:, None, 1]) <= h + 0.75)
        n = ((np.minimum(dx, dy) <= 0.75) & inside).sum(1)
        s[f"edge_h{h:g}"] = float(n.mean()); s[f"edge_p95_h{h:g}"] = float(np.percentile(n, 95)); s[f"edge_max_h{h:g}"] = int(n.max())
    g = np.stack(np.meshgrid(np.linspace(-12, 12, 49), np.linspace(-1.5, 1.5, 7)), -1).reshape(-1, 2)
    gaps = []
    for p in g:
        q = np.stack(np.meshgrid(np.linspace(p[0] - 8, p[0] + 8, 17), np.linspace(p[1] - 8, p[1] + 8, 17)), -1).reshape(-1, 2)
        q = q[np.abs(q[:, 1]) <= 9.5]
        gaps.append(np.max(np.min(np.hypot(q[:, None, 0] - c[None, :, 0], q[:, None, 1] - c[None, :, 1]), 1)))
    s["max_gap_mm"] = float(np.max(gaps)); s["min_spacing_mm"] = float(min(np.hypot(*(a - b)) for i, a in enumerate(c) for b in c[i + 1:]))
    s["objective"] = s["edge_p95_h8"] + s["edge_p95_h5"] + 0.1 * (s["edge_max_h8"] + s["edge_max_h5"])  # worst cases, not the mean
    return s


def main():
    res = {}
    for k in ("grid", "staggered", "rotated", "jitter", "halton", "edge"):
        res[k] = score(A.arrangement(k))
    for amp in (1.5, 2.0):
        for seed in range(200):
            try:
                c = A.arrangement("jitter", jitter=amp, seed=seed)
            except ValueError:
                continue
            res[f"jitter_a{amp:g}_s{seed}"] = {**score(c), "centres": c}
    ok = {k: v for k, v in res.items() if v["max_gap_mm"] <= 5.2 and v["min_spacing_mm"] >= 4.0}
    best = sorted(ok, key=lambda k: ok[k]["objective"])[:5]
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"scores": {k: {kk: vv for kk, vv in v.items() if kk != "centres"} for k, v in res.items()}, "best": best,
                               "best_centres": {k: res[k].get("centres") for k in best}}, indent=1))
    for k in ("grid", "staggered", "rotated", "jitter", "halton", "edge") + tuple(best):
        v = res[k]; print(f"{k:22s} edge block mean/p95/max {v['edge_h8']:.2f}/{v['edge_p95_h8']:.0f}/{v['edge_max_h8']} cube {v['edge_h5']:.2f}/{v['edge_p95_h5']:.0f}/{v['edge_max_h5']} gap {v['max_gap_mm']:.1f} spacing {v['min_spacing_mm']:.1f}")
    print("feasible", len(ok), "of", len(res))


if __name__ == "__main__":
    main()
