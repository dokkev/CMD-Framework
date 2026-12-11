"""Study 3's E for the research joint design's hands (O, CoDe and Skeleton at 5, 7, 9 mm), against the research O.

E(H) as analyze.py (the dose analysis): over placement-direction pairs where O and H pass Gate 0 at both mu and have a
limit, D = F_limit(2.0) - F_limit(1.3), E = median |D(H) - D(O)| / |D(O)|. Judgment 1 here: E_CoDe < E_Skeleton at each
thickness (one-sided Wilcoxon over the pairs both score); judgment 2: Spearman rho(E, Delta_contact) > 0 over the six
redesigns (exact one-sided permutation p). The hands' changes are read from
``design/output/research/hardware/study3/hands.json`` (``design/scripts/research/hardware/study3_hands.py``).

    STUDY3_O=h3to3_reso uv run python two_pad_drake.py --hand <hand> --mu 1.3|2.0 --radius_mm 15|20 \\
        --grasps ../../design/output/research/hardware/study3/grasps.json --tag res
    uv run python research_e.py [--tag res] [--noise_tag res_nf] [--out x.json]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

import analyze as A

HERE = Path(__file__).resolve().parent
HANDS = HERE.parents[1] / "design" / "output" / "research" / "hardware" / "study3" / "hands.json"
CODE = {h: f"h3to{h}_rescode" for h in (5, 7, 9)}
SKEL = {h: f"h3to{h}_resskel" for h in (5, 7, 9)}


def pairs(loader, hand: str) -> dict:
    """Each scored pair's relative error, keyed by placement and direction."""
    out = {}
    for r in A.RADII:
        runs = {(h, m): loader(h, m, r) for h in ("O", hand) for m in A.MU}
        if any(v is None for v in runs.values()):
            return {}
        by = {hm: {A.key(e): e for e in v} for hm, v in runs.items()}
        for k in by[("O", A.MU[0])]:
            es = [by[hm].get(k) for hm in by]
            if any(e is None or not e["gate0"]["pass"] or e["limit"]["f_limit_n"] is None for e in es):
                continue
            o_lo, o_hi, h_lo, h_hi = (by[hm][k]["limit"]["f_limit_n"] for hm in
                                      (("O", A.MU[0]), ("O", A.MU[1]), (hand, A.MU[0]), (hand, A.MU[1])))
            d_o, d_h = o_hi - o_lo, h_hi - h_lo
            if abs(d_o) < 1e-9:
                continue
            out[k] = abs(d_h - d_o) / abs(d_o)
    return out


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--contact", default="point")
    p.add_argument("--tag", default="res")
    p.add_argument("--noise_tag", default="res_nf")
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args()
    changes = json.loads(HANDS.read_text())

    def loader(h, m, r):
        h, _, tag = h.partition("@")
        return A.load_drake(h, m, args.contact, tag or args.tag, r)

    rows, rel = {}, {}
    for hand in [*CODE.values(), *SKEL.values()]:
        rel[hand] = pairs(loader, hand)
        v = list(rel[hand].values())
        c = changes[hand]
        rows[hand] = {**c, "E": float(np.median(v)) if v else None, "pairs": len(v)}
        print(f"{hand:15s} contact {c['contact_mm']:4.2f} (prox {c['prox_mm']:4.2f}) skel {c['skel_mm']:4.2f} mm | "
              f"E {100 * rows[hand]['E']:6.1f}% ({len(v)} pairs)" if v else f"{hand}: no pairs")
    noise = pairs(loader, f"O@{args.noise_tag}")
    noise_e = float(np.median(list(noise.values()))) if noise else None
    if noise_e is not None:
        print(f"noise floor (O +0.05 deg): E {100 * noise_e:.2f}% ({len(noise)} pairs)")
    judgment1 = {}
    from scipy.stats import wilcoxon
    for h in (5, 7, 9):
        a, b = rel[CODE[h]], rel[SKEL[h]]
        common = sorted(set(a) & set(b))
        if len(common) < 2:
            continue
        x, y = np.array([a[k] for k in common]), np.array([b[k] for k in common])
        pw = float(wilcoxon(x, y, alternative="less").pvalue) if np.any(x != y) else 1.0
        judgment1[h] = {"E_code": rows[CODE[h]]["E"], "E_skel": rows[SKEL[h]]["E"], "pairs": len(common), "wilcoxon_p": pw}
        print(f"{h} mm: E CoDe {100 * rows[CODE[h]]['E']:.1f}% vs Skeleton {100 * rows[SKEL[h]]['E']:.1f}% "
              f"(paired over {len(common)}: Wilcoxon one-sided p {pw:.2g})")
    scored = [h for h in rows if rows[h]["E"] is not None]
    out = {"rows": rows, "noise_E": noise_e, "judgment1": judgment1}
    for name in ("contact_mm", "prox_mm", "skel_mm"):
        rho, pp = A.spearman_perm([rows[h][name] for h in scored], [rows[h]["E"] for h in scored])
        out[f"rho_{name}"] = {"rho": rho, "p": pp}
        print(f"Spearman rho(E, {name}) over {len(scored)} hands: {rho:.2f}, one-sided p {pp:.4f}")
    if args.out:
        args.out.write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
