"""Random redesign check (docs/experimental/random_redesign_check.md): E of the randomly drawn 7 mm CFL redesigns
(design/scripts/study/exploratory/e26_random_redesign.py, hands rnd1_<NN>) for experiment 21 (pull-out) and 23
(acquisition), point and hydroelastic contact, by the existing pair functions (paper-rss/figures/fig4_sync.py pull_pairs /
acquire_pairs, = analyze.error / analyze_roll.error), and the pre-registered tests: Spearman rho of E with Delta_contact
(one-sided permutation p) and Delta_skel (two-sided), rank partial correlations, 95% bootstrap CIs.

    uv run python analyze_rnd1.py [--tags rnd1] [--contact point hydro] [--out ...]
    uv run python analyze_rnd1.py --tags rnd2 --out ../../report/KiT/experimental/random_redesign_rnd2.json
    uv run python analyze_rnd1.py --tags rnd1 rnd2 --out ../../report/KiT/experimental/random_redesign_rnd1_rnd2.json
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "paper-rss" / "figures"))
import fig4_sync as F  # noqa: E402

DESIGNS = ROOT / "design" / "output" / "study" / "exploratory" / "e26_random_redesign"
TASKS = {"pull": {"point": lambda h: F.pull_pairs(h, "point"), "hydro": lambda h: F.pull_pairs(h, "hydro")},
         "acquire": {"point": lambda h: F.acquire_pairs(h, "point", "e23"),
                     "hydro": lambda h: F.acquire_pairs(h, "hydro", "e23h")}}
PERMS, BOOT = 20000, 10000


def rank(v):
    v = np.asarray(v, dtype=float)
    order = np.argsort(v, kind="mergesort")
    r = np.empty(len(v))
    r[order] = np.arange(len(v))
    for x in np.unique(v):  # average ties
        m = v == x
        r[m] = r[m].mean()
    return r


def spearman(x, y):
    return float(np.corrcoef(rank(x), rank(y))[0, 1])


def partial(x, y, z):
    """Rank partial correlation of x and y given z (Pearson partial on ranks)."""
    rx, ry, rz = rank(x), rank(y), rank(z)
    rxy, rxz, ryz = np.corrcoef(rx, ry)[0, 1], np.corrcoef(rx, rz)[0, 1], np.corrcoef(ry, rz)[0, 1]
    return float((rxy - rxz * ryz) / np.sqrt((1 - rxz ** 2) * (1 - ryz ** 2)))


def perm_p(x, y, rng, sided):
    rho = spearman(x, y)
    rx, ry = rank(x), rank(y)
    null = np.array([np.corrcoef(rx, rng.permutation(ry))[0, 1] for _ in range(PERMS)])
    if sided == "greater":
        return rho, float((np.sum(null >= rho - 1e-12) + 1) / (PERMS + 1))
    return rho, float((np.sum(np.abs(null) >= abs(rho) - 1e-12) + 1) / (PERMS + 1))


def partial_perm_p(e, x, z, rng):
    """Two-sided permutation p for the rank partial correlation: permute the residual of rank(e) on rank(z)
    (Freedman-Lane)."""
    obs = partial(e, x, z)
    re, rx, rz = rank(e), rank(x), rank(z)
    A = np.column_stack([np.ones(len(rz)), rz])
    fit = A @ np.linalg.lstsq(A, re, rcond=None)[0]
    res = re - fit
    null = []
    for _ in range(PERMS):
        ep = fit + rng.permutation(res)
        rxy, rxz, ryz = np.corrcoef(ep, rx)[0, 1], np.corrcoef(ep, rz)[0, 1], np.corrcoef(rx, rz)[0, 1]
        null.append((rxy - rxz * ryz) / np.sqrt((1 - rxz ** 2) * (1 - ryz ** 2)))
    null = np.array(null)
    return obs, float((np.sum(np.abs(null) >= abs(obs) - 1e-12) + 1) / (PERMS + 1))


def boot_ci(fn, arrays, rng):
    n = len(arrays[0])
    vals = []
    for _ in range(BOOT):
        i = rng.integers(0, n, n)
        sub = [a[i] for a in arrays]
        if any(len(np.unique(s)) < 3 for s in sub):
            continue
        v = fn(*sub)
        if np.isfinite(v):
            vals.append(v)
    return [float(np.percentile(vals, 2.5)), float(np.percentile(vals, 97.5))]


def tests(e, dc, ds, seed=0):
    rng = np.random.default_rng(seed)
    e, dc, ds = map(np.asarray, (e, dc, ds))
    rc, pc = perm_p(e, dc, rng, "greater")
    _, pc2 = perm_p(e, dc, rng, "two")
    rs, ps = perm_p(e, ds, rng, "two")
    prc, pprc = partial_perm_p(e, dc, ds, rng)
    prs, pprs = partial_perm_p(e, ds, dc, rng)
    return {"n": int(len(e)),
            "rho_c": rc, "p_c_one_sided": pc, "p_c_two_sided": pc2, "ci_c": boot_ci(spearman, [e, dc], rng),
            "rho_s": rs, "p_s_two_sided": ps, "ci_s": boot_ci(spearman, [e, ds], rng),
            "partial_c_given_s": prc, "p_partial_c": pprc, "ci_partial_c": boot_ci(partial, [e, dc, ds], rng),
            "partial_s_given_c": prs, "p_partial_s": pprs, "ci_partial_s": boot_ci(partial, [e, ds, dc], rng),
            "verdict": {"1_rho_c_pos_sig": bool(rc > 0 and pc < 0.05), "2_rho_s_not_sig": bool(ps >= 0.05),
                        "3_partial_c_pos": bool(prc > 0)}}


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--contact", nargs="+", default=["point", "hydro"])
    p.add_argument("--tags", nargs="+", default=["rnd1"], help="samples to test together (designs_<tag>.csv)")
    p.add_argument("--out", type=Path, default=ROOT / "report" / "KiT" / "experimental" / "random_redesign_rnd1.json")
    args = p.parse_args()
    designs = [r for t in args.tags for r in csv.DictReader((DESIGNS / f"designs_{t}.csv").open())]
    dcs = {r["name"]: float(r["contact_change_mm"]) for r in designs}
    dss = {r["name"]: float(r["skeleton_change_mm"]) for r in designs}
    cps = {r["name"]: float(r["c_pad_mean"]) for r in designs}
    names = sorted(dcs)
    dc_all, ds_all = np.array([dcs[h] for h in names]), np.array([dss[h] for h in names])
    out = {"sample": {"n": len(names), "d_contact_range_mm": [float(dc_all.min()), float(dc_all.max())],
                      "d_skel_range_mm": [float(ds_all.min()), float(ds_all.max())],
                      "rho_dc_ds": spearman(dc_all, ds_all),
                      "c_pad_range": [min(cps.values()), max(cps.values())]},
           "hands": {h: {"d_contact": dcs[h], "d_skel": dss[h], "c_pad": cps[h]} for h in names}, "results": {}}
    s = out["sample"]
    print(f"sample n {s['n']}: D_c {s['d_contact_range_mm'][0]:.2f}-{s['d_contact_range_mm'][1]:.2f} mm, "
          f"D_s {s['d_skel_range_mm'][0]:.2f}-{s['d_skel_range_mm'][1]:.2f} mm, rho(D_c, D_s) {s['rho_dc_ds']:+.2f}, "
          f"C_pad {s['c_pad_range'][0]:.3f}-{s['c_pad_range'][1]:.3f}")
    # check: the pair functions reproduce the published E (fig4_sync.json) for R
    ref = json.loads((ROOT / "report" / "KiT" / "study3" / "data" / "fig4_sync.json").read_text())
    for task in TASKS:
        v = np.array(list(TASKS[task]["point"]("R").values()))
        e_r = float(np.median(np.abs(v - 1)))
        assert abs(e_r - ref["tasks"][task]["hands"]["R"]["E"]) < 1e-9, (task, e_r)
    print("check: R's point E reproduces fig4_sync.json for pull and acquire")
    for task in TASKS:
        for contact in args.contact:
            per, missing = {}, []
            for h in names:
                try:
                    v = np.array(list(TASKS[task][contact](h).values()))
                except (FileNotFoundError, TypeError, AttributeError):  # no logs (hand not exported)
                    v = np.array([])
                if len(v) == 0:
                    missing.append(h)
                    continue
                per[h] = {"E": float(np.median(np.abs(v - 1))), "pairs": int(len(v)),
                          "bias_median": float(np.median(v - 1))}
                out["hands"][h].setdefault(task, {})[contact] = per[h]
            if len(per) < 5:
                print(f"{task} {contact}: {len(per)} hands with E, skipped")
                continue
            hs = sorted(per)
            res = {"all": tests([per[h]["E"] for h in hs], [dcs[h] for h in hs], [dss[h] for h in hs]),
                   "undefined": missing}
            h10 = [h for h in hs if per[h]["pairs"] >= 10]
            if len(h10) >= 5 and len(h10) < len(hs):
                res["pairs>=10"] = tests([per[h]["E"] for h in h10], [dcs[h] for h in h10], [dss[h] for h in h10])
            sub = np.array([dcs[h] for h in hs]), np.array([dss[h] for h in hs])
            res["sample_in_test"] = {"d_contact_range_mm": [float(sub[0].min()), float(sub[0].max())],
                                     "d_skel_range_mm": [float(sub[1].min()), float(sub[1].max())],
                                     "rho_dc_ds": spearman(*sub),
                                     "E_range": [min(per[h]["E"] for h in hs), max(per[h]["E"] for h in hs)],
                                     "pairs_range": [min(per[h]["pairs"] for h in hs), max(per[h]["pairs"] for h in hs)]}
            out["results"].setdefault(task, {})[contact] = res
            t = res["all"]
            print(f"{task:8s} {contact:5s} n {t['n']:2d} | rho_c {t['rho_c']:+.2f} (p1 {t['p_c_one_sided']:.4f}) "
                  f"CI [{t['ci_c'][0]:+.2f},{t['ci_c'][1]:+.2f}] | rho_s {t['rho_s']:+.2f} (p2 {t['p_s_two_sided']:.4f}) "
                  f"CI [{t['ci_s'][0]:+.2f},{t['ci_s'][1]:+.2f}] | pc|s {t['partial_c_given_s']:+.2f} "
                  f"(p {t['p_partial_c']:.4f}) CI [{t['ci_partial_c'][0]:+.2f},{t['ci_partial_c'][1]:+.2f}] | ps|c "
                  f"{t['partial_s_given_c']:+.2f} (p {t['p_partial_s']:.4f}) CI [{t['ci_partial_s'][0]:+.2f},"
                  f"{t['ci_partial_s'][1]:+.2f}] | undefined {missing}")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1))
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
