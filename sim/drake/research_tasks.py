"""Study 3's other Drake tasks (23 acquisition, 29z fingertip disk, 35 box pivot, 38 hook) on the research joint design's
hands, each scored by its own Study 3 analysis (analyze_roll.error / tip_error, box_pivot and hook_pull hand_error with
O's exclusions), against the research O (run_research.sh). Judgment 1: E_CoDe < E_Skeleton at each thickness;
judgment 2: Spearman rho(E, Delta_contact) > 0 over the six redesigns (exact one-sided permutation p).

    uv run python research_tasks.py [--out logs/research_tasks.json]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import analyze as A
import analyze_roll as AR
import box_pivot as BP
import hook_pull as HP
from research_e import CODE, HANDS, SKEL


def pullin(hand):
    if hand == "O@n":  # O's +0.05 deg run against O
        load = AR.load
        AR.load = lambda h, m, c, tag, s, r: load("O", m, c, "res23n" if h == "O@n" else tag, s, r)
        try:
            return AR.error("O@n", "point", "res23")
        finally:
            AR.load = load
    return AR.error(hand, "point", "res23")


def tipdial(hand):
    return AR.tip_error("O@res29zn" if hand == "O@n" else hand, "point", "res29z")


def pivot(hand):
    keep, _ = BP.o_keep("res35")
    return BP.hand_error("O", "res35n", keep) if hand == "O@n" else BP.hand_error(hand, "res35", keep)


def hook(hand):
    keep, _ = HP.o_keep("res38")
    return HP.hand_error("O", "res38n", keep) if hand == "O@n" else HP.hand_error(hand, "res38", keep)


TASKS = {"23 acquisition": pullin, "29z fingertip disk": tipdial, "35 box pivot": pivot, "38 hook": hook}


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, default=None)
    p.add_argument("--tasks", nargs="+", default=list(TASKS))
    args = p.parse_args()
    AR.TASK, AR.RANDOM = "pullin", False
    changes = json.loads(HANDS.read_text())
    out = {}
    for name in args.tasks:
        fn = TASKS[name]
        if name.startswith("29z"):
            AR.TASK, AR.RANDOM = "tipdial_z", True
        else:
            AR.TASK, AR.RANDOM = "pullin", False
        try:
            rows = {h: fn(h) for h in [*CODE.values(), *SKEL.values()]}
            noise = fn("O@n")
        except FileNotFoundError as err:
            print(f"{name}: missing runs ({err})")
            continue
        print(f"== {name}" + (f"  (noise floor E {100 * noise['E']:.2f}%)" if noise and noise.get("E") is not None else ""))
        for h, r in rows.items():
            c = changes[h]
            extra = ", ".join(f"{k} {r[k]}" for k in ("lost", "over_pressed") if r and k in r)
            print(f"  {h:15s} contact {c['contact_mm']:4.2f} skel {c['skel_mm']:4.2f} | "
                  + (f"E {100 * r['E']:6.1f}% ({r['pairs']} pairs{', ' + extra if extra else ''})" if r and r.get("E") is not None
                     else "no score"))
        j1 = {t: (rows[CODE[t]] or {}).get("E") is not None and (rows[SKEL[t]] or {}).get("E") is not None
              and rows[CODE[t]]["E"] < rows[SKEL[t]]["E"] for t in (5, 7, 9)}
        scored = [h for h in rows if rows[h] and rows[h].get("E") is not None]
        rho, pp = A.spearman_perm([changes[h]["contact_mm"] for h in scored], [rows[h]["E"] for h in scored])
        rs, _ = A.spearman_perm([changes[h]["skel_mm"] for h in scored], [rows[h]["E"] for h in scored])
        print(f"  judgment 1 (E_CoDe < E_Skel) at 5/7/9 mm: {j1}; rho(E, contact) {rho:.2f} p {pp:.4f} over "
              f"{len(scored)} hands; rho(E, skel) {rs:.2f}")
        out[name] = {"rows": rows, "noise": noise, "judgment1": j1, "rho_contact": [rho, pp], "rho_skel": rs}
    if args.out:
        args.out.write_text(json.dumps(out, indent=1, default=float))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
