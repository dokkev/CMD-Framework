"""Table II's outcome deviation: how far a redesign's task outcome is from O's under the same command and the original
interface (friction 1.3), median over placements of |Y_H - Y_O| / |Y_O|, for the three named 7 mm redesigns in the
four Drake tasks, point and hydroelastic contact. Same pairs and gates as the effect error E (fig4_sync.py's pair functions, repeated
here with the outcomes kept); dial and pivot on the first 32 randomized draws, as Table II's E. The effect error
recomputed from these pairs is asserted against report/KiT/study3/data/fig4_sync.json. Writes
report/KiT/study3/data/outcome_dev.json.

    cd sim/drake && uv run python ../../paper-rss/figures/outcome_dev.py
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim" / "drake"))
import analyze as A  # noqa: E402
import analyze_roll as AR  # noqa: E402
import box_pivot as BP  # noqa: E402

S3 = ROOT / "report" / "KiT" / "study3" / "data"
MU = (1.3, 2.0)
NAME = {"U": "U", "S": "conv_e25", "C": "mrmid_free"}


def pull(hand, contact="point"):
    """Pull-out load (e21): fig4_sync.pull_pairs."""
    out = {}
    for r in A.RADII:
        by = {(h, m): {A.key(e): e for e in A.load_drake(h, m, contact, "e21", r)} for h in ("O", hand) for m in MU}
        for k in by[("O", MU[0])]:
            es = [by[hm].get(k) for hm in by]
            if any(e is None or not e["gate0"]["pass"] or e["limit"]["f_limit_n"] is None for e in es):
                continue
            o_lo, o_hi, h_lo, h_hi = (by[hm][k]["limit"]["f_limit_n"] for hm in
                                      (("O", 1.3), ("O", 2.0), (hand, 1.3), (hand, 2.0)))
            if abs(o_hi - o_lo) < 1e-9:
                continue
            out[(r,) + tuple(k)] = (o_lo, h_lo, (h_hi - h_lo) / (o_hi - o_lo))
    return out


def acquire(hand, contact="point"):
    """Drawn-in distance (e23): fig4_sync.acquire_pairs."""
    AR.TASK = "pullin"
    _, _, variants, rk, metric, min_effect, _ = AR.TASKS["pullin"]
    out = {}
    for s in variants:
        for r in AR.RADII:
            runs = {(h, m): AR.load(h, m, contact, "e23" if contact == "point" else "e23h", s, r) for h in ("O", hand) for m in MU}
            for k in runs[("O", MU[0])]:
                es = {hm: runs[hm].get(k) for hm in runs}
                if any(e is None or not e["gate0"]["pass"] or e.get(rk) is None for e in es.values()):
                    continue
                if not all(es[("O", m)][rk]["held"] for m in MU):
                    continue
                o0, o1 = es[("O", MU[0])][rk][metric], es[("O", MU[1])][rk][metric]
                if abs(o1 - o0) < min_effect:
                    continue
                if not all(es[(hand, m)][rk]["held"] for m in MU):
                    continue
                h0, h1 = es[(hand, MU[0])][rk][metric], es[(hand, MU[1])][rk][metric]
                out[(s, r) + tuple(k)] = (o0, h0, (h1 - h0) / (o1 - o0))
    return out


def dial(hand, contact="point"):
    """Disk rotation (e29z, randomized draws): fig4_sync.dial_pairs(random=True); first 32 draws."""
    AR.TASK, AR.RANDOM = "tipdial_z", True
    out = {}
    tag = "e29z" if contact == "point" else "e29zh"
    o = {m: AR.tip_load("O", m, contact, tag, "any") for m in MU}
    hh = {m: AR.tip_load(hand, m, contact, tag, "any") for m in MU}
    for k in o[MU[0]]:
        os_ = [o[m][k] for m in MU]
        if not all(d["touched"] for d in os_):
            continue
        if any(d["distal_force_max_n"] / AR.POINT_K > AR.TIP_PEN_MM or d["proximal_force_max_n"] > AR.PROX_TOUCH_N
               for d in os_):
            continue
        d_o = os_[1]["rotation_deg"] - os_[0]["rotation_deg"]
        if abs(d_o) < 0.3:
            continue
        hs = [hh[m].get(k) for m in MU]
        if any(d is None or not d["touched"] for d in hs):
            continue
        if max(d["distal_force_max_n"] for d in hs) / AR.POINT_K > AR.TIP_PEN_MM:
            continue
        if (k[1] if isinstance(k, tuple) else k) < 32:
            out[k] = (os_[0]["rotation_deg"], hs[0]["rotation_deg"], (hs[1]["rotation_deg"] - hs[0]["rotation_deg"]) / d_o)
    AR.RANDOM = False
    return out


def pivot(hand, contact="point"):
    """Block tilt (e35): fig4_sync.pivot_pairs; first 32 draws."""
    tag = "e35" if contact == "point" else "e35h"
    keep, _ = BP.o_keep(tag)
    h = BP._load(hand, tag)
    out = {}
    for k, o in keep.items():
        runs = [h[k][f"{m:g}"] for m in BP.MU]
        if any("solver_fail" in x for x in runs) or any(BP.lost(x) for x in runs):
            continue
        if max(x["pen_mm"] for x in runs) > BP.PEN_MM:
            continue
        if (k[1] if isinstance(k, tuple) else k) < 32:
            out[k] = (o[0]["tilt_deg"], runs[0]["tilt_deg"],
                      (runs[1]["tilt_deg"] - runs[0]["tilt_deg"]) / (o[1]["tilt_deg"] - o[0]["tilt_deg"]))
    return out


def main():
    ref = json.load(open(S3 / "fig4_sync.json"))
    out = {"note": __doc__.splitlines()[0], "definition": "median over pairs of |Y_H - Y_O| / |Y_O| at friction 1.3",
           "tasks": {}}
    for contact in ("point", "hydro"):
        blk = out["tasks"] if contact == "point" else out.setdefault("hydro", {})
        for task, fn in (("pull", pull), ("acquire", acquire), ("dial", dial), ("pivot", pivot)):
            blk[task] = {}
            for hh, name in NAME.items():
                pr = fn(name, contact)
                yo = np.array([v[0] for v in pr.values()])
                yh = np.array([v[1] for v in pr.values()])
                ratio = np.array([v[2] for v in pr.values()])
                e = float(np.median(np.abs(ratio - 1)))
                if contact == "hydro":
                    want = ref["hydro"][task][hh]["E"]
                else:
                    want = (ref["first32"][task][hh]["E"] if task in ("dial", "pivot") else ref["tasks"][task]["hands"][hh]["E"])
                assert abs(e - want) < 1e-9, (contact, task, hh, e, want)  # the same pairs as the effect error
                ok = np.abs(yo) > 1e-9
                dev = (yh[ok] - yo[ok]) / np.abs(yo[ok])
                blk[task][hh] = {"dev": float(np.median(np.abs(dev))), "dev_signed": float(np.median(dev)),
                                 "E": e, "pairs": int(len(ratio)), "pairs_dev": int(ok.sum()),
                                 "O_outcome_median": float(np.median(yo))}
                print(f"{contact:5s} {task:8s} {hh}  deviation {100 * blk[task][hh]['dev']:6.1f}%  (signed "
                      f"{100 * blk[task][hh]['dev_signed']:+6.1f}%)  E {100 * e:5.1f}%  pairs {len(ratio)}")
    (S3 / "outcome_dev.json").write_text(json.dumps(out, indent=1))
    print(S3 / "outcome_dev.json")


if __name__ == "__main__":
    main()
