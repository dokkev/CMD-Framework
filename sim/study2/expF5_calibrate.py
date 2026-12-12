"""SiT Study 2 Experiment F5: calibrate each point-contact configuration's one normal parameter (the solref time constant)
against the FEA reference — sphere R 10 mm at 5 N, the S2-20 protocol (``calibrate_native.press``) — then freeze it.
Depth grows monotonically with tau (Study 0: depth ~ tau^2 at fixed damping ratio); bisection in log tau on
[2 dt, 0.3 s]. Below 2 dt MuJoCo's refsafe clamps tau: a target stiffer than the floor is reported as floor-limited
(achieved != requested). Held-out normal error against FEA: cube 10 and bar 10 at 2, 5, 20 N and the sphere at 2, 20 N.

    uv run python study2/expF5_calibrate.py   ->  report/SiT/data/study2_fea/f5_calibration.json
"""

import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
D = HERE.parents[1] / "report/SiT/data/study2_fea"
CASES = [("C", 0), ("C", 1), ("F", 0), ("F", 1), ("flat", 0), ("flat", 1), ("W", 0), ("W", 1), ("bump_s6", 0), ("bump_s6", 1),
         ("bump_s6_mesh16", 0), ("bump_s6_mesh16", 1)]
REF = {"bump_s6_mesh16": "bump_s6", "bump_s6_mesh32": "bump_s6", "flat_hull": "flat"}
OBJ = {"sphere10": "sphere", "cube10": "cube", "bar10": "bar"}
FLOOR = 2 / 240
E_REL = next((float(a[4:]) for a in sys.argv if a.startswith("--E=")), 1.0)  # material sensitivity: E = E_REL x E0
SRC = "f1_normal.json" if E_REL == 1.0 else f"f4_material_E{E_REL:g}.json"


def fea_depths(pad):
    d = json.loads((D / SRC).read_text()); out = {}
    for k, v in d.items():
        p = k.split("|")
        if len(p) == 11 and p[1] == pad and p[6] == f"E{E_REL:g}" and p[7] == "nu0.45" and p[5] == "0" and v.get("valid"):
            out[(p[2], float(p[4][1:]))] = v["indentation_mm"]
    return out


def job(c):
    import calibrate_native as cn
    p, mc = c; ref = fea_depths(REF.get(p, p))
    target = ref.get(("sphere10", 5.0))
    if target is None:
        return f"{p}|mccd{mc}", {"status": "reference unresolved"}
    depth = lambda tc: cn.depth_at(cn.press(p, "sphere", bool(mc), tc), 5.0)
    lo, hi = FLOOR, 0.3
    d_lo = depth(lo)
    if d_lo is not None and d_lo >= target:
        tc, floor = lo, True
    else:
        for _ in range(22):
            mid = np.sqrt(lo * hi); dm = depth(mid)
            if dm is None or dm > target:
                hi = mid
            else:
                lo = mid
        tc, floor = np.sqrt(lo * hi), False
    rec = {o: cn.press(p, OBJ[o], bool(mc), tc) for o in OBJ}
    errs = []
    for (o, F), dref in ref.items():
        if o in OBJ and not (o == "sphere10" and F == 5.0):
            dm = cn.depth_at(rec[o], F)
            if dm is not None:
                errs.append(dm - dref)
    return f"{p}|mccd{mc}", {"timeconst_calibrated_s": float(tc), "floor_limited": floor, "fea_target_depth_mm": target,
                             "achieved_depth_mm": cn.depth_at(rec["sphere10"], 5.0),
                             "heldout_normal_rms_mm": float(np.sqrt(np.mean(np.square(errs)))) if errs else None, "heldout_n": len(errs),
                             "depths": {o: rec[o] for o in OBJ}}


def main():
    out = {"_meta": {"script": "sim/study2/expF5_calibrate.py", "reference": f"{SRC} (E = {E_REL:g} E0, nu 0.45, h 0.5)", "floor_s": FLOOR}}
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(job, CASES):
            out[k] = r; print(k, {kk: v for kk, v in r.items() if kk != "depths"}, flush=True)
    (D / ("f5_calibration.json" if E_REL == 1.0 else f"f5_calibration_E{E_REL:g}.json")).write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
