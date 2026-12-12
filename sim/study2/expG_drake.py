"""SiT Study 2 Experiment G2: Drake hydroelastic with its compliance calibrated to the FEA — the hydroelastic model's
fidelity ceiling (CPU, Drake 1.58, static press; not a training engine, so its cost is not compared with GPU runs).

Per pad: the pressure-per-depth k (``drake_static.K_PAD``) is bisected in log k so the R10 sphere at 5 N matches the
FEA indentation (``study2_fea/f1_normal.json``), then frozen; held-out normal points (sphere 2 / 20 N, cube and bar at
5 N where the FEA has them); then the S2-36 block tilt with that k (``tilt_measurands.py --drake-only --drake-k``).

    uv run python study2/expG_drake.py   ->  report/SiT/data/study2_expG_drake_calibration.json
"""

import json
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
D = HERE.parents[1] / "report/SiT/data"
PADS = ("F", "C", "W", "bump_s6", "flat")
RES = next((float(a[6:]) for a in sys.argv if a.startswith("--res=")), None)  # G-R: resolution hint [m]
if RES:
    PADS = ("F", "C", "bump_s6")
OBJ = {"sphere10": "sphere", "cube10": "cube", "bar10": "bar"}


def fea(pad):
    out = {}
    for k, v in json.loads((D / "study2_fea/f1_normal.json").read_text()).items():
        p = k.split("|")
        if len(p) == 11 and p[1] == pad and p[6] == "E1" and p[7] == "nu0.45" and v.get("valid"):
            out[(p[2], float(p[4][1:]))] = v["indentation_mm"]
    return out


def depth(pad, k, obj="sphere", F=5.0):
    import drake_static as ds
    ds.K_PAD = k; ds.RES_HINT = RES
    _, _, res = ds.press((pad, obj))
    return next((r["depth_mm"] for r in res if r["F"] == F and not r["lost"]), None), res


def job(pad):
    ref = fea(pad); target = ref.get(("sphere10", 5.0))
    if target is None:
        return pad, {"status": "reference unresolved"}
    lo, hi = 1e6, 1e11
    for _ in range(16):
        mid = np.sqrt(lo * hi); d, _ = depth(pad, mid)
        if d is None or d > target:
            lo = mid
        else:
            hi = mid
    k = float(np.sqrt(lo * hi))
    rec = {o: depth(pad, k, OBJ[o])[1] for o in OBJ}
    errs = []
    for (o, F), dref in ref.items():
        if not (o == "sphere10" and F == 5.0):
            dm = next((r["depth_mm"] for r in rec[o] if r["F"] == F and not r["lost"]), None)
            if dm is not None:
                errs.append(dm - dref)
    return pad, {"k_Pa_per_m": k, "fea_target_depth_mm": target, "achieved_depth_mm": next(r["depth_mm"] for r in rec["sphere10"] if r["F"] == 5.0),
                 "heldout_normal_rms_mm": float(np.sqrt(np.mean(np.square(errs)))) if errs else None, "heldout_n": len(errs), "depths": rec}


def main():
    tag = f"_res{RES * 1e3:g}mm" if RES else ""
    path = D / f"study2_expG_drake_calibration{tag}.json"; out = json.loads(path.read_text()) if path.exists() else {}
    todo = [p for p in PADS if "k_Pa_per_m" not in out.get(p, {})]
    with Pool(2) as pool:
        for p, r in pool.imap_unordered(job, todo):
            out[p] = r; path.write_text(json.dumps(out, indent=1, default=float)); print(p, {k: v for k, v in r.items() if k != "depths"}, flush=True)
    for p in PADS:
        if "k_Pa_per_m" in out.get(p, {}):
            subprocess.run([sys.executable, str(HERE / "tilt_measurands.py"), str(D / f"study2_expG_drake_tilt_calfea{tag}.json"), f"--pads={p}", "--drake-only",
                            f"--drake-k={out[p]['k_Pa_per_m']}"] + ([f"--drake-res={RES}"] if RES else []), check=False)


if __name__ == "__main__":
    main()
