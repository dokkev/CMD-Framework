"""SiT Study 2 Experiment E5: the reliability battery of Experiment C1 (``expC_sensitivity.evaluate``: tilted rim at 5 then
20 N, a 5 N step on ball and cube, squeeze of cube and cylinder at 5 N) for the configurations not yet measured, in two
parameter regimes: ``nominal`` (training, tau = 12 ms) and ``cal_hydro`` (the Drake-hydroelastic calibrated tau; the S6
meshes take S6's, flat_hull flat's: same physical surface). A third regime ``cal_fea`` is added by Experiment F5.
The normal and tilt errors computed alongside use the Drake references of the physical surface (ref pad).

    uv run python study2/expE5_reliability.py out.json [--regime=cal_fea --taus=study2_fea/f5_calibration.json]
"""

import json
import sys
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import expC_sensitivity as ec  # noqa: E402

DATA = HERE.parents[1] / "report/SiT/data"
CASES = [("C", 0), ("C", 1), ("flat", 0), ("flat", 1), ("W", 1), ("bump_s6_mesh16", 0), ("bump_s6_mesh16", 1), ("flat_hull", 0), ("flat_hull", 1)]
REF = {"bump_s6_mesh16": "bump_s6", "bump_s6_mesh32": "bump_s6", "flat_hull": "flat"}


def job(args):
    p, mc, label, tc = args
    k, r = ec.evaluate((p, mc, label, tc, REF.get(p, p)))
    return k, {**r, "reference_pad": REF.get(p, p)}


def main():
    regime = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("--regime=")), None)
    taus = next((a.split("=", 1)[1] for a in sys.argv if a.startswith("--taus=")), None)
    jobs = []
    for p, mc in (CASES if regime is None else CASES + [("F", 0), ("F", 1), ("W", 0), ("bump_s6", 0), ("bump_s6", 1)]):
        ref = REF.get(p, p)
        if regime is None:
            jobs.append((p, mc, "nominal", 0.012))
            jobs.append((p, mc, "cal_hydro", ec.CAL[f"{ref}|mccd{mc}"]["timeconst_calibrated_s"]))
        else:
            t = json.loads((DATA / taus).read_text())
            if f"{p}|mccd{mc}" in t and "timeconst_calibrated_s" in t[f"{p}|mccd{mc}"]:
                jobs.append((p, mc, regime, t[f"{p}|mccd{mc}"]["timeconst_calibrated_s"]))
    path = Path(sys.argv[1]); out = json.loads(path.read_text()) if path.exists() else {}
    out["_meta"] = {"script": "sim/study2/expE5_reliability.py", "battery": "expC_sensitivity.evaluate", "mujoco": "4.1"}
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(job, jobs):
            out[k] = r; print(k, r["reliability"], flush=True)
            path.write_text(json.dumps(dict(sorted(out.items())), indent=1, default=float))


if __name__ == "__main__":
    main()
