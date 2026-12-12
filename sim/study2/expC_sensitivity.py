"""SiT Study 2, Experiment C1: can force-resolution tuning recover the wrench while keeping normal compliance?
Native CPU MuJoCo 4.1, one configuration per row, every metric from the same setting.

Strategies: F multi-CCD off (S1/S2), F multi-CCD on (S3), W (S5), bump_s6 (S6). Effective normal stiffness 0.5x, 1x, 2x
the Drake-calibrated one: by Study 0's single-row relation depth ~ tau^2 at fixed damping ratio, tau = tau_cal / sqrt(f);
the achieved factor is measured (ball at 5 N: depth_cal / depth). Plus the training value (12 ms).
Per setting: held-out normal RMS against Drake (S2-20 protocol); tilt CoP RMS against Drake (S2-36 measurands, block,
+-0.25..4 deg, both axes, 2 and 5 N, load ramped); reliability: tilted rim (5 then 20 N), a 5 N step on ball and cube,
squeeze of cube and cylinder at 5 N (hold and shear: max spin, max penetration, backing contact).

    uv run python study2/expC_sensitivity.py out.json
"""

from __future__ import annotations

import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
DATA = HERE.parents[1] / "report/SiT/data"
CAL = json.loads((DATA / "study2_calibration_native_drake_mj41.json").read_text())
DRK = json.loads((DATA / "study2_tilt_measurands.json").read_text())
STRATS = [("F", 0), ("F", 1), ("W", 0), ("bump_s6", 0)]
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.25, 0.5, 1.0, 2.0, 4.0)


def evaluate(args):
    p, mc, label, tc = args[:4]
    ref_pad = args[4] if len(args) > 4 else p  # the physical surface whose Drake references apply (E3/E5: S6 meshes -> bump_s6)
    import calibrate_native as cn
    import opposing as op
    import tilt_measurands as tm
    import tilt_transient as tt
    from scenes.physics import TRAINING
    phys = dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc)
    # normal
    ref = {o: json.loads((DATA / "study2_drake_static.json").read_text())[ref_pad][o] for o in cn.OBJECTS}
    rec = {o: cn.press(p, o, bool(mc), tc) for o in cn.OBJECTS}
    held = [o for o in cn.OBJECTS if o != "sphere"]
    normal = cn.rms_vs(ref, rec, held)
    d_ball = cn.depth_at(rec["sphere"], 5.0)
    errs = []; valid = 0
    for ax in ("x", "y"):
        for F in (2.0, 5.0):
            for th in TILTS:
                _, r = tm.mujoco_case((p, mc, ax, F, th, tc))
                dr = DRK[f"drake|{ref_pad}|None|{ax}|{F}|{th}"]; i = 1 if ax == "x" else 0
                ok = abs(r["Fz_over_F"] - 1) < 0.05 and abs(r["cop_vertical_mm"][i]) <= 8 and not (p.startswith(("W", "bump")) and r["indentation_mm"] > 0.85)
                if ok:
                    valid += 1; errs.append(r["cop_vertical_mm"][i] - dr["cop_vertical_mm"][i])
    tilt = float(np.sqrt(np.mean(np.square(errs)))) if errs else None
    # reliability
    tt._phys = lambda *_: phys; op._phys = lambda *_: phys
    rim = tt.tilted(p, bool(mc))
    steps = {o: tt.transient(p, o, bool(mc), "step") for o in ("ball", "cube")}
    sq = [op.run(p, o, bool(mc), 5.0) for o in ("cube", "cylinder")]
    rel = {"rim": [(x["F"], x["status"], round(x.get("sink_mm", float("nan")), 2)) for x in rim],
           "step_final_mm": {o: round(v["final_depth_mm"], 2) for o, v in steps.items()},
           "squeeze_max_spin": float(max(max(r["hold"]["spin_max_rad_s"], r["shear"]["spin_max_rad_s"]) for r in sq)),
           "squeeze_max_pen_mm": float(max(max(r["hold"]["pen_lower_max_mm"], r["hold"]["pen_upper_max_mm"], r["shear"]["pen_lower_max_mm"], r["shear"]["pen_upper_max_mm"]) for r in sq)),
           "squeeze_backing": float(max(max(r["hold"]["backing_frac"], r["shear"]["backing_frac"]) for r in sq))}
    return f"{p}|mccd{mc}|{label}", {"tc_s": tc, "ball_depth_5N_mm": d_ball, "normal_heldout_rms_mm": normal, "tilt_cop_rms_mm": tilt, "tilt_valid_of_40": valid, "reliability": rel}


def main():
    jobs = []
    for p, mc in STRATS:
        tcal = CAL[f"{p}|mccd{mc}"]["timeconst_calibrated_s"]
        for label, f in (("k0.5", 0.5), ("k1", 1.0), ("k2", 2.0)):
            jobs.append((p, mc, label, tcal / np.sqrt(f)))
        jobs.append((p, mc, "train12ms", 0.012))
    out = {"_meta": {"script": "sim/study2/expC_sensitivity.py", "rule": "tau = tau_cal / sqrt(f) (depth ~ tau^2, Study 0); achieved factor from the ball depth"}}
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(evaluate, jobs):
            out[k] = r
    for p, mc in STRATS:
        d1 = out[f"{p}|mccd{mc}|k1"]["ball_depth_5N_mm"]
        for lab in ("k0.5", "k1", "k2", "train12ms"):
            out[f"{p}|mccd{mc}|{lab}"]["achieved_stiffness_factor"] = d1 / out[f"{p}|mccd{mc}|{lab}"]["ball_depth_5N_mm"]
    Path(sys.argv[1]).write_text(json.dumps(dict(sorted(out.items())), indent=1, default=float))
    for k, r in sorted(out.items()):
        if k.startswith("_"):
            continue
        rl = r["reliability"]
        print(f"{k:24s} tc {r['tc_s']*1e3:5.1f} ms (x{r['achieved_stiffness_factor']:.2f}) | normal {r['normal_heldout_rms_mm']:.3f} | tilt CoP {('%.2f' % r['tilt_cop_rms_mm']) if r['tilt_cop_rms_mm'] is not None else 'n/a'} [{r['tilt_valid_of_40']}/40] | "
              f"rim {rl['rim']} | step {rl['step_final_mm']} | squeeze spin {rl['squeeze_max_spin']:.1f} pen {rl['squeeze_max_pen_mm']:.2f} back {rl['squeeze_backing']:.2f}")


if __name__ == "__main__":
    main()
