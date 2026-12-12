"""SiT Study 2 F6: does one contact stiffness give both static fidelity (against the FEA) and dynamic reliability?
A time-constant sweep for S6 (spheres) and F + multi-CCD between the training value (12 ms, reliable) and the
FEA-calibrated one (unreliable): per tau, the S2-36 block tilt against the FEA (E0; CoP RMS over both axes, 2 and 5 N)
and the reliability battery of E5 (tilted rim, 5 N step, squeeze). MuJoCo 4.1, CPU, one worker (the FEA runs alongside).

    uv run python study2/expF6_tradeoff.py   ->  report/SiT/data/study2_expF6_tradeoff.json
"""

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
D = HERE.parents[1] / "report/SiT/data"
TAUS = (0.012, 0.014, 0.017, 0.021, 0.027, 0.035)
CASES = [("bump_s6", 0), ("F", 1)]
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)


def fea_ref(pad):
    out = {}
    for f in sorted((D / "study2_fea").glob("f2_tilt*.json")):
        for k, v in json.loads(f.read_text()).items():
            p = k.split("|")
            if len(p) == 11 and p[1] == pad and p[6] == "E1" and p[10] == "xy0,0" and v.get("valid"):
                out[(p[3], float(p[4][1:]), float(p[5]))] = v
    return out


def main():
    import expC_sensitivity as ec
    import tilt_measurands as tm
    path = D / "study2_expF6_tradeoff.json"; out = json.loads(path.read_text()) if path.exists() else {}
    for p, mc in CASES:
        ref = fea_ref(p)
        for tc in TAUS:
            key = f"{p}|mccd{mc}|tau{tc * 1e3:g}ms"
            if key in out:
                continue
            e = []
            for (ax, F, th), r in ref.items():
                _, m = tm.mujoco_case((p, mc, ax, F, th, tc))
                i = 1 if ax == "x" else 0
                if abs(m["Fz_over_F"] - 1) < 0.05:
                    e.append(m["cop_vertical_mm"][i] - r["cop_vertical_mm"][i])
            _, rel = ec.evaluate((p, mc, "sweep", tc))
            out[key] = {"tau_s": tc, "cop_rms_vs_fea_mm": float(np.sqrt(np.mean(np.square(e)))), "valid": len(e), "of": len(ref),
                        "reliability": rel["reliability"], "ball_depth_5N_mm": rel["ball_depth_5N_mm"]}
            path.write_text(json.dumps(out, indent=1, default=float))
            r = rel["reliability"]
            print(key, f"CoP vs FEA {out[key]['cop_rms_vs_fea_mm']:.2f} mm [{len(e)}/{len(ref)}] rim {r['rim']} step {r['step_final_mm']} squeeze spin {r['squeeze_max_spin']:.1f}", flush=True)


if __name__ == "__main__":
    main()
