"""SiT Study 2 Experiment E4: positional robustness — S6 (sphere primitives), F + multi-CCD and W (nominal, 12 ms) against
Drake hydroelastic of the same surface at the same object position (block 16 mm and cube 10 mm; o under the object's
centre). Reads report/SiT/data/study2_expE4/tilt_<obj>_xy<x>,<y>.json; writes study2_expE4_summary.json.
Validity as master_dataset (contacts, |Fz/F - 1| < 0.05). Reference utility: the Drake CoP travel at +-4 deg.
"""

import json
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[2] / "report/SiT/data"
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)
CFG = {("bump_s6", "0"): "S6-P0", ("F", "1"): "F-P1", ("W", "0"): "W-P0"}


def ok(r, F):
    return r is not None and r.get("F_N") is not None and np.isfinite(r["F_N"][2]) and abs(r["F_N"][2] / F - 1) < 0.05


def main():
    out = {}
    for f in sorted((D / "study2_expE4").glob("tilt_*.json")):
        obj, xy = f.stem.split("_xy")[0][5:], f.stem.split("_xy")[1]
        d = json.loads(f.read_text())
        for (pad, mc), cid in CFG.items():
            e_cop, e_m, act, n, valid, ref_travel, worst = [], [], [], 0, 0, [], 0.0
            for ax in ("x", "y"):
                i = 1 if ax == "x" else 0; j = 0 if ax == "x" else 1
                for F in (2.0, 5.0):
                    rp = d.get(f"drake|{pad}|None|{ax}|{F}|4.0"); rm = d.get(f"drake|{pad}|None|{ax}|{F}|-4.0")
                    if ok(rp, F) and ok(rm, F):
                        ref_travel.append(abs(rp["cop_vertical_mm"][i] - rm["cop_vertical_mm"][i]) / 2)
                    for th in TILTS:
                        r = d.get(f"drake|{pad}|None|{ax}|{F}|{th}"); m = d.get(f"mujoco|{pad}|{mc}|{ax}|{F}|{th}")
                        if not ok(r, F):
                            continue
                        n += 1
                        if not ok(m, F):
                            continue
                        valid += 1
                        e = m["cop_vertical_mm"][i] - r["cop_vertical_mm"][i]
                        e_cop.append(e); e_m.append(m["M_o_Nmm"][j] - r["M_o_Nmm"][j]); act.append(m.get("active", np.nan))
                        worst = max(worst, abs(e))
            rms = lambda e: float(np.sqrt(np.mean(np.square(e)))) if e else None
            out[f"{cid}|{obj}|xy{xy}"] = {"valid": valid, "of": n, "cop_rms_mm": rms(e_cop), "cop_worst_mm": worst, "moment_rms_Nmm": rms(e_m),
                                          "active_median": float(np.nanmedian(act)) if act else None, "active_min": float(np.nanmin(act)) if act else None,
                                          "ref_cop_travel_4deg_mm": float(np.mean(ref_travel)) if ref_travel else None}
    (D / "study2_expE4_summary.json").write_text(json.dumps(out, indent=1))
    print("| Config | Object | Position (x, y) [mm] | Valid | CoP RMS [mm] | CoP worst [mm] | Moment RMS [N mm] | Force-bearing contacts, median (min) | Reference CoP travel at 4 deg [mm] |")
    print("|---|---|---|---|---|---|---|---|---|")
    for k, v in out.items():
        c, o, xy = k.split("|")
        f = lambda x, p=2: "n/a" if x is None else f"{x:.{p}f}"
        print(f"| {c} | {o} | {xy[2:]} | {v['valid']}/{v['of']} | {f(v['cop_rms_mm'])} | {f(v['cop_worst_mm'])} | {f(v['moment_rms_Nmm'])} | {f(v['active_median'],0)} ({f(v['active_min'],0)}) | {f(v['ref_cop_travel_4deg_mm'])} |")


if __name__ == "__main__":
    main()
