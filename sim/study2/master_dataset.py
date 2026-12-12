"""SiT Study 2 Experiments E/F: the master dataset — every representation's tilt wrench against each reference, one row
per (configuration, parameter regime, reference, direction, load), from the stored raw runs (no simulation here).

Configuration ID = <morphology>-<P0|P1|M0|M1|H>: P = the standard collider (point contact), M = S6's mesh array, digit
= multi-CCD off/on, H = hydroelastic (Drake; engine named in the row). Regimes: ``nominal`` (training contact model,
tau = 12 ms), ``cal_hydro`` (one time constant per pad from the Drake-hydroelastic R10 calibration, S2-20),
``cal_fea`` (from the FEA R10 calibration, Experiment F5), ``nominal_mu0`` (nominal, friction 0.001: matched to the
frictionless FEA). References: ``drake_hydro`` (S2-36 Drake runs) and ``fea`` (Experiment F2, E = E0, nu = 0.45).

Measurands (S2-36): the vertical-force-weighted CoP along the lever (y for tilts about x, x for tilts about y), the
moment about the tilt axis at o, the indentation. A case is valid if it has contacts and carries the load (|Fz/F - 1|
< 0.05); invalid cases are counted, never scored. Pooled RMS over directions and loads = sqrt(mean(RMS^2)) over the
groups (equal-sized when all are valid).

    uv run python study2/master_dataset.py   ->  report/SiT/data/study2_master.csv, study2_master_tilt.json
"""

import csv
import json
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[2] / "report/SiT/data"
MORPH = {"C": "C", "F": "F", "flat": "FL", "W": "W", "bump": "B", "bump_s6": "S6", "bump_s6_mesh16": "S6", "bump_s6_mesh32": "S6",
         "flat_hull": "FL", "bump_c6": "C6", "bump_p8": "P8"}
COLLIDER = {"C": "mesh", "F": "mesh", "flat": "box", "W": "mesh array", "bump": "sphere array", "bump_s6": "sphere array",
            "bump_s6_mesh16": "mesh array (16 seg)", "bump_s6_mesh32": "mesh array (32 seg)", "flat_hull": "mesh"}
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)


def cfg_id(pad, mc):
    rep = "M" if "mesh" in pad or pad == "flat_hull" else "P"
    suf = {"bump_s6_mesh32": "(32)", "flat_hull": "(hull)"}.get(pad, "")
    return f"{MORPH[pad]}-{rep}{mc}{suf}"


def load(p):
    p = D / p
    return json.loads(p.read_text()) if p.exists() else {}


def measure(r, ax, F):
    if not r or not r.get("valid", True) or r.get("F_N") is None:
        return None
    Fz = r["F_N"][2]
    if not np.isfinite(Fz) or abs(Fz / F - 1) > 0.05:
        return None
    i = 1 if ax == "x" else 0
    return r["cop_vertical_mm"][i], r["M_o_Nmm"][0 if ax == "x" else 1], r["indentation_mm"]


def model_runs():
    """(cfg, pad, regime, engine) -> {(ax, F, th): raw}"""
    out = {}
    for fname, regime in (("study2_tilt_measurands.json", "cal_hydro"), ("study2_expE_tilt_calibrated.json", "cal_hydro"),
                          ("study2_expE_tilt_nominal.json", "nominal"), ("study2_expE_tilt_nominal_mu0.json", "nominal_mu0"),
                          ("study2_expE3_tilt_nominal.json", "nominal"), ("study2_expE3_tilt_nominal_mu0.json", "nominal_mu0"),
                          ("study2_expF5_tilt_calfea_mu0.json", "cal_fea_mu0"), ("study2_expF5_tilt_calfea.json", "cal_fea")):
        for k, r in load(fname).items():
            p = k.split("|")
            if len(p) != 6 or p[0] != "mujoco":
                continue
            _, pad, mc, ax, F, th = p
            out.setdefault((cfg_id(pad, int(mc)), pad, regime, "MuJoCo 4.1"), {})[(ax, float(F), float(th))] = r
    for fname, regime in (("study2_tilt_measurands.json", "hydro_k1e9"), ("study2_expG_drake_tilt_calfea.json", "cal_fea")):
        for k, r in load(fname).items():
            p = k.split("|")
            if len(p) == 6 and p[0] == "drake":
                _, pad, _, ax, F, th = p
                out.setdefault((f"{MORPH[pad]}-H", pad, regime, "Drake 1.58 hydroelastic"), {})[(ax, float(F), float(th))] = r
    return out


def references():
    refs = {}
    for k, r in load("study2_tilt_measurands.json").items():
        p = k.split("|")
        if len(p) == 6 and p[0] == "drake":
            _, pad, _, ax, F, th = p
            refs.setdefault(("drake_hydro", MORPH[pad] if pad != "bump" else "B"), {})[(ax, float(F), float(th))] = r
    for k, r in {k: v for f in sorted((D / "study2_fea").glob("f2_tilt*.json")) for k, v in json.loads(f.read_text()).items()}.items():
        p = k.split("|")
        if len(p) == 11 and p[0] == "fea" and p[2] == "block16" and p[6] == "E1" and p[7] == "nu0.45" and p[10] == "xy0,0":
            _, pad, _, ax, F, th = p[:6]
            refs.setdefault(("fea", MORPH[pad]), {})[(ax, float(F[1:]), float(th))] = r
    return refs


def main():
    runs, refs = model_runs(), references()
    rows, summ = [], {}
    for (cfg, pad, regime, engine), cases in sorted(runs.items()):
        morph = MORPH[pad]
        for (ref_id, rm), ref in refs.items():
            if rm != morph or (ref_id == "drake_hydro" and engine.startswith("Drake")):
                continue
            groups, cov = [], [0, 0]
            for ax in ("x", "y"):
                for F in (2.0, 5.0):
                    e_cop, e_m, e_n, n_ref = [], [], [], 0
                    for th in TILTS:
                        rr = measure(ref.get((ax, F, th)), ax, F)
                        if rr is None:
                            continue
                        n_ref += 1
                        mm = measure(cases.get((ax, F, th)), ax, F)
                        cov[1] += 1
                        if mm is None:
                            continue
                        cov[0] += 1
                        e_cop.append(mm[0] - rr[0]); e_m.append(mm[1] - rr[1]); e_n.append(mm[2] - rr[2])
                    if not n_ref:
                        continue
                    rms = lambda e: float(np.sqrt(np.mean(np.square(e)))) if e else np.nan
                    g = {"cfg": cfg, "pad": pad, "regime": regime, "engine": engine, "reference": ref_id, "axis": ax, "F_N": F,
                         "valid": len(e_cop), "of": n_ref, "cop_rms_mm": rms(e_cop), "moment_rms_Nmm": rms(e_m), "indent_rms_mm": rms(e_n),
                         "cop_worst_mm": float(np.max(np.abs(e_cop))) if e_cop else np.nan}
                    rows.append(g); groups.append(g)
            if groups:
                ok = [g for g in groups if g["valid"] == g["of"]]
                pool = lambda k: float(np.sqrt(np.mean([g[k] ** 2 for g in groups if np.isfinite(g[k])]))) if any(np.isfinite(g[k]) for g in groups) else np.nan
                summ[f"{cfg}|{regime}|{ref_id}"] = {"pad": pad, "engine": engine, "valid": cov[0], "of": cov[1], "groups_complete": len(ok), "groups": len(groups),
                                                    "cop_rms_pooled_mm": pool("cop_rms_mm"), "moment_rms_pooled_Nmm": pool("moment_rms_Nmm"),
                                                    "indent_rms_pooled_mm": pool("indent_rms_mm"),
                                                    "cop_rms_x_tilt_mm": pool_dir(groups, "x", "cop_rms_mm"), "cop_rms_y_tilt_mm": pool_dir(groups, "y", "cop_rms_mm"),
                                                    "moment_rms_x_tilt_Nmm": pool_dir(groups, "x", "moment_rms_Nmm"), "moment_rms_y_tilt_Nmm": pool_dir(groups, "y", "moment_rms_Nmm"),
                                                    "cop_worst_mm": float(np.nanmax([g["cop_worst_mm"] for g in groups]))}
    with open(D / "study2_master_tilt.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    (D / "study2_master_tilt.json").write_text(json.dumps(summ, indent=1))
    for k, v in summ.items():
        print(f"{k:42s} valid {v['valid']:3d}/{v['of']:3d}  CoP x/y-tilt {v['cop_rms_x_tilt_mm']:.2f}/{v['cop_rms_y_tilt_mm']:.2f}  pooled {v['cop_rms_pooled_mm']:.2f} mm"
              f"  M {v['moment_rms_pooled_Nmm']:.2f} N mm  indent {v['indent_rms_pooled_mm']:.3f}")


def pool_dir(groups, ax, k):
    v = [g[k] for g in groups if g["axis"] == ax and np.isfinite(g[k])]
    return float(np.sqrt(np.mean(np.square(v)))) if v else np.nan


if __name__ == "__main__":
    main()
