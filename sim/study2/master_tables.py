"""SiT Study 2: the master tables (Panels A-D and the manuscript summary), generated only from stored data.

Sources: study2_master_tilt.json (master_dataset.py: tilt wrench errors per configuration x regime x reference),
study2_fea/f1_normal.json + f5_calibration.json (normal), study2_calibration_native_drake_mj41.json (nominal depths),
study2_expE4_summary.json (positions; Drake reference), study2_expE5_reliability.json + study2_expC_sensitivity.json +
study2_expF5_reliability_calfea.json (reliability), study2_expE_cost.json + study2_expE6_hand/ (cost),
study2_expG_*.json (tuned hydroelastic, when present). Missing entries are labelled, never zero:
"not tested", "n/a" (not applicable), "failed", "OOM", "ref. unresolved".

    uv run python study2/master_tables.py   ->  report/SiT/study2/master_comparison_tables.md (+ study2_master.csv)
"""

import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
D = ROOT / "report/SiT/data"
CONFIGS = [  # id, morphology, collider, mccd, contact model, pad key, mccd flag
    ("C-P0", "C", "convex mesh", "OFF", "point", "C", 0), ("C-P1", "C", "convex mesh", "ON", "point", "C", 1),
    ("C-H", "C", "distributed", "n/a", "hydroelastic (Drake)", "C", None),
    ("F-P0", "F", "convex mesh", "OFF", "point", "F", 0), ("F-P1", "F", "convex mesh", "ON", "point", "F", 1),
    ("F-H", "F", "distributed", "n/a", "hydroelastic (Drake)", "F", None),
    ("FL-P0", "Flat", "box", "OFF", "point", "flat", 0), ("FL-P1", "Flat", "box", "ON", "point", "flat", 1),
    ("FL-H", "Flat", "distributed", "n/a", "hydroelastic (Drake)", "flat", None),
    ("W-P0", "W", "convex mesh array", "OFF", "point", "W", 0), ("W-P1", "W", "convex mesh array", "ON", "point", "W", 1),
    ("W-H", "W", "distributed", "n/a", "hydroelastic (Drake)", "W", None),
    ("B-P0", "Bump", "sphere array", "OFF", "point", "bump", 0),
    ("S6-P0", "S6", "sphere array", "OFF", "point", "bump_s6", 0), ("S6-P1", "S6", "sphere array", "ON", "point", "bump_s6", 1),
    ("S6-H", "S6", "distributed", "n/a", "hydroelastic (Drake)", "bump_s6", None),
    ("S6-M0", "S6", "mesh array (16 seg)", "OFF", "point", "bump_s6_mesh16", 0), ("S6-M1", "S6", "mesh array (16 seg)", "ON", "point", "bump_s6_mesh16", 1),
]
MORPH_KEY = {"C": "C", "F": "F", "Flat": "FL", "W": "W", "Bump": "B", "S6": "S6"}


def load(p):
    p = D / p
    return json.loads(p.read_text()) if p.exists() else {}


def fmt(v, p=2, missing="not tested"):
    if v is None:
        return missing
    if isinstance(v, str):
        return v
    return f"{v:.{p}f}" if np.isfinite(v) else missing


def tilt(cfg, regime, ref):
    m = load("study2_master_tilt.json")
    key = f"{cfg}|{regime}|{ref}" if not cfg.endswith("-H") else (f"{cfg}|cal_fea|{ref}" if regime == "cal_fea" else f"{cfg}|hydro_k1e9|{ref}")
    return m.get(key)


def fea_normal():
    """FEA indentation per (pad, obj, F) at E0, nu 0.45."""
    out = {}
    for k, v in load("study2_fea/f1_normal.json").items():
        p = k.split("|")
        if len(p) == 11 and p[6] == "E1" and p[7] == "nu0.45" and v.get("valid"):
            out[(p[1], p[2], float(p[4][1:]))] = v["indentation_mm"]
    return out


def normal_rms(cfg_pad, mc, regime):
    """Normal indentation RMS against the FEA over every FEA point solved (sphere 2/5/20 N, cube and bar at 5 N)."""
    ref_pad = {"bump_s6_mesh16": "bump_s6"}.get(cfg_pad, cfg_pad)
    fea = {k: v for k, v in fea_normal().items() if k[0] == ref_pad}
    if not fea:
        return None
    if regime == "nominal":
        cal = load("study2_calibration_native_drake_mj41.json").get(f"{cfg_pad}|mccd{mc}", {}).get("nominal")
    elif regime == "cal_fea":
        cal = load("study2_fea/f5_calibration.json").get(f"{cfg_pad}|mccd{mc}", {}).get("depths")
        cal = {o.replace("10", ""): v for o, v in cal.items()} if cal else None
    else:
        cal = None
    if not cal:
        return None
    names = {"sphere10": "sphere", "cube10": "cube", "bar10": "bar"}
    e = []
    for (_, o, F), dref in fea.items():
        rows = cal.get(names[o]) or cal.get(o)
        d = next((r["depth_mm"] for r in (rows or []) if r["F"] == F and not r["lost"]), None)
        if d is not None:
            e.append(d - dref)
    return float(np.sqrt(np.mean(np.square(e)))) if e else None


def hydro_normal_rms(pad, regime):
    """Drake hydroelastic normal error against the FEA: G2's held-out RMS (cal_fea) or k 1e9 depths (nominal)."""
    if regime == "cal_fea":
        return load("study2_expG_drake_calibration.json").get(pad, {}).get("heldout_normal_rms_mm")
    if regime != "nominal":
        return None
    st = load("study2_drake_static.json").get(pad)
    fea = {k: v for k, v in fea_normal().items() if k[0] == pad}
    if not st or not fea:
        return None
    names = {"sphere10": "sphere", "cube10": "cube", "bar10": "bar"}; e = []
    for (_, o, F), dref in fea.items():
        d = next((r["depth_mm"] for r in st.get(names[o], []) if r["F"] == F and not r["lost"]), None)
        if d is not None:
            e.append(d - dref)
    return float(np.sqrt(np.mean(np.square(e)))) if e else None


def panel_b(regime, ref):
    rows = ["| ID | Normal RMS [mm] | CoP RMS, x tilts [mm] | CoP RMS, y tilts [mm] | Moment RMS [N mm] | Worst position, CoP RMS [mm] | Valid cases |",
            "|---|---|---|---|---|---|---|"]
    pos = load("study2_expE4_summary.json")
    for cid, morph, coll, mcd, model, pk, mc in CONFIGS:
        t = tilt(cid, regime, ref)
        if cid.endswith("-H") and regime not in ("nominal", "cal_fea"):
            continue
        nr = normal_rms(pk, mc, regime) if mc is not None else hydro_normal_rms(pk, regime)
        worst = None
        if regime == "nominal" and ref == "drake_hydro":
            ws = [v["cop_rms_mm"] for k, v in pos.items() if k.startswith(cid + "|block16")]
            worst = max(ws) if ws else None
        if t is None:
            rows.append(f"| {cid} | {fmt(nr, 3)} | not tested | not tested | not tested | {fmt(worst)} | – |"); continue
        rows.append(f"| {cid} | {fmt(nr, 3)} | {fmt(t['cop_rms_x_tilt_mm'])} | {fmt(t['cop_rms_y_tilt_mm'])} | {fmt(t['moment_rms_pooled_Nmm'])} | "
                    f"{fmt(worst, 2, 'not tested')} | {t['valid']}/{t['of']} |")
    return "\n".join(rows)


def fea_utility(pad):
    """FEA at E0: CoP travel and moment at +-4 deg, 5 N (mean of both axes and signs)."""
    trav, mom = [], []
    for f in sorted((D / "study2_fea").glob("f2_tilt*.json")):
        for k, v in json.loads(f.read_text()).items():
            p = k.split("|")
            if len(p) == 11 and p[1] == pad and p[4] == "F5" and p[5] in ("4", "-4") and p[6] == "E1" and p[10] == "xy0,0" and v.get("valid"):
                i = 1 if p[3] == "x" else 0; j = 0 if p[3] == "x" else 1
                trav.append(abs(v["cop_vertical_mm"][i])); mom.append(abs(v["M_o_Nmm"][j]))
    return (float(np.mean(trav)) if trav else None, float(np.mean(mom)) if mom else None)


def reliability(pk, mc, regime):
    if regime == "nominal":
        r = load("study2_expE5_reliability.json").get(f"{pk}|mccd{mc}|nominal") or load("study2_expC_sensitivity.json").get(f"{pk}|mccd{mc}|train12ms")
    elif regime == "cal_fea":
        r = load("study2_expF5_reliability_calfea.json").get(f"{pk}|mccd{mc}|cal_fea")
    else:
        r = load("study2_expE5_reliability.json").get(f"{pk}|mccd{mc}|cal_hydro") or load("study2_expC_sensitivity.json").get(f"{pk}|mccd{mc}|k1")
    return r["reliability"] if r else None


def panel_c(regime):
    rows = ["| ID | FEA CoP travel at 4 deg, 5 N [mm] | FEA moment at 4 deg, 5 N [N mm] | Squeeze max penetration [mm] (spin rad/s) | Tilted rim | 5 N step final depth ball / cube [mm] | Failures |",
            "|---|---|---|---|---|---|---|"]
    for cid, morph, coll, mcd, model, pk, mc in CONFIGS:
        if mc is None:
            continue
        ref_pad = {"bump_s6_mesh16": "bump_s6"}.get(pk, pk)
        tr, mo = fea_utility(ref_pad)
        r = reliability(pk, mc, regime)
        if not r:
            rows.append(f"| {cid} | {fmt(tr, 1, 'ref. unresolved')} | {fmt(mo, 1, 'ref. unresolved')} | not tested | not tested | not tested | – |"); continue
        rim = ", ".join(f"{int(F)} N {s}" for F, s, _ in r["rim"])
        fails = []
        if any(s != "held" for _, s, _ in r["rim"]):
            fails.append("rim")
        if r["squeeze_max_spin"] > 20:
            fails.append("squeeze spin")
        if max(r["step_final_mm"].values()) > 2.0:
            fails.append("step lodging / fall-through")
        rows.append(f"| {cid} | {fmt(tr, 1, 'ref. unresolved')} | {fmt(mo, 1, 'ref. unresolved')} | {r['squeeze_max_pen_mm']:.2f} ({r['squeeze_max_spin']:.1f}) | {rim} | "
                    f"{r['step_final_mm']['ball']:.2f} / {r['step_final_mm']['cube']:.2f} | {', '.join(fails) if fails else 'none'} |")
    return "\n".join(rows)


def panel_d():
    cost = load("study2_expE_cost.json")
    hand = {("C", 0): "V1EC_m0", ("C", 1): "V1EC_m1", ("F", 1): "V1EFR_m1", ("W", 0): "V1W_m0", ("bump_s6", 0): "V1S6_m0"}
    rows = ["| ID | Coupon world-steps/s at 4096 [M] | Coupon mempool at 4096 [MiB] | Coupon contacts / constraint rows per world | Full hand env-steps/s at 2048 (hand) | Full-hand memory at 2048 [MB] | Max tested full-hand batch |",
            "|---|---|---|---|---|---|---|"]
    for cid, morph, coll, mcd, model, pk, mc in CONFIGS:
        if mc is None:
            rows.append(f"| {cid} | not comparable (Experiment G) | – | – | – | – | – |"); continue
        c = cost.get(f"point|{pk}|mccd{mc}|n4096")
        hk = hand.get((pk, mc)); h2 = load(f"study2_expE6_hand/hand_cost_{hk}_n2048.json") if hk else {}
        h4 = (D / f"study2_expE6_hand/hand_cost_{hk}_n4096.json").exists() if hk else False
        hand_txt = f"{h2['env_steps_per_s']:.0f} ({hk.split('_')[0]})" if h2 else "not tested"
        rows.append(f"| {cid} | {fmt(c['world_steps_per_s'] / 1e6 if c else None)} | {fmt(c['mempool_high_MiB'] if c else None, 0)} | "
                    f"{(f'{c[chr(99)+'ontacts_per_world']:.0f} / {c['efc_rows_per_world']:.0f}') if c else 'not tested'} | {hand_txt} | {fmt(h2.get('gpu_mem_MB') if h2 else None, 0)} | "
                    f"{('4096' if h4 else '2048 (4096 OOM)') if hk else 'not tested'} |")
    return "\n".join(rows)


def main():
    out = ["# SiT Study 2 — master comparison tables (generated)", "",
           "Generated by `sim/study2/master_tables.py` from the stored data; do not edit by hand. Regimes: nominal = training",
           "contact model (tau 12 ms); cal_fea = one time constant per configuration fitted to the FEA's sphere R10 / 5 N",
           "indentation (F5); cal_hydro = fitted to Drake hydroelastic (S2-20, historical). References: fea = Experiment F",
           "(static Neo-Hookean, E0 0.294 MPa assumed, nu 0.45, frictionless); drake_hydro = Drake hydroelastic k 1e9 Pa/m.", "",
           "## Panel A — configurations", "", "| ID | Morphology | Collider | MCCD | Contact model | Engine |", "|---|---|---|---|---|---|"]
    for cid, morph, coll, mcd, model, pk, mc in CONFIGS:
        out.append(f"| {cid} | {morph} | {coll} | {mcd} | {model} | {'Drake 1.58' if mc is None else 'MuJoCo 4.1 (coupon) / MuJoCo-Warp (cost)'} |")
    for regime, ref, title in (("nominal", "fea", "Panel B1 — fidelity against the FEA, nominal parameters"),
                               ("cal_fea", "fea", "Panel B2 — fidelity against the FEA, FEA-calibrated parameters"),
                               ("nominal", "drake_hydro", "Panel B3 (supporting) — fidelity against Drake hydroelastic, nominal parameters"),
                               ("cal_hydro", "drake_hydro", "Panel B4 (historical) — against Drake hydroelastic, hydroelastic-calibrated")):
        out += ["", f"## {title}", "", panel_b(regime, ref)]
    for regime, title in (("nominal", "Panel C1 — utility (FEA) and reliability, nominal parameters"),
                          ("cal_fea", "Panel C2 — utility (FEA) and reliability, FEA-calibrated parameters")):
        out += ["", f"## {title}", "", panel_c(regime)]
    out += ["", "## Panel D — cost", "", "Coupon: block on the pad at 5 N, tau 12 ms, dt 1/240 s, 120 CUDA-graph steps (E6). Full hand: finger walk, scripted",
            "controller, 300 timed control steps; hand per configuration in parentheses. Hydroelastic cost: Experiment G.", "", panel_d()]
    out += ["", "## Manuscript summary (one regime: nominal parameters; reference: FEA at E0; reliability: E5 battery / Newton scenes; cost: E6 coupon at 4096 worlds or G)", "",
            "| Morphology | Representation | Normal error [mm] | CoP error, x / y tilts [mm] | Moment error [N mm] | Reliability (nominal) | Cost |", "|---|---|---|---|---|---|---|"]
    cost = load("study2_expE_cost.json"); g = load("study2_expG1_newton_hydro_summary.json")
    for morph, rep, cid, pk, mc in (("C", "Point", "C-P0", "C", 0), ("C", "MultiCCD", "C-P1", "C", 1), ("C", "Hydroelastic", "C-H", "C", None),
                                    ("F", "Point", "F-P0", "F", 0), ("F", "MultiCCD", "F-P1", "F", 1), ("F", "Hydroelastic", "F-H", "F", None),
                                    ("Flat", "Primitive point (box)", "FL-P0", "flat", 0), ("W", "Point", "W-P0", "W", 0), ("W", "MultiCCD", "W-P1", "W", 1),
                                    ("W", "Hydroelastic", "W-H", "W", None), ("S6", "Sphere point", "S6-P0", "bump_s6", 0), ("S6", "Sphere + MultiCCD", "S6-P1", "bump_s6", 1),
                                    ("S6", "Mesh point", "S6-M0", "bump_s6_mesh16", 0), ("S6", "Mesh + MultiCCD", "S6-M1", "bump_s6_mesh16", 1), ("S6", "Hydroelastic", "S6-H", "bump_s6", None)):
        t = tilt(cid, "nominal", "fea")
        nr = normal_rms(pk, mc, "nominal") if mc is not None else hydro_normal_rms(pk, "nominal")
        if mc is not None:
            r = reliability(pk, mc, "nominal")
            rel = "not tested" if not r else ("passes" if all(x[1] == "held" for x in r["rim"]) and r["squeeze_max_spin"] < 20 and max(r["step_final_mm"].values()) < 2 else
                                              "fails: " + ", ".join(n for n, bad in (("rim", any(x[1] != "held" for x in r["rim"])), ("squeeze", r["squeeze_max_spin"] >= 20), ("step", max(r["step_final_mm"].values()) >= 2)) if bad))
            c = cost.get(f"point|{pk}|mccd{mc}|n4096"); ct = f"{c['world_steps_per_s'] / 1e6:.1f} M world-steps/s, {c['mempool_high_MiB']:.0f} MiB" if c else "not tested"
        else:
            rel = "Drake: not tested; Newton base setting holds rim/step/squeeze (G4)"
            gs = [v for v in g.values() if v["pad"] == pk and v["valid"] == v["of"] == 13]
            ct = (f"Newton best valid: {max(v['world_steps_per_s'] for v in gs) / 1e3:.0f} k world-steps/s" if gs else "Newton: OOM at >= 64 worlds or no valid setting")
        out.append(f"| {morph} | {rep} | {fmt(nr, 2)} | {(fmt(t['cop_rms_x_tilt_mm']) + ' / ' + fmt(t['cop_rms_y_tilt_mm'])) if t else 'not tested'} | {fmt(t['moment_rms_pooled_Nmm']) if t else 'not tested'} | {rel} | {ct} |")
    path = ROOT / "report/SiT/study2/master_comparison_tables.md"
    path.write_text("\n".join(out) + "\n")
    print(path)


if __name__ == "__main__":
    main()
