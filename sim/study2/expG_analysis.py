"""SiT Study 2 Experiment G: tuned hydroelastic against the FEA (E0) and its cost; S6 point contact as the comparison.
Reads study2_expG1_newton_hydro.json (Newton, GPU), study2_expG_drake_* (Drake calibrated to the FEA), the FEA (F2), and
E/F rows from study2_master_tilt.json. Tilt CoP RMS over the conditions both have (5 N; G1's 13 tilts).
Writes study2_expG_summary.json and prints a table.
"""

import json
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[2] / "report/SiT/data"


def fea(pad, F=5.0):
    out = {}
    for f in sorted((D / "study2_fea").glob("f2_tilt*.json")):
        for k, v in json.loads(f.read_text()).items():
            p = k.split("|")
            if len(p) == 11 and p[1] == pad and p[6] == "E1" and p[10] == "xy0,0" and float(p[4][1:]) == F and v.get("valid"):
                out[(p[3], float(p[5]))] = v
    return out


def main():
    import sys
    src = sys.argv[1] if len(sys.argv) > 1 else "study2_expG1_newton_hydro.json"
    g1 = json.loads((D / src).read_text()); out = {}
    for k, r in g1.items():
        if k.startswith("_"):
            continue
        ref = fea(r["pad"]); e = []; n = 0
        for tk, v in r["tilts"].items():
            ax, th = tk.split("|"); th = float(th)
            if (ax, th) not in ref:
                continue
            n += 1
            i = 1 if ax == "x" else 0
            # valid: carries the load and its CoP lies under the block (|CoP| <= 8 mm); a CoP outside the block is a
            # corrupted contact set (seen with reduced contact buffers), counted as failed, never scored
            if not v.get("valid") or abs(v["F_N"][2] / 5.0 - 1) > 0.05 or abs(v["cop_vertical_mm"][i]) > 8.0:
                continue
            e.append(v["cop_vertical_mm"][i] - ref[(ax, th)]["cop_vertical_mm"][i])
        out[k] = {"pad": r["pad"], "worlds": r["worlds"], "sdf_res": r["sdf_res"], "band_mm": r["band_mm"], "reduce": r["reduce"], "substeps": r["substeps"],
                  "kh": r["kh_Pa_per_m"], "hydro_config": r.get("hydro_config", {}), "sim_s_per_wall_s": r["sim_s_per_wall_s"], "cop_rms_vs_fea_mm": float(np.sqrt(np.mean(np.square(e)))) if e else None, "valid": len(e), "of": n,
                  "world_steps_per_s": r["world_steps_per_s"], "mempool_MiB": r["mempool_high_MiB"], "contacts_per_world": r["contacts_per_world"]}
    (D / src.replace(".json", "_summary.json")).write_text(json.dumps(out, indent=1))
    print("| Pad | Worlds | SDF res | band [mm] | reduce | extra | substeps | kh | CoP RMS vs FEA, 5 N [mm] (valid) | world-steps/s | mempool [MiB] | contacts/world |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for k, v in sorted(out.items(), key=lambda kv: (kv[1]["pad"], kv[1]["worlds"], -kv[1]["sdf_res"])):
        c = "n/a" if v["cop_rms_vs_fea_mm"] is None else f"{v['cop_rms_vs_fea_mm']:.2f}"
        print(f"| {v['pad']} | {v['worlds']} | {v['sdf_res']} | {v['band_mm']:g} | {int(v['reduce'])} | {','.join(v['hydro_config']) or '-'} | {v['substeps']} | {v['kh']:.0e} | {c} ({v['valid']}/{v['of']}) | {v['world_steps_per_s']:.0f} | {v['mempool_MiB']:.0f} | {v['contacts_per_world']:.0f} |")


if __name__ == "__main__":
    main()
