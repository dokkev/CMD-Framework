"""Stay in Touch P0.2, calibration and generalization: one stiffness scale per representation is fitted on one case
(sphere R10 at 5 N, matching the smooth hydroelastic pad's depth), then frozen and evaluated on the other loads and
on the cylinder and the flat block. Reference: the smooth pad with hydroelastic contact (1e9 Pa/m), a Winkler-type
area-dependent model; it is a consistent comparison, not physical ground truth (no FEM or measurement for these
pads yet). Run with Newton 1.9."""
import json, sys
import numpy as np
sys.path.insert(0, "/home/dk/workspace/cmd_framework/sim/newton19")
import texture as t
MM = 1e-3; LOADS = (1.0, 2.0, 5.0, 10.0, 20.0)
ref = json.load(open("/home/dk/workspace/cmd_framework/sim/newton19/texture.json"))
def depths(r): return [p["depth_mm"] if p else np.nan for p in r["points"]] + [np.nan] * (len(LOADS) - len(r["points"]))
REF = {o: depths(ref[f"indent_smooth_{o}_hydro"]) for o in ("sphere", "cylinder", "flat")}
out = {"reference": REF, "fits": {}}
for name, tex in (("smooth", None), ("h0.4_p8", (0.4 * MM, 8 * MM)), ("h0.4_p4", (0.4 * MM, 4 * MM)), ("h0.2_p4", (0.2 * MM, 4 * MM))):
    ke = t.KE0
    for it in range(4):  # fixed-point on the calibration case: depth ~ 1/ke
        pt = t.indent(tex, "sphere", "point", (5.0,), ke=ke)["points"][0]
        if pt is None: break  # the object was lost at this stiffness
        ke *= pt["depth_mm"] / REF["sphere"][2]
    if pt is None:
        out["fits"][name] = {"lost_during_calibration": True, "ke_N_per_m": ke}; print(name, "lost during calibration", flush=True); continue
    res = {"ke_N_per_m": ke, "scale": ke / t.KE0}
    for o in ("sphere", "cylinder", "flat"):
        dd = depths(t.indent(tex, o, "point", LOADS, ke=ke)); err = np.array(dd) - np.array(REF[o])
        res[o] = {"depth_mm": dd, "error_mm": err.tolist(), "rms_error_mm": float(np.sqrt(np.nanmean(err ** 2))), "rel_rms": float(np.sqrt(np.nanmean((err / np.array(REF[o])) ** 2)))}
        print(name, o, "depth", np.round(dd, 3), "ref", np.round(REF[o], 3), f"rms {res[o]['rms_error_mm']:.3f} mm rel {res[o]['rel_rms']:.2f}", flush=True)
    print(name, "ke", round(ke, 1), "scale", round(ke / t.KE0, 3), flush=True)
    out["fits"][name] = res
json.dump(out, open(sys.argv[1], "w"), indent=1)
