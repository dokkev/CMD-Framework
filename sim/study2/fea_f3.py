"""SiT Study 2 Experiment F3: continuum effects of structured surfaces, from FEA solutions (``fea_core``).

For S6 and W under the 16 mm block (2 and 5 N; 0, 1 and 4 deg about x; E0 and 2 E0), splits the contact force into
feature regions and the base:
- S6: a node belongs to bump i if it lies within the bump's base footprint radius (sqrt(R^2 - (R - relief)^2)) of its
  centre; otherwise it is base. W: a node is "crest" if its undeformed height is above -relief/2, else "trough".
- base (trough) share of the vertical load: whether features bottom out (Q4);
- force per loaded feature and how many features carry > 5 % of the load (Q1, Q5);
- coupling (Q2): the vertical displacement of the apexes of S6 bumps outside the block's footprint (not touched), as
  a fraction of the mean apex displacement of loaded bumps;
- contact area (Q3) against the sum of the features' footprint areas under the block;
- rotational utility (Q6) is read from F2 (CoP travel, moment at 4 deg).

    uv run python study2/fea_f3.py out.json
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401
import fea_core as fc  # noqa: E402

MM = 1e-3


def analyse(pad, F, E_rel, tilts=(0.0, 1.0, 4.0)):
    from core.contact_surface import pad as ssot
    from core.contact_surface.surface import bump_centres
    g = ssot(pad).geometry
    out = {}
    press = None
    for th in tilts:
        c = fc.Case(pad, "block16", F, "x", th, E_rel * 2.94e5, 0.45, 0.5, 6, 100, (0.0, 0.0))
        if press is not None:
            press.zc = None; press.x = press.x0.copy()
        meta, rows, press = fc.press_case(c, [th], press)
        r = press.solve(fc.Rigid("box", fc.OBJ["block16"][1], fc.rot("x", th)), F)  # converged state: re-evaluate the contact forces
        X0 = press.x0[press.top] / MM; X = press.x[press.top] / MM; fz = r["f_obj"][:, 2]
        tot = fz.sum()
        if g.profile == "bump":
            cen = np.array(bump_centres(g)); foot = np.sqrt(g.bump_radius_mm ** 2 - (g.bump_radius_mm - g.relief_mm) ** 2)
            d = np.hypot(X0[:, None, 0] - cen[None, :, 0], X0[:, None, 1] - cen[None, :, 1]); owner = np.where(d.min(1) <= foot, d.argmin(1), -1)
            per = np.array([fz[owner == i].sum() for i in range(len(cen))])
            base = fz[owner < 0].sum()
            under = (np.abs(cen[:, 0]) <= 8) & (np.abs(cen[:, 1]) <= 8)
            apex_idx = [int(np.argmin(np.where(owner == i, d[:, i], np.inf))) for i in range(len(cen))]
            uz = (X[apex_idx, 2] - X0[apex_idx, 2])
            loaded = per > 0.05 * tot
            # total indentation = base-surface sink under the block + the features' own compression (apex vs base)
            base_nodes = (owner < 0) & (np.abs(X0[:, 0]) <= 8) & (np.abs(X0[:, 1]) <= 8)
            base_uz = float(np.mean(X[base_nodes, 2] - X0[base_nodes, 2])) if base_nodes.any() else None
            far = ~under
            coupling = float(np.mean(uz[far]) / np.mean(uz[loaded])) if loaded.any() and far.any() else None
            near_far = [i for i in range(len(cen)) if far[i] and np.min(np.hypot(*(cen[under] - cen[i]).T)) <= 7.0]
            out[f"{th:g}"] = {"base_share": float(base / tot), "base_surface_uz_mean_mm": base_uz,
                              "feature_compression_mm": (float(np.mean(uz[loaded])) - base_uz) if (loaded.any() and base_uz is not None) else None, "features_loaded_gt5pct": int(loaded.sum()), "features_under_block": int(under.sum()),
                              "force_per_feature_N": sorted([round(float(v), 3) for v in per[per > 1e-4]], reverse=True),
                              "apex_uz_loaded_mean_mm": float(np.mean(uz[loaded])) if loaded.any() else None,
                              "apex_uz_far_mean_mm": float(np.mean(uz[far])), "apex_uz_neighbour_untouched_mm": [round(float(uz[i]), 4) for i in near_far],
                              "coupling_far_over_loaded": coupling, "contact_area_mm2": rows[0].get("contact_area_mm2"),
                              "footprint_area_under_block_mm2": float(under.sum() * np.pi * foot ** 2), "indentation_mm": rows[0].get("indentation_mm"),
                              "cop_y_mm": rows[0].get("cop_vertical_mm", [None, None])[1], "M_x_Nmm": rows[0].get("M_o_Nmm", [None])[0]}
        else:  # wave: crest vs trough
            relief = 2 * g.amplitude_mm
            crest = X0[:, 2] > -relief / 2
            out[f"{th:g}"] = {"trough_share": float(fz[~crest].sum() / tot), "crest_share": float(fz[crest].sum() / tot),
                              "contact_area_mm2": rows[0].get("contact_area_mm2"), "indentation_mm": rows[0].get("indentation_mm"),
                              "cop_y_mm": rows[0].get("cop_vertical_mm", [None, None])[1], "M_x_Nmm": rows[0].get("M_o_Nmm", [None])[0]}
    return out


def main():
    path = Path(sys.argv[1]); res = json.loads(path.read_text()) if path.exists() else {}
    for pad, E_rel, F in [("bump_s6", e, 5.0) for e in (1.0, 0.5, 2.0, 4.0)] + [("bump_s6", 1.0, 2.0), ("W", 1.0, 5.0), ("W", 4.0, 5.0)]:
        if True:
            if True:
                k = f"{pad}|E{E_rel:g}|F{F:g}"
                if k in res:
                    continue
                res[k] = analyse(pad, F, E_rel); path.write_text(json.dumps(res, indent=1, default=float))
                print(k, {t: {kk: v[kk] for kk in v if kk in ("base_share", "trough_share", "features_loaded_gt5pct", "coupling_far_over_loaded", "indentation_mm")} for t, v in res[k].items()}, flush=True)


if __name__ == "__main__":
    main()
