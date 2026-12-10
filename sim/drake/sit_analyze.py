"""Stay in Touch, Phase II analysis: the penetration classes of report/SiT/penetration_spec.md (v1) on the gap-traverse
runs (contact_gap_traverse.py), from the cylinder's recorded centre and the scene's analytic geometry.

Per run: the deepest overlap with a pad (the cylinder centre's distance to the pad's solid, rounded edge included,
below the radius), with the rigid floor, and the class of the run's worst step (C1 <= eps_pad, C3 excessive, C4 rigid
intrusion: deeper than the pad or into the floor beyond eps_rigid, C5 tunneling: the centre inside a solid); trapped
(the carriage lags its target by more than 5 mm at the end) is reported apart: it is not a penetration.

    uv run python sit_analyze.py logs/sit_stage1.json [--eps_pad 1.0 --eps_rigid 0.2]
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from contact_gap_traverse import PAD_L, PAD_T


def dist_rounded_rect(px, pz, x0, x1, z0, z1, r=0.0, corner=None):
    """Distance from (px, pz) to a solid rectangle [x0, x1] x [z0, z1] (0 inside, then the negative depth to its
    boundary), with the top corner at x = corner (x0 or x1) rounded by r."""
    if r > 0 and corner is not None:
        cx = corner - r if corner == x1 else corner + r
        cz = z1 - r
        in_quad = (px > cx) if corner == x1 else (px < cx)
        if in_quad and pz > cz:
            return math.hypot(px - cx, pz - cz) - r
    dx = max(x0 - px, 0.0, px - x1)
    dz = max(z0 - pz, 0.0, pz - z1)
    if dx == 0 and dz == 0:
        return -min(px - x0, x1 - px, pz - z0, z1 - pz)
    return math.hypot(dx, dz)


def overlaps(r: dict):
    G, rho, er, fl = r["gap"], r["rho"], r["edge_r"], r["floor"]
    a = np.array(r["series"])
    x, z = a[:, 1], a[:, 2]
    pads = [(-G / 2 - PAD_L, -G / 2, -G / 2), (G / 2, G / 2 + PAD_L, G / 2)]
    d_pad = np.zeros(len(a))
    d_floor = np.zeros(len(a))
    inside = np.zeros(len(a), bool)
    for i in range(len(a)):
        for x0, x1, c in pads:
            dd = dist_rounded_rect(x[i], z[i], x0, x1, -PAD_T, 0.0, er, c)
            d_pad[i] = max(d_pad[i], rho - dd)
            inside[i] |= dd <= 0
        df = dist_rounded_rect(x[i], z[i], -G / 2 - PAD_L, G / 2 + PAD_L, -fl - 2.0, -fl)
        d_floor[i] = max(d_floor[i], rho - df)
        inside[i] |= df <= 0
    return a[:, 0], np.maximum(d_pad, 0), np.maximum(d_floor, 0), inside


def classify(r, eps_pad, eps_rigid):
    t, dp, dfl, inside = overlaps(r)
    cls = np.full(len(t), 0)
    cls[dp > 0] = 1
    cls[dp > eps_pad] = 3
    cls[(dp > PAD_T) | (dfl > eps_rigid)] = 4
    cls[inside | (dp > r["rho"])] = 5
    return t, dp, dfl, cls


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+", type=Path)
    ap.add_argument("--eps_pad", type=float, default=1.0)
    ap.add_argument("--eps_rigid", type=float, default=0.2)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    rows = [r for p in args.logs for r in json.loads(p.read_text())]
    out = []
    for r in sorted(rows, key=lambda r: (r["model"], r.get("shape", "cyl"), r.get("edge_r", 0), r["mode"], r["gap"],
                                         r["dt"], r.get("rho", 10))):
        if "series" not in r or "error" in r:
            out.append({k: r.get(k) for k in ("model", "shape", "edge_r", "mode", "gap", "rho", "dt")} | {"error": True})
            continue
        t, dp, dfl, cls = classify(r, args.eps_pad, args.eps_rigid)
        bad = cls >= 3
        dt_s = float(np.median(np.diff(t)))
        rec = {k: r.get(k) for k in ("model", "shape", "edge_r", "mode", "gap", "rho", "dt", "mu", "load", "speed")}
        rec.update({"pad_max_mm": float(dp.max()), "floor_max_mm": float(dfl.max()), "worst_class": int(cls.max()),
                    "unacceptable_s": float(bad.sum() * dt_s), "trapped": r.get("trapped"),
                    "pull_peak_n": r.get("pull_peak_n"), "fmax_over_load": r.get("fmax_over_load"), "sec": r.get("sec")})
        out.append(rec)
        print(f"{rec['model']:5s} {rec['shape']:5s} r_e {rec['edge_r']:3.1f} {rec['mode']:5s} G {rec['gap']:4.0f} "
              f"rho {rec['rho']:4.0f} dt {rec['dt']:.0e} | pad {rec['pad_max_mm']:5.2f} floor {rec['floor_max_mm']:5.2f} mm"
              f" | worst C{rec['worst_class']} for {1e3 * rec['unacceptable_s']:5.0f} ms"
              f" | {'TRAPPED' if rec['trapped'] else ''}")
    if args.out:
        args.out.write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
