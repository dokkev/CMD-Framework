"""SiT Study 3: arrangement x position — CoP RMS of MuJoCo (training stiffness) against Drake hydroelastic of the same
arrangement at the same block position (16 mm block, 2 and 5 N, both axes, +-0.25..4 deg); S6 from Study 2 E4.
Descriptors per position: bumps under the block, bumps whose centre lies within 0.75 mm of a block edge line (edge
coincidence), and the largest unsupported gap under the block (distance from a block-face point to its nearest bump).
Writes report/SiT/data/study3/summary.json and prints a table.
"""
import json
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[2] / "report/SiT/data"
TILTS = (-4.0, -2.0, -1.0, -0.5, -0.25, 0.0, 0.25, 0.5, 1.0, 2.0, 4.0)


def descriptors(pad, xy):
    from core.contact_surface import pad as ssot
    from core.contact_surface.surface import bump_centres
    c = np.array(bump_centres(ssot(pad).geometry)); x0, y0 = xy
    under = (np.abs(c[:, 0] - x0) <= 8) & (np.abs(c[:, 1] - y0) <= 8)
    edge = (np.minimum(np.abs(np.abs(c[:, 0] - x0) - 8), np.abs(np.abs(c[:, 1] - y0) - 8)) <= 0.75) & (np.abs(c[:, 0] - x0) <= 8.75) & (np.abs(c[:, 1] - y0) <= 8.75)
    g = np.stack(np.meshgrid(np.linspace(x0 - 8, x0 + 8, 33), np.linspace(y0 - 8, y0 + 8, 33)), -1).reshape(-1, 2)
    g = g[(np.abs(g[:, 1]) <= 9.5)]
    gap = float(np.max(np.min(np.hypot(g[:, None, 0] - c[None, :, 0], g[:, None, 1] - c[None, :, 1]), 1)))
    return int(under.sum()), int(edge.sum()), gap


def main():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1])); import scenes  # noqa: F401
    out = {}
    files = {("bump_s6", xy): D / f"study2_expE4/tilt_block16_xy{xy}.json" for xy in ("0,0", "0,2", "11,1.5", "3,0", "1.5,1")}
    for p in ("s3_grid", "s3_rotated", "s3_jitter", "s3_halton", "s3_edge"):
        for xy in ("0,0", "0,2", "11,1.5"):
            files[(p, xy)] = D / f"study3/tilt_block16_xy{xy}.json"
    for (p, xy), f in files.items():
        if not f.exists():
            continue
        d = json.loads(f.read_text()); e = []; n = 0
        for ax in ("x", "y"):
            i = 1 if ax == "x" else 0
            for F in (2.0, 5.0):
                for th in TILTS:
                    m = d.get(f"mujoco|{p}|0|{ax}|{F}|{th}"); r = d.get(f"drake|{p}|None|{ax}|{F}|{th}")
                    if not (m and r):
                        continue
                    n += 1
                    if abs(m["Fz_over_F"] - 1) < 0.05:
                        e.append(m["cop_vertical_mm"][i] - r["cop_vertical_mm"][i])
        u, ec, gap = descriptors(p, tuple(float(v) for v in xy.split(",")))
        out[f"{p}|{xy}"] = {"cop_rms_mm": float(np.sqrt(np.mean(np.square(e)))) if e else None, "valid": len(e), "of": n, "under": u, "edge_coincident": ec, "max_gap_mm": gap}
    (D / "study3/summary.json").write_text(json.dumps(out, indent=1))
    print("| Arrangement | Position | CoP RMS vs Drake [mm] (valid) | Bumps under block | Edge-coincident bumps | Largest unsupported gap [mm] |")
    print("|---|---|---|---|---|---|")
    for k, v in sorted(out.items()):
        p, xy = k.split("|")
        print(f"| {p} | ({xy}) | {v['cop_rms_mm']:.2f} ({v['valid']}/{v['of']}) | {v['under']} | {v['edge_coincident']} | {v['max_gap_mm']:.1f} |")


if __name__ == "__main__":
    main()
