"""SiT Study 4B step 3, U1: the tilted rim's pass-through vs its distance from the pad's edge and the contact stiffness.
Hypothesis (from the contact trace: the normal flips from the pad top (0, 0, -1) to (0, -0.91, -0.41) at ~3 mm
penetration): near the edge, deep penetration makes the pad's side face the shortest way out, and the object is
expelled sideways. Prediction: holds farther from the edge, fails nearer; holds at stiffer tau.
"""
import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study2")); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
MM = 1e-3


def case(args):
    p, dist, tc = args
    import scenes  # noqa: F401
    import tilt_transient as tt
    from core.contact_surface import pad
    from scenes.coupon import CouponScene
    from scenes.physics import TRAINING
    phys = dataclasses.replace(TRAINING, timeconst_s=tc); low = tt.lowest_rim(tt.CYL.tilt_deg); g = pad(p).geometry
    y_off = (g.width_mm / 2 - dist) * MM - low[1]; z0 = -low[2] + 0.5 * MM
    r = tt.Rig(CouponScene(pad=pad(p), obj=tt.CYL, fixture="slides", obj_xy=(0.0, y_off), obj_z=z0, physics=phys))
    zmin = 0.0
    for _ in range(120):
        r.step(5.0); zmin = min(zmin, (r.z() - z0) / MM)
    sink = -(r.z() - z0) / MM
    return (p, dist, tc), {"held": bool(np.isfinite(sink) and sink < 10), "sink_mm": float(sink), "max_sink_mm": float(-zmin)}


def main():
    pads = tuple(sys.argv[2].split(",")) if len(sys.argv) > 2 else ("flat", "bump_s6", "F", "C")
    jobs = [(p, d, tc) for p in pads for d in (2.0, 4.0, 6.0, 8.0) for tc in (0.012, 0.017, 0.024)]
    out = {}
    with Pool(4) as pool:
        for k, r in pool.imap_unordered(case, jobs):
            out["|".join(map(str, k))] = r
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
    for p in pads:
        for tc in (0.012, 0.017, 0.024):
            print(f"{p:8s} tau {tc*1e3:4.0f} ms: " + "  ".join(f"{d:.0f} mm {'held ' + format(out[f'{p}|{d}|{tc}']['sink_mm'], '.1f') if out[f'{p}|{d}|{tc}']['held'] else 'FELL'}" for d in (2.0, 4.0, 6.0, 8.0)))


if __name__ == "__main__":
    main()
