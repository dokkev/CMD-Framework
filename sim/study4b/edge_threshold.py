"""SiT Study 4B step 3 (diagnosis): minimal reproduction of the edge pass-through found by the adversary.
A 10 mm cube held edge-down (45 deg about x; slides fixture: x, y, z free, rotation held; lateral 300 N/m to start) is
pressed with a ramped force F (0.25 s ramp, 0.75 s hold) on each pad; MuJoCo 4.1, training contact model at tau.
Per (pad, tau, F): the deepest sink of the edge below the pad top and whether the cube passed the pad (sink > pad
thickness + 1 mm). The pass-through load is the smallest F that passes.

    uv run python study4b/edge_threshold.py out.json
"""
import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1])); sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study2"))
MM = 1e-3
FORCES = (1, 2, 3, 5, 7, 10, 15, 20)


def case(args):
    p, tau, F, angle, obj = args
    import mujoco
    import scenes  # noqa: F401
    from core.contact_surface import pad
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    size = {"cube10": (5 * MM,) * 3, "plate": (8 * MM, 8 * MM, 1 * MM)}[obj]
    o = ObjectSpec("box", size, tilt_deg=angle)
    low = abs(size[1] * np.sin(np.radians(angle))) + abs(size[2] * np.cos(np.radians(angle)))
    sc = CouponScene(pad=pad(p), obj=o, fixture="slides", obj_z=low + 0.3 * MM, physics=dataclasses.replace(TRAINING, timeconst_s=tau))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m); b = m.body("obj").id
    jx, jy, jz = (m.joint(n) for n in "xyz"); z0 = float(m.body("obj").pos[2])
    sink = 0.0
    for k in range(240):
        q = np.array([d.qpos[jx.qposadr[0]], d.qpos[jy.qposadr[0]]]); v = np.array([d.qvel[jx.dofadr[0]], d.qvel[jy.dofadr[0]]])
        f = -300 * q - 3 * v
        d.xfrc_applied[b, :3] = (f[0], f[1], -F * min(1.0, (k + 1) / 60))
        mujoco.mj_step(m, d)
        z = z0 + d.qpos[jz.qposadr[0]]
        sink = max(sink, (low - z) / MM)
    T = pad(p).geometry.thickness_mm
    return (p, tau, F, angle, obj), {"max_sink_mm": float(sink), "passed": bool(sink > T + 1.0) or not np.isfinite(sink)}


def main():
    jobs = [(p, tau, F, ang, "cube10") for p in ("flat", "F", "C", "W", "bump_s6") for tau in (0.012,) for F in FORCES for ang in (45.0, 0.0)]
    out = {}
    with Pool(3) as pool:
        for k, r in pool.imap_unordered(case, jobs):
            out["|".join(map(str, k))] = r
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
    for p in ("flat", "F", "C", "W", "bump_s6"):
        for ang in (0.0, 45.0):
            row = [out[f"{p}|0.012|{F}|{ang}|cube10"] for F in FORCES]
            thr = next((F for F, r in zip(FORCES, row) if r["passed"]), None)
            print(f"{p:8s} angle {ang:4.0f}: pass-through load {thr} N; sink [mm] " + " ".join(f"{r['max_sink_mm']:.1f}" for r in row))


if __name__ == "__main__":
    main()
