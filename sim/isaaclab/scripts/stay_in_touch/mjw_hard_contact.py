# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: what happens in MuJoCo-Warp when the contact's relaxation is removed? The press, approach and
traverse scenes of ``mjw_object_sweep.py`` (cylinder and cube face-down on the domed and flat pads) with the contact
pushed towards rigid: dmin = dmax -> 0.9999 (MuJoCo's ceiling), the time constant down to and below the 2 dt
floor (refsafe disabled), damping ratio below 1. Per case: finite or not, steady depth and its oscillation, peak
depth, the largest speed after settling (a blow-up or chatter shows here), rebound speed after the approach, solver
iterations (100 = not converged).

    uv run python scripts/stay_in_touch/mjw_hard_contact.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp

sys.path.insert(0, str(Path(__file__).parent))
import mjw_object_sweep as S  # noqa: E402

CASES = {  # name: (tc, zeta, dmin, dmax, refsafe)
    "training": (0.012, 1.0, 0.95, 0.99, True),
    "d0.999": (0.012, 1.0, 0.999, 0.999, True),
    "d0.9999": (0.012, 1.0, 0.9999, 0.9999, True),
    "tc2dt": (2 / 240, 1.0, 0.95, 0.99, True),
    "tc2dt_d0.9999": (2 / 240, 1.0, 0.9999, 0.9999, True),
    "tc2dt_d0.9999_z0.5": (2 / 240, 0.5, 0.9999, 0.9999, True),
    "tc1dt_norefsafe": (1 / 240, 1.0, 0.95, 0.99, False),
    "tc0.5dt_norefsafe_d0.9999": (0.5 / 240, 1.0, 0.9999, 0.9999, False),
}


def patch(xml, refsafe):
    return xml if refsafe else xml.replace('ls_iterations="50"/>', 'ls_iterations="50"><flag refsafe="disable"/></option>')


def scene(kind, obj, prof, p, refsafe, force):
    if kind == "traverse":
        return None
    probe = mujoco.MjModel.from_xml_string(S.mjcf(obj, prof, p, z0=0.1))
    pd_ = mujoco.MjData(probe)
    mujoco.mj_forward(probe, pd_)
    gap = mujoco.mj_geomDistance(probe, pd_, probe.geom("pad").id, probe.geom("obj").id, 0.2, np.zeros(6))
    z = 0.1 - gap + (0.0005 if kind == "approach" else -5e-5)
    return mujoco.MjModel.from_xml_string(patch(S.mjcf(obj, prof, p, z0=z, drive=force if kind == "approach" else None),
                                                refsafe))


def run(kind, obj, prof, case, force=30.0, v0=0.3, t_end=0.7):
    tc, zeta, dmin, dmax, refsafe = CASES[case]
    p = {**S.BASE, "tc": tc, "zeta": zeta, "solimp": (dmin, dmax, 0.001, 0.5, 2.0)}
    m = scene(kind, obj, prof, p, refsafe, force)
    d = mujoco.MjData(m)
    mm, dd = mjw.put_model(m), mjw.put_data(m, d, nconmax=64, njmax=512)
    g = (m.geom("pad").id, m.geom("obj").id)
    ft = np.zeros(6)
    tail, peak, vmax, niter_max, rebound = [], 0.0, 0.0, 0, 0.0
    for i in range(int(t_end / p["dt"])):
        t = i * p["dt"]
        if kind == "press":
            f = np.zeros((1, 3), np.float32)
            f[0, 2] = -force * min(1.0, t / 0.1)
            dd.qfrc_applied.assign(f)
        else:
            dd.ctrl.assign(np.array([[-min(v0 * t, 0.0105)]], np.float32))
        mjw.step(mm, dd)
        q, v = dd.qpos.numpy()[0], dd.qvel.numpy()[0]
        if not (np.isfinite(q).all() and np.isfinite(v).all()) or np.abs(q).max() > 1.0:
            return {"finite": False, "t_fail": t}
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        dep = -mujoco.mj_geomDistance(m, d, *g, 0.01, ft)
        peak = max(peak, dep)
        niter_max = max(niter_max, int(dd.solver_niter.numpy()[0]))
        if t > 0.15:
            vmax = max(vmax, float(np.abs(v).max()))
            rebound = max(rebound, float(v[2]))
        if t > t_end - 0.2:
            tail.append(dep)
    return {"finite": True, "steady_mm": 1e3 * float(np.mean(tail)), "osc_mm": 1e3 * float(np.ptp(tail)),
            "peak_mm": 1e3 * peak, "vmax_after_settle": vmax, "rebound_vz": rebound, "niter_max": niter_max}


def run_traverse(obj, prof, case, gap=0.005, load=6.0):
    tc, zeta, dmin, dmax, refsafe = CASES[case]
    saved = dict(S.BASE)
    S.BASE.update(tc=tc, zeta=zeta, solimp=(dmin, dmax, 0.001, 0.5, 2.0))
    orig = S.traverse_mjcf
    S.traverse_mjcf = lambda *a, **k: patch(orig(*a, **k), refsafe)
    try:
        r = S.traverse(obj, prof, gap, load=load)
    finally:
        S.traverse_mjcf = orig
        S.BASE.clear()
        S.BASE.update(saved)
    return r


def main() -> int:
    wp.init()
    rows = []
    for case in CASES:
        for obj, prof in (("cylinder", "dome1x1"), ("cube_face", "flat")):
            for kind in ("press", "approach", "traverse"):
                r = run_traverse(obj, prof, case) if kind == "traverse" else run(kind, obj, prof, case)
                rows.append({"case": case, "object": obj, "profile": prof, "scene": kind, **r})
                print(f"{case:26s} {obj:9s} {prof:7s} {kind:8s} | " + " ".join(
                    f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}" for k, v in r.items()), flush=True)
    Path("logs/stay_in_touch/mjw_hard_contact.json").write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
