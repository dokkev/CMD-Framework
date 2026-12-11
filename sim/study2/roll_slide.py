"""SiT Study 2, S2-A: the finger walk's cylinder rolled and slid over a pad, multi-CCD off and on (CPU MuJoCo 4.1).

Scene: the coupon (``sim/scenes``) built from the pad SSoT (C, F, W, bump, and the flat box as a control); the walk
task's cylinder (R 15 mm, 70 mm long, 30 g) lying across the pad (axis along y). Its x is driven at a prescribed
speed by a velocity actuator (kv 3000, implicitfast), its height z is free; ``roll``: rotation about its axis free,
``slide``: no rotation. The normal load F (gravity included) is held constant by an external force. Sequence: settle
0.5 s at rest, ramp the speed command over 0.25 s, traverse 24 mm (x from -12 to +12 mm) at 20 mm/s. Contact model:
the training hand's (``scenes.physics.TRAINING``: solref 0.012 s / 1, solimp (0.95, 0.99, 0.001, 0.5, 2), condim 4,
torsional 0.003 m, pad mu 1.3, elliptic cone, impratio 1000, Newton solver 100 iterations, dt 1/240 s, margin and gap
0).

Measured over the traverse, per step:
- penetration: the cylinder's lowest point below the pad's top (crest tops for W and bump) [mm];
- normal and tangential reaction: the sums of the contact forces on the cylinder in world z and x [N], and the
  actuator's force (the drive's reaction);
- active contacts: contacts on the cylinder with normal force > 1e-4 N; support lost: steps whose total normal
  contact force is below 10 % of F (a step with contacts generated but none carrying the load counts as lost);
- rolling consistency (roll): slip = 1 - omega R / v, from the hinge's speed and the cylinder's x speed.

    uv run python study2/roll_slide.py out.json [pads] [loads]
"""

from __future__ import annotations

import dataclasses
import json
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401
from core.contact_surface import pad  # noqa: E402
from scenes.coupon import CouponScene, ObjectSpec  # noqa: E402
from scenes.mjcf import to_mjcf  # noqa: E402
from scenes.physics import TRAINING  # noqa: E402

MM = 1e-3
CYL = ObjectSpec("cylinder", (15 * MM, 35 * MM), mass=0.030)
PADS = ("C", "F", "W", "bump", "flat")
SPEED, X0, X1 = 0.020, -0.012, 0.012
SETTLE_S, RAMP_S = 0.5, 0.25
ACTIVE_N = 1e-4


def run(pad_name: str, mode: str, multiccd: bool, load: float) -> dict:
    phys = dataclasses.replace(TRAINING, multiccd=multiccd)
    sc = CouponScene(pad=pad(pad_name), obj=CYL, fixture="prescribed_x_roll" if mode == "roll" else "prescribed_x",
                     obj_xy=(X0, 0.0), physics=phys)
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc))
    d = mujoco.MjData(m)
    obj_body = m.body("obj").id
    obj_geom = m.geom("obj").id
    jx, jz = m.joint("x"), m.joint("z")
    qx, qz, vx_adr = jx.qposadr[0], jz.qposadr[0], jx.dofadr[0]
    vry = m.joint("ry").dofadr[0] if mode == "roll" else None
    z_rest = float(m.body("obj").pos[2])  # body pos: centre at R + gap above the pad's top
    R = CYL.size[0]
    dt = m.opt.timestep
    extra = load - CYL.mass * 9.81  # added downward so the normal load is F
    n_settle, n_ramp = int(SETTLE_S / dt), int(RAMP_S / dt)
    n_trav = int((X1 - X0) / SPEED / dt)
    f6 = np.zeros(6)
    rows = []
    for k in range(n_settle + n_ramp + n_trav):
        d.xfrc_applied[obj_body, 2] = -extra
        cmd = 0.0 if k < n_settle else SPEED * min(1.0, (k - n_settle + 1) / n_ramp)
        d.ctrl[0] = cmd
        mujoco.mj_step(m, d)
        if k < n_settle + n_ramp:
            continue
        fn = ft = 0.0; act = 0
        for i in range(d.ncon):
            c = d.contact[i]
            if obj_geom not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            fw = c.frame.reshape(3, 3).T @ f6[:3]  # contact frame -> world (force on geom2)
            sgn = 1.0 if c.geom2 == obj_geom else -1.0
            fn += sgn * fw[2]; ft += sgn * fw[0]
            act += int(f6[0] > ACTIVE_N)
        z = z_rest + d.qpos[qz]
        row = [d.qpos[qx], (R - z) / MM, fn, ft, float(d.actuator_force[0]), act, d.qvel[vx_adr]]
        row.append(d.qvel[vry] if vry is not None else 0.0)
        rows.append(row)
    a = np.array(rows)
    x, pen, fn, ft, fact, act, vx, wy = a.T
    finite = bool(np.isfinite(a).all())
    lost = fn < 0.1 * load
    runs = np.diff(np.flatnonzero(np.diff(np.r_[0, lost.astype(int), 0]))) [::2] if lost.any() else np.array([])
    out = {
        "pad": pad_name, "mode": mode, "multiccd": multiccd, "load_N": load, "finite": finite, "steps": len(a),
        "travel_mm": float((x[-1] - x[0]) / MM),
        "penetration_mm": {"mean": float(pen.mean()), "max": float(pen.max()), "min": float(pen.min()),
                           "range": float(pen.max() - pen.min()), "max_step_jump": float(np.abs(np.diff(pen)).max())},
        "normal_N": {"mean": float(fn.mean()), "std": float(fn.std()), "min": float(fn.min()), "max": float(fn.max())},
        "tangential_N": {"mean": float(ft.mean()), "std": float(ft.std())},
        "actuator_N": {"mean": float(fact.mean()), "std": float(fact.std())},
        "mu_effective": float(np.abs(fact).mean() / load),
        "active_contacts": {"mean": float(act.mean()), "min": int(act.min()), "max": int(act.max()),
                            "changes_per_s": float((np.diff(act) != 0).sum() / (len(a) * dt))},
        "support_lost": {"fraction": float(lost.mean()), "episodes": int(len(runs)),
                         "longest_ms": float(runs.max() * dt * 1e3) if len(runs) else 0.0},
    }
    if mode == "roll":
        slip = 1.0 - wy * R / np.where(np.abs(vx) > 1e-6, vx, np.nan)
        out["slip"] = {"mean": float(np.nanmean(slip)), "std": float(np.nanstd(slip))}
    return out


def main() -> None:
    path = Path(sys.argv[1])
    pads = sys.argv[2].split(",") if len(sys.argv) > 2 else PADS
    loads = [float(v) for v in sys.argv[3].split(",")] if len(sys.argv) > 3 else [1.0, 2.0]
    res = json.loads(path.read_text()) if path.exists() else {}
    res["_meta"] = {"mujoco": mujoco.__version__, "dt": TRAINING.dt, "speed_m_s": SPEED, "traverse_mm": [X0 / MM, X1 / MM],
                    "cylinder": dataclasses.asdict(CYL), "contact_model": dataclasses.asdict(TRAINING),
                    "script": "sim/study2/roll_slide.py"}
    for p in pads:
        for mode in ("roll", "slide"):
            for mc in (False, True):
                for F in loads:
                    key = f"{p}|{mode}|mccd{int(mc)}|F{F:g}"
                    if key in res:
                        continue
                    t = time.time(); r = run(p, mode, mc, F); r["wall_s"] = time.time() - t
                    res[key] = r
                    print(f"{key:24s} pen {r['penetration_mm']['mean']:+.3f} (range {r['penetration_mm']['range']:.3f}) "
                          f"Fn {r['normal_N']['mean']:.2f}±{r['normal_N']['std']:.2f} act {r['active_contacts']['mean']:.1f} "
                          f"chg/s {r['active_contacts']['changes_per_s']:.0f} lost {r['support_lost']['fraction']:.2f} "
                          f"mu_eff {r['mu_effective']:.2f}" + (f" slip {r['slip']['mean']:+.3f}" if mode == 'roll' else ""), flush=True)
                    path.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
