"""Grasp acquisition (experiment 23's pullin task) with the deformable FEM pads of two_pad_fem.py (experiment e23fem).

Everything is two_pad_drake.pullin (the finger starts open with the cylinder on the proximal face, offset toward the
tip; a constant load toward the tip and toward the face; the same open-loop closing to O's command on every hand over
close_s, then held over hold_s; run_pullin.sh's settings: offsets 3 and 6 mm, loads 1.5 N, spin damping 2.0), except
(1) a seat of seat_s with the face load alone before the tip load and the closing start: the soft pad builds its
normal force over a few steps, and the rigid task's instant tip load slid the cylinder off the pad's end before it did
(probe, 2026-12-03); on rigid pads the seat changes nothing, as the contact force there is immediate; and (2) the two pads, which are two_pad_fem.FemStage's FEM bodies (same material, mesh, attachment and time step as e21fem).
FEM gate (pre-registered in docs/experimental/drake_fem_pad.md, section "e23fem"): no solver failure, no inverted
tetrahedron and the attached vertices within ATTACH_MM of their phalanx at the end of the hold. The pairing rule is
experiment 23's (analyze_roll.error with TASK 'pullin': O holds at both mu, |D(O)| >= 0.3 mm, the hand holds at both).

Logs: logs/dkpullin_<hand>_mu<mu>_fem-<tag>-a<offset>_r<rho>.json (analyze_roll.load(hand, mu, 'fem', tag, a, r)).

    uv run python two_pad_fem_acq.py --hand O mrmid_free conv_e25 U --tag e23fem --workers 4
    uv run python two_pad_fem_acq.py --tag e23fem --analyze ../../report/KiT/study3/data/drake_fem_acquire.json
"""
from __future__ import annotations

import argparse
import json
import math
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import two_pad_drake as base
import two_pad_fem as F

OPTS = {"task": "pullin", "tip_load_n": 1.5, "face_load_n": 1.5, "spin_damping": 2.0, "close_s": 2.0, "hold_s": 1.0,
        "seat_s": 1.0 / 3.0}  # seat_s: the face load alone first, so the soft pad builds its normal force (see __doc__)


def run_env(task):
    hand, mu, r, offset, time_step, g = task
    try:
        return _run_env(task)
    except RuntimeError as err:  # a solver failure fails the FEM gate (no retry, as e21fem)
        return {"rho_mm": r, "q0_deg": g["q0_deg"], "x_c_mm": g["x_c_mm"], "offset_mm": offset,
                "gate0": {"pass": False, "solver_fail": str(err)[:300]}, "pullin": None}


def _run_env(task):
    hand, mu, r, offset, time_step, g = task
    t0 = time.time()
    base.SPIN_DAMPING = OPTS["spin_damping"]
    geom = base.finger_geometry(hand)
    qs, th = base.servo_table(geom)
    q_cmd = math.radians(g["q0_deg"] + 5.0)
    theta_cmd = float(np.interp(q_cmd, qs, th))
    ratio = float(np.interp(q_cmd, qs, np.gradient(th, qs)))
    k_theta, d_theta = base.K_Q / ratio ** 2, base.D_Q / ratio ** 2
    mm = 1e-3
    face = (geom["pads"]["mount_offset_mm"] + geom["pads"]["thickness_mm"]) * mm
    x0 = np.array([g["x_c_mm"] * mm, -(face + r * mm)])
    s = F.FemStage(hand, mu, r, "fem", time_step, False, k_theta, d_theta)
    start = np.array([x0[0] + offset * mm, x0[1]])
    s.plant.GetJointByName("slide_x").set_translation(s.pctx, start[0])
    s.plant.GetJointByName("slide_z").set_translation(s.pctx, start[1])
    s.sim.Initialize()
    s.ctrl.load = np.array([0.0, OPTS["face_load_n"]]) / base.FINGERS  # seat on the face, finger open
    for _ in range(int(round(OPTS["seat_s"] / base.DT_ENV))):
        s.step()
    start = np.array([float(s.measure()["c"][0]), start[1]])  # drawn distance counted from the seated place
    s.ctrl.load = np.array([OPTS["tip_load_n"], OPTS["face_load_n"]]) / base.FINGERS
    n_close, n_hold = int(round(OPTS["close_s"] / base.DT_ENV)), int(round(OPTS["hold_s"] / base.DT_ENV))
    worst = {"drift_mm": 0.0, "vol_ratio_min": 1.0}
    for i in range(n_close + n_hold):
        s.ctrl.theta_cmd = theta_cmd * min(1.0, (i + 1) / n_close)
        s.step()
        if i % 10 == 9 or i == n_close + n_hold - 1:
            c_ = s.fem_check()
            worst["drift_mm"] = max(worst["drift_mm"], max(c_["drift_mm"]))
            worst["vol_ratio_min"] = min(worst["vol_ratio_min"], min(c_["vol_ratio_min"]))
    m_ = s.measure()
    c = m_["c"]
    fem_ok = worst["drift_mm"] < F.ATTACH_MM and worst["vol_ratio_min"] > 0.0
    return {"rho_mm": r, "q0_deg": g["q0_deg"], "x_c_mm": g["x_c_mm"], "offset_mm": offset,
            "gate0": {"pass": bool(fem_ok), "fem": worst},
            "pullin": {"drawn_mm": float(1e3 * (start[0] - c[0])), "held": bool((m_["normal"] >= base.GATE_N).all()),
                       "normal_end_n": m_["normal"].tolist(), "q_end_deg": math.degrees(m_["q"])},
            "wall_s": time.time() - t0}


def analyze(tag, out=None):
    import analyze_roll as AR
    AR.TASK = "pullin"
    res = {"note": __doc__.splitlines()[0], "tag": tag, "hands": {}}
    for h in ("mrmid_free", "conv_e25", "U"):
        res["hands"][h] = AR.error(h, "fem", tag)
    if out:
        Path(out).write_text(json.dumps(res, indent=1))
    return res


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--hand", nargs="+", default=["O"])
    p.add_argument("--mu", type=float, nargs="+", default=[1.3, 2.0])
    p.add_argument("--radius_mm", type=float, nargs="+", default=[15.0, 20.0])
    p.add_argument("--offset_mm", type=float, nargs="+", default=[3.0, 6.0])
    p.add_argument("--min_q0", type=float, default=70.0)
    p.add_argument("--only", type=int, default=None, help="first N placements per radius")
    p.add_argument("--time_step", type=float, default=F.TIME_STEP)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--tag", default="e23fem")
    p.add_argument("--analyze", type=Path, default=None)
    args = p.parse_args()
    if args.analyze:
        print(json.dumps(analyze(args.tag, args.analyze)["hands"], indent=1))
        return 0
    all_grasps = json.loads(base.GRASPS.read_text())["grasps"]
    groups, tasks = {}, []
    for hand in args.hand:
        for mu in args.mu:
            for r in args.radius_mm:
                grasps = [g for g in all_grasps if g["rho_mm"] == r and g["q0_deg"] >= args.min_q0][: args.only]
                for a in args.offset_mm:
                    for g in grasps:
                        groups.setdefault((hand, mu, r, a), []).append(len(tasks))
                        tasks.append((hand, mu, r, a, args.time_step, g))
    t0 = time.time()
    envs = [None] * len(tasks)
    with Pool(args.workers, initializer=F._init, initargs=(F.RES_HINT_MM,)) as pool:
        for n, (i, e) in enumerate(pool.imap_unordered(_indexed, list(enumerate(tasks)), chunksize=1)):
            envs[i] = e
            if (n + 1) % 10 == 0:
                print(f"  {n + 1}/{len(tasks)} runs, {time.time() - t0:.0f} s", flush=True)
    base.OUT.mkdir(exist_ok=True)
    for (hand, mu, r, a), idx in groups.items():
        es = [envs[i] for i in idx]
        ok = sum(e["gate0"]["pass"] for e in es)
        print(f"{hand} mu {mu} r {r} a {a:g}: FEM gate {ok}/{len(es)}", flush=True)
        name = f"dkpullin_{hand}_mu{mu:g}_fem-{args.tag}-a{a:g}_r{r:g}.json"
        (base.OUT / name).write_text(json.dumps({"hand": hand, "mu": mu, "contact": "fem", "time_step": args.time_step,
                                                 "material": F.MATERIAL, "opts": {**OPTS, "offset_mm": a},
                                                 "envs": es}))
    print(f"all: {len(tasks)} runs in {time.time() - t0:.0f} s", flush=True)
    return 0


def _indexed(it):
    i, task = it
    return i, run_env(task)


if __name__ == "__main__":
    raise SystemExit(main())
