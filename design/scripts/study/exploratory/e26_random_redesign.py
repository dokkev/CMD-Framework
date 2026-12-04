#!/usr/bin/env python3
"""Experimental (playground): CFL redesigns for the 7 mm interface drawn at random from the redesign problem's feasible
set, for an unbiased check of the dose-response claim (docs/experimental/random_redesign_check.md).

    python scripts/study/exploratory/e26_random_redesign.py sample [--chains 24] [--steps 400] [--workers 8]
    python scripts/study/exploratory/e26_random_redesign.py measure
    python scripts/study/exploratory/e26_random_redesign.py hands

The redesign problem is e18's (and the correlation set's): Study 2's CFL at q_req 120 deg, O = Study 1's 3 mm design,
the thicker pad's Study 1 goal config (L_f 90 mm, every static/kinematic constraint of the linkage mechanism: closure,
collisions over [0, q_req], transmission angle range, actuator packaging), searched in the mechanism's own 12 search
coordinates. Uniform (Latin hypercube) draws over that search box are essentially never feasible (0 of 8000), so the
draws come from a hit-and-run slice sampler instead: from a feasible point, a direction uniform on the sphere in the
box-normalised coordinates, the chord of the box along it, a point uniform on the chord, and Neal's shrinkage toward
the current point until a point is accepted. Its stationary distribution is uniform over the accepted set (feasible
and C_pad >= --coverage_floor) in the search coordinates, the same measure a Latin hypercube over the box has.
Each of --chains independent chains starts from a different known feasible design (Study 1's 7 mm coverage fronts and
Study 2's 7 mm front, chosen at random) and contributes its last state, one draw per chain.

``sample`` never computes D_contact or D_skel. ``measure`` computes them afterwards (Study 2's row: D_c = the contact
path's largest change from O's, D_s = the fingertip path's, both in mm). ``hands`` writes the CoDe hand parameter
files ``output/sim/study3/hands/cfl_q120_h3to7_rnd1_<NN>.yaml`` by Study 3's mapping (make_hands.py), each checked
against the design's own tip and contact paths (1e-6 mm). Outputs: ``output/study/exploratory/e26_random_redesign/``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
for path in (ROOT, ROOT / "scripts" / "study", ROOT / "scripts" / "study" / "study2_morphology_adaptation",
             ROOT / "scripts" / "study" / "study3_trajectory", HERE):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))
import e15_transmission_change as e15  # noqa: E402
from core.optimization.mechanism import mechanism, read_config_file  # noqa: E402

OUT = ROOT / "output" / "study" / "exploratory" / "e26_random_redesign"
TAG = "rnd1"
FLEXION, TO = 120.0, 7.0

_CONFIG = read_config_file(ROOT / "scripts" / "study" / "study2_morphology_adaptation" / "one_finger.yaml")
_DESIGNS = e15.study1.study1_designs("cfl", _CONFIG["architectures"]["cfl"], FLEXION, _CONFIG)
H0, GOAL = _DESIGNS[3.0], _DESIGNS[TO]
BASE = mechanism(H0.mechanism)
LO, HI = (np.asarray(v, dtype=float) for v in BASE.search_box(GOAL.config))
FREE = HI > LO  # b_z and a_z are fixed at 0 in this problem (zero-width bounds): never moved
WIDTH = np.where(FREE, HI - LO, 1.0)
FLOOR = 0.60
DC_MAX = None  # rnd2: accepted set also needs Delta_contact < DC_MAX mm (a membership test only, never a target)
_REF = None


def delta_contact_mm(x, evaluation) -> float:
    """Delta_contact (mm): the contact path's largest distance from O's, as Study 2's row (ContactMechanism)."""
    from core.optimization.analysis.contact_kinematics import INVALID, path_change, paths
    global _REF
    if _REF is None:
        ref = paths(BASE, H0.x, H0.config)
        _REF = (ref["contact"], float(BASE.report(BASE.evaluate(H0.x, H0.config))["finger_length_mm"]))
    found = paths(BASE, x, GOAL.config, evaluation, len(_REF[0]))
    if found is None:
        return math.inf
    change = path_change(found["contact"], _REF[0], _REF[1])
    return math.inf if change >= INVALID else change * _REF[1]


def accepted(u: np.ndarray) -> tuple[bool, tuple | None, float]:
    """Is the box-normalised point u in the sampled set (feasible, C_pad >= FLOOR)? With its design x and C_pad."""
    if not np.all(np.isfinite(u)) or np.any(u < 0.0) or np.any(u > 1.0):
        return False, None, 0.0
    try:
        x = BASE.to_design(tuple(LO + u * WIDTH), GOAL.config)
    except (ValueError, ZeroDivisionError):
        return False, None, 0.0
    if x is None:
        return False, None, 0.0
    try:
        e = BASE.evaluate(x, GOAL.config)
    except (ValueError, ZeroDivisionError):
        return False, None, 0.0
    if e is None or not e.feasible:
        return False, x, 0.0
    c = BASE.report(e).get("c_pad_mean")
    c = float(c) if c not in (None, "") and math.isfinite(float(c)) else 0.0
    if c < FLOOR:
        return False, x, c
    if DC_MAX is not None and not delta_contact_mm(x, e) < DC_MAX:
        return False, x, c
    return True, x, c


def chain(job) -> dict:
    """One hit-and-run slice-sampling chain from u0; returns its trace (u, C_pad per step) and evaluation count."""
    index, u0, steps, seed = job
    rng = np.random.default_rng(seed)
    u = np.asarray(u0, dtype=float)
    ok, x, c = accepted(u)
    if not ok:
        return {"chain": index, "error": "start not accepted"}
    evals, trace = 1, []
    for _ in range(steps):
        d = np.where(FREE, rng.standard_normal(len(u)), 0.0)
        d /= np.linalg.norm(d)
        with np.errstate(divide="ignore", invalid="ignore"):  # chord of [0, 1]^n through u along d
            t1, t2 = (0.0 - u) / d, (1.0 - u) / d
        lo_t = float(np.max(np.where(d != 0, np.minimum(t1, t2), -np.inf)))
        hi_t = float(np.min(np.where(d != 0, np.maximum(t1, t2), np.inf)))
        while True:
            t = rng.uniform(lo_t, hi_t)
            ok, x_new, c_new = accepted(u + t * d)
            evals += 1
            if ok:
                u, x, c = u + t * d, x_new, c_new
                break
            if t < 0:
                lo_t = t
            else:
                hi_t = t
            if hi_t - lo_t < 1e-9:  # degenerate: stay
                break
        trace.append({"u": u.tolist(), "c_pad": c})
    return {"chain": index, "seed": seed, "u0": list(map(float, u0)), "evals": evals, "x": list(map(float, x)),
            "c_pad": c, "trace": trace}


def known_feasible() -> list[tuple[str, tuple]]:
    """Known feasible 7 mm designs to start chains from: Study 1's 7 mm coverage fronts (runs and continuations)
    and Study 2's 7 mm CFL front."""
    out = []
    for pattern in ("cfl_q120_h7/run_*/pareto.csv", "cfl_q120_h7_cont/run_*/pareto.csv"):
        for f in sorted((ROOT / "output" / "study" / "linkage").glob(pattern)):
            for r in csv.DictReader(f.open()):
                out.append((f"{f.parent.parent.name}/{f.parent.name}#{r['candidate']}",
                            tuple(float(r[n]) for n in BASE.variable_names)))
    with (e15.STUDY2 / "front.csv").open(encoding="utf-8", newline="") as stream:
        for i, r in enumerate(csv.DictReader(stream)):
            if r["architecture"] == "cfl" and float(r["required_flexion_deg"]) == FLEXION and float(r["to_mm"]) == TO:
                out.append((f"study2_front#{i}", tuple(float(v) for v in r["x"].split(";"))))
    return out


def sample(args) -> int:
    import yaml
    rng = np.random.default_rng(args.seed)
    hand_dir = ROOT / "output" / "sim" / "study3" / "hands"
    excluded = set()  # no existing Study 3 hand (correlation set, R, U, ...) as a start
    for f in hand_dir.glob("cfl_q120_h3to7_*.yaml"):
        design = (yaml.safe_load(f.read_text()).get("source") or {}).get("design")
        if isinstance(design, list) and all(isinstance(v, (int, float)) for v in design) and "rnd" not in f.name:
            excluded.add(tuple(round(float(v), 4) for v in design))
    starts = []
    for name, x in known_feasible():
        if tuple(round(v, 4) for v in x) in excluded:
            print(f"start {name} is an existing hand: not used")
            continue
        u = (np.asarray(BASE.from_design(x, GOAL.config), dtype=float) - LO) / WIDTH
        if accepted(u)[0]:
            starts.append((name, u))
    print(f"{len(starts)} known feasible starts with C_pad >= {FLOOR:g}"
          + ("" if DC_MAX is None else f" and Delta_contact < {DC_MAX:g} mm"), flush=True)
    pick = rng.choice(len(starts), size=args.chains, replace=len(starts) < args.chains)
    jobs = [(i, starts[k][1].tolist(), args.steps, int(args.seed * 1000 + i)) for i, k in enumerate(pick)]
    t0 = time.time()
    with Pool(args.workers) as pool:
        results = pool.map(chain, jobs, chunksize=1)
    for r, k in zip(results, pick):
        r["start"] = starts[k][0]
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"chains_{TAG}.json").write_text(json.dumps({
        "tag": TAG, "floor": FLOOR, "dc_max_mm": DC_MAX, "steps": args.steps, "seed": args.seed, "box": [LO.tolist(), HI.tolist()],
        "search_names": list(BASE.search_names(GOAL.config)), "chains": results}))
    evals = sum(r.get("evals", 0) for r in results)
    print(f"{len(results)} chains x {args.steps} steps, {evals} evaluations, {time.time() - t0:.0f} s", flush=True)
    return 0


def measure(args) -> int:
    """D_c, D_s (mm) and the rest of Study 2's row for each chain's last state, after sampling."""
    import redesign as study2
    from core.optimization.analysis.contact_kinematics import ContactMechanism, paths

    data = json.loads((OUT / f"chains_{TAG}.json").read_text())
    reference = paths(BASE, H0.x, H0.config)
    scale = float(BASE.report(BASE.evaluate(H0.x, H0.config))["finger_length_mm"])
    plain = ContactMechanism(BASE, reference["contact"], scale)
    rows = []
    for r in data["chains"]:
        x = tuple(r["x"])
        e = plain.evaluate(x, GOAL.config)
        head = {"name": f"{TAG}_{r['chain']:02d}", "start": r["start"]}
        row = study2._row(head, r["seed"], x, e, BASE, GOAL.config, reference, scale)
        row["skeleton_change_mm"] = row["skeleton_change"] * scale
        rows.append(row)
        print(f"{row['name']}: D_c {row['contact_change_mm']:.2f} mm, D_s {row['skeleton_change_mm']:.2f} mm, "
              f"C_pad {row['c_pad_mean']:.3f}, MA_wc {row['ma_wc']:.3f}  (from {r['start']})")
    with (OUT / f"designs_{TAG}.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(OUT / f"designs_{TAG}.csv")
    return 0


def hands(args) -> int:
    import yaml
    import make_hands as M
    from core.morphology.code_hand.parameters import PROTOTYPE

    ok = True
    for r in csv.DictReader((OUT / f"designs_{TAG}.csv").open()):
        x = tuple(float(v) for v in r["x"].split(";"))
        try:
            finger, pads = M.hand_parameters(x, GOAL.config, TO)
            tip_err, contact_err = M.check(BASE, x, GOAL.config, finger, pads, math.radians(FLEXION))
        except ValueError as error:  # the CoDe hand model cannot represent the design: no hand file
            print(f"{r['name']}: NOT EXPORTED ({error})")
            continue
        print(f"{r['name']}: tip {tip_err:.2e} mm, contact {contact_err:.2e} mm")
        if max(tip_err, contact_err) > 1e-6:
            ok = False
            continue
        doc = {"base": str(Path("../../../../core/morphology/code_hand") / PROTOTYPE.name), "finger": finger,
               "pads": pads,
               "source": {"study": "random redesign check (docs/experimental/random_redesign_check.md), e26 " + TAG,
                          "design": [round(v, 6) for v in x], "required_flexion_deg": FLEXION,
                          "pad_thickness_mm": TO, "contact_change_mm": float(r["contact_change_mm"]),
                          "skeleton_change_mm": float(r["skeleton_change_mm"]), "c_pad_mean": float(r["c_pad_mean"])}}
        path = M.OUT / f"cfl_q120_h3to7_{r['name']}.yaml"
        path.write_text(yaml.safe_dump(doc, sort_keys=False))
    return 0 if ok else 1


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("step", choices=("sample", "measure", "hands"))
    p.add_argument("--chains", type=int, default=24)
    p.add_argument("--steps", type=int, default=400)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--tag", default="rnd1")
    p.add_argument("--dc_max", type=float, default=None, help="rnd2: accepted set also needs Delta_contact < this (mm)")
    args = p.parse_args(argv)
    global TAG, DC_MAX
    TAG, DC_MAX = args.tag, args.dc_max
    return {"sample": sample, "measure": measure, "hands": hands}[args.step](args)


if __name__ == "__main__":
    raise SystemExit(main())
