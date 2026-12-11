#!/usr/bin/env python3
"""The hardware Skeleton hands: O redesigned for thicker pads, its skeleton motion kept (2026-12-06).

    python scripts/research/hardware/skeleton.py [scripts/research/hardware/study2.yaml] [--seeds 0 1 2]

The counterpart of CoDe (redesign.py --objective eq9 on the same config) in the same space: the same mechanism, goal
and bounds, the pivots' heights free (redesign.FREE_HEIGHTS). NSGA-II on the skeleton change (the fingertip path from
the proximal link line, against O's) and -C_pad, started from O, the Study 1 design for that thickness and CoDe's
pick. The pick: the least skeleton change at C_pad no lower than CoDe's pick's minus ``--coverage-drop`` (the paper's
Skeleton rule, report/KiT/study3 §3.7).

Writes ``<redesign output>/../skeleton/front.csv`` and ``picks.csv`` (redesign.py's columns, label ``Skeleton``).
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
STUDY2 = ROOT / "scripts" / "study" / "study2_morphology_adaptation"
for path in (ROOT, ROOT / "scripts" / "study", STUDY2, ROOT / "scripts" / "study" / "exploratory"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import e25_skeleton_min as e25  # noqa: E402
import one_finger as study1  # noqa: E402
import redesign as code  # noqa: E402
import shared  # noqa: E402
from core.optimization.analysis.contact_kinematics import INVALID, paths  # noqa: E402
from core.optimization.mechanism import mechanism, read_config_file  # noqa: E402
from core.optimization.optimizer import OptimizerSettings  # noqa: E402
from core.optimization.study import run_study  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("config", nargs="?", default=str(Path(__file__).with_name("study2.yaml")))
    ap.add_argument("--seeds", type=int, nargs="+")
    ap.add_argument("--workers", type=int)
    ap.add_argument("--coverage-drop", type=float, default=0.05)
    ap.add_argument("--generations", type=int)
    ap.add_argument("--output", help="default: skeleton/ beside the CoDe output")
    args = ap.parse_args(argv)
    config = read_config_file(Path(args.config))
    settings = config["redesign"]
    search = settings["search"]
    seeds = args.seeds if args.seeds is not None else [int(s) for s in search["seeds"]]
    workers = args.workers or int(settings.get("workers", 1))
    code_out = ROOT / settings["output"]
    out = Path(args.output) if args.output else code_out.parent / "skeleton"
    out.mkdir(parents=True, exist_ok=True)
    (name, spec), = config["architectures"].items()
    flexion = float(config["required_flexion_deg"][0])
    thin = float(settings["reference_thickness_mm"])
    designs = study1.study1_designs(name, spec, flexion, config)
    o = designs[thin]
    base = mechanism(o.mechanism)
    reference = paths(base, o.x, o.config)
    report = base.report(base.evaluate(o.x, o.config))
    scale = float(report["finger_length_mm"])
    depth = float(report["proximal_depth_mm"])
    mech = e25.SkeletonMin(base, reference, depth, scale)
    code_rows = code.read_rows(code_out / "front.csv")
    rows, picks = [], []
    for target in sorted(h for h in designs if h > thin):
        goal = code.redesign_goal(designs[target], spec, target, settings)
        cfg = code.free_heights(goal.config)
        own = [r for r in code_rows if r["architecture"] == name and float(r["to_mm"]) == target]
        code_pick = code.pick(own)
        if code_pick is None:
            print(f"{target:g} mm: no CoDe front in {code_out}; skipped", flush=True)
            continue
        warm = [code.with_heights(base, x, cfg) for x in (o.x, goal.x)]
        warm.append(tuple(float(v) for v in code_pick["x"].split(";")))
        head = {"architecture": name, "mechanism": o.mechanism, "required_flexion_deg": flexion,
                "from_mm": thin, "to_mm": target}
        found = []
        for seed in seeds:
            t0 = time.time()
            result = run_study(mech, cfg, OptimizerSettings("nsga2", int(search["population"]),
                                                            args.generations or int(search["generations"]), seed),
                               initial_designs=warm, workers=workers)
            for c in result.pareto:
                e = c.evaluation
                if e.feasible and e.skeleton_change < INVALID and e.contact_change < INVALID:
                    found.append({**head, "seed": seed, "x": c.x, "e": e})
            print(f"{target:g} mm seed {seed}: {len(result.pareto)} on the front, {time.time() - t0:.0f} s", flush=True)
        here = []
        for f in found:
            x, e = f.pop("x"), f.pop("e")
            r = base.report(e.base)
            here.append({**f, "skeleton_change_mm": e.skeleton_change * scale,
                         "contact_change": e.contact_change, "contact_change_mm": e.contact_change * scale,
                         "mcp_change_mm": e.mcp_change * scale,
                         "height_proximal_mm": code.heights_of(base, x)[0], "height_distal_mm": code.heights_of(base, x)[1],
                         "c_pad_mean": e.c_pad_mean, "q_max_deg": r.get("q_max_deg"), "ma_wc": r.get("ma_wc"),
                         "face_depth_proximal_mm": r.get("proximal_depth_mm"),
                         "x": ";".join(f"{v:.6g}" for v in x)})
        rows += here
        shared.write_csv(out / "front.csv", rows)
        floor = float(code_pick["c_pad_mean"]) - args.coverage_drop
        ok = [r for r in here if r["c_pad_mean"] >= floor]
        if not ok:
            print(f"{target:g} mm: no design with C_pad >= {floor:.3f}", flush=True)
            continue
        best = {**min(ok, key=lambda r: r["skeleton_change_mm"]), "label": "Skeleton", "c_pad_floor": floor}
        picks.append(best)
        shared.write_csv(out / "picks.csv", picks)
        print(f"{target:g} mm Skeleton: D_skel {best['skeleton_change_mm']:.2f} D_prox {best['contact_change_mm']:.2f} "
              f"D_base {best['mcp_change_mm']:.2f} mm, C_pad {best['c_pad_mean']:.3f} (floor {floor:.3f})", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
