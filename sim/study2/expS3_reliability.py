"""SiT Study 3: reliability battery (tilted rim, 5 N step on ball and cube, squeeze of cube and cylinder at 5 N) for the
arrangement candidates at the training stiffness (12 ms) — the E5 battery without its Drake-referenced parts.

    uv run python study2/expS3_reliability.py out.json pad1,pad2,...
"""
import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))


def job(p, tc=0.012):
    import opposing as op
    import tilt_transient as tt
    from scenes.physics import TRAINING
    phys = dataclasses.replace(TRAINING, timeconst_s=tc)
    tt._phys = lambda *_: phys; op._phys = lambda *_: phys
    rim = tt.tilted(p, False)
    steps = {o: tt.transient(p, o, False, "step") for o in ("ball", "cube")}
    sq = [op.run(p, o, False, 5.0) for o in ("cube", "cylinder")]
    return p, {"tau_s": tc, "rim": [(x["F"], x["status"], round(x.get("sink_mm", float("nan")), 2)) for x in rim],
               "step_final_mm": {o: round(v["final_depth_mm"], 2) for o, v in steps.items()},
               "squeeze_max_spin": float(max(max(r["hold"]["spin_max_rad_s"], r["shear"]["spin_max_rad_s"]) for r in sq)),
               "squeeze_max_pen_mm": float(max(max(r["hold"]["pen_lower_max_mm"], r["hold"]["pen_upper_max_mm"], r["shear"]["pen_lower_max_mm"], r["shear"]["pen_upper_max_mm"]) for r in sq))}


def main():
    path = Path(sys.argv[1]); out = json.loads(path.read_text()) if path.exists() else {}
    with Pool(2) as pool:
        for p, r in pool.imap_unordered(job, sys.argv[2].split(",")):
            out[p] = r; print(p, r, flush=True); path.write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
