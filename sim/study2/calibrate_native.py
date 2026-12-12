"""SiT Study 2, S2-B: static calibration and generalization in native CPU MuJoCo 4.1, multi-CCD off and on.

Scene: the coupon (``sim/scenes``) from the pad SSoT (C, F, W, bump, flat box); a held indenter (x, y, z slides, no
rotation; x and y guided by 300 N/m and 3 N s/m, as the Newton scenes' ``inertia=10`` rig). Objects as Study 2's
calibration: sphere R10, cylinder R5 x 16 mm across and along the pad, 10 mm cube, 10 mm square bar 70 mm long; 30 g,
gravity on, an added load F = 2, 5, 20 N held 90 steps each (depth: mean of the last 30, from the pad's top; crest tops
for W and bump). Contact model: the training hand's (``scenes.physics.TRAINING``), dt 1/240 s.

Reference: Newton 1.9 hydroelastic depths of the same pads and objects (``report/SiT/data/study2_calibration_mjw41.json``,
``hydro``; GPU run-to-run spread up to ~0.05 mm). Calibration: the solref time constant scaled until the sphere's depth
at 5 N matches the reference (5 iterations, depth ~ timeconst^2), then frozen; generalization: the other objects and
loads. One protocol for every pad and both multi-CCD settings.

    uv run python study2/calibrate_native.py out.json [pads] [--drake]
"""

from __future__ import annotations

import dataclasses
import json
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
OBJECTS = {
    "sphere": ObjectSpec("sphere", (10 * MM,)),
    "cylinder_across": ObjectSpec("cylinder", (5 * MM, 8 * MM)),
    "cylinder_along": ObjectSpec("cylinder", (5 * MM, 8 * MM), yaw_deg=90.0),
    "cube": ObjectSpec("box", (5 * MM, 5 * MM, 5 * MM)),
    "bar": ObjectSpec("box", (5 * MM, 35 * MM, 5 * MM)),
}
LOADS = (2.0, 5.0, 20.0)
PADS = ("C", "F", "W", "bump", "flat")
REF = Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_mjw41.json"


def press(pad_name: str, oname: str, multiccd: bool, timeconst: float) -> list[dict]:
    phys = dataclasses.replace(TRAINING, multiccd=multiccd, timeconst_s=timeconst)
    obj = OBJECTS[oname]
    m = mujoco.MjModel.from_xml_string(to_mjcf(CouponScene(pad=pad(pad_name), obj=obj, fixture="slides", physics=phys)))
    d = mujoco.MjData(m)
    b = m.body("obj").id
    jx, jy, jz = (m.joint(n) for n in "xyz")
    z_rest = float(m.body("obj").pos[2]); h = obj.bottom_offset()
    out = []
    for F in LOADS:
        zs, ns = [], []
        for _ in range(90):
            x, y = d.qpos[jx.qposadr[0]], d.qpos[jy.qposadr[0]]
            vx, vy = d.qvel[jx.dofadr[0]], d.qvel[jy.dofadr[0]]
            d.xfrc_applied[b, :3] = (-300 * x - 3 * vx, -300 * y - 3 * vy, -F)
            mujoco.mj_step(m, d)
            zs.append(z_rest + d.qpos[jz.qposadr[0]]); ns.append(d.ncon)
        z = np.array(zs[-30:])
        if not np.isfinite(z).all() or abs(z.mean()) > 0.05:
            out.append({"F": F, "lost": True}); break
        out.append({"F": F, "lost": False, "depth_mm": float((h - z.mean()) / MM), "std_mm": float(z.std() / MM),
                    "contacts": float(np.median(ns[-30:]))})
    return out


def depth_at(res, F):
    return next((p["depth_mm"] for p in res if p["F"] == F and not p["lost"]), None)


def rms_vs(ref: dict, got: dict, objects) -> float | None:
    e = [depth_at(got[o], F) - depth_at(ref[o], F) for o in objects for F in LOADS
         if depth_at(got[o], F) is not None and depth_at(ref[o], F) is not None]
    return float(np.sqrt(np.mean(np.square(e)))) if e else None


def main() -> None:
    path = Path(sys.argv[1]); pads = sys.argv[2].split(",") if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else PADS
    drake = "--drake" in sys.argv  # reference: Drake hydroelastic (S2-26), for W where Newton's SDF is too coarse (S2-32)
    ref = json.loads(REF.read_text())
    if drake:
        D = json.loads((REF.parent / "study2_drake_static.json").read_text())
        ref = {p: {"hydro": D[p]} for p in D if not p.startswith("_")}
    res = json.loads(path.read_text()) if path.exists() else {}
    res["_meta"] = {"mujoco": mujoco.__version__, "contact_model": dataclasses.asdict(TRAINING), "loads_N": LOADS,
                    "reference": "report/SiT/data/study2_drake_static.json" if "--drake" in sys.argv else str(REF.relative_to(REF.parents[3])),
                    "script": "sim/study2/calibrate_native.py" + (" --drake" if "--drake" in sys.argv else "")}
    held_out = [o for o in OBJECTS if o != "sphere"]
    for p in pads:
        H = ref[p]["hydro"]
        for mc in (False, True):
            key = f"{p}|mccd{int(mc)}"
            if key in res:
                continue
            t0 = time.time()
            rec = {"nominal": {o: press(p, o, mc, TRAINING.timeconst_s) for o in OBJECTS}}
            target, tc = depth_at(H["sphere"], 5.0), TRAINING.timeconst_s
            for _ in range(5):
                d5 = depth_at(press(p, "sphere", mc, tc), 5.0)
                if not d5 or d5 <= 0:
                    tc = None; break
                tc *= np.sqrt(target / d5)
            rec["timeconst_calibrated_s"] = tc
            if tc:
                rec["calibrated"] = {o: press(p, o, mc, tc) for o in OBJECTS}
            rec["rms_mm"] = {k: {"all": rms_vs(H, rec[k], OBJECTS), "held_out": rms_vs(H, rec[k], held_out)}
                             for k in ("nominal", "calibrated") if k in rec}
            rec["wall_s"] = time.time() - t0
            res[key] = rec
            print(f"{key:12s} tc {TRAINING.timeconst_s*1e3:.1f} -> {tc*1e3 if tc else float('nan'):.2f} ms | RMS nominal "
                  f"{rec['rms_mm']['nominal']['all']:.3f} | calibrated all {rec['rms_mm'].get('calibrated', {}).get('all', float('nan')):.3f} "
                  f"held-out {rec['rms_mm'].get('calibrated', {}).get('held_out', float('nan')):.3f} mm", flush=True)
            path.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
