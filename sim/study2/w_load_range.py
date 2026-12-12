"""SiT Study 2, R2/R3: W's usable load range against its contact stiffness (native CPU MuJoCo 4.1, multi-CCD off).
For solref time constants from the training value (12 ms) to the Drake-calibrated one (17.97 ms, S2-33): (1) the held
-out static error against Drake (S2-20 protocol, objects at 2 / 5 / 20 N); (2) the largest staged load (1, 2, 3, 4,
5, 6, 8, 10 N, 90 steps each) a flat face carries without lodging (depth > 0.85 mm: past the 0.8 mm relief), for the
16 x 16 x 8 mm block, the 10 mm cube and the 10 x 70 mm bar, centred and offset by half a crest cell.

    uv run python study2/w_load_range.py out.json"""
import dataclasses, json, sys
from pathlib import Path
import mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import calibrate_native as cn
from core.contact_surface import pad
from scenes.coupon import CouponScene, ObjectSpec
from scenes.mjcf import to_mjcf

MM = 1e-3
D = json.loads((Path(__file__).resolve().parents[2] / "report/SiT/data/study2_drake_static.json").read_text())["W"]
OBJ = {"block16": ObjectSpec("box", (8 * MM, 8 * MM, 4 * MM)), "cube10": ObjectSpec("box", (5 * MM,) * 3), "bar10": ObjectSpec("box", (5 * MM, 35 * MM, 5 * MM))}
LOADS = (1, 2, 3, 4, 5, 6, 8, 10)


def max_load(obj, tc, xy):
    sc = CouponScene(pad=pad("W"), obj=obj, fixture="slides", obj_xy=xy, physics=dataclasses.replace(cn.TRAINING, timeconst_s=tc))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m)
    b = m.body("obj").id; jx, jy, jz = (m.joint(n) for n in "xyz"); z0 = float(m.body("obj").pos[2]); h = obj.bottom_offset()
    ok = 0
    for F in LOADS:
        for _ in range(90):
            x, y = d.qpos[jx.qposadr[0]] - 0, d.qpos[jy.qposadr[0]]; vx, vy = d.qvel[jx.dofadr[0]], d.qvel[jy.dofadr[0]]
            d.xfrc_applied[b, :3] = (-300 * x - 3 * vx, -300 * y - 3 * vy, -float(F)); mujoco.mj_step(m, d)
        depth = (h - (z0 + d.qpos[jz.qposadr[0]])) / MM
        if not np.isfinite(depth) or depth > 0.85:
            return ok, float(depth)
        ok = F
    return ok, float(depth)


out = {"_meta": {"script": "sim/study2/w_load_range.py", "lodged_if_depth_mm_over": 0.85, "loads_N": LOADS}}
print("tc ms | held-out RMS vs Drake (mm) | largest load without lodging (N): block c/off, cube c/off, bar c/off")
for tc in (12.0, 13.0, 14.0, 15.0, 16.0, 17.97):
    rec = {o: cn.press("W", o, False, tc * 1e-3) for o in cn.OBJECTS}
    held = [o for o in cn.OBJECTS if o != "sphere"]
    rms = cn.rms_vs(D, rec, held)
    loads = {}
    for oname, obj in OBJ.items():
        for tag, xy in (("centred", (0.0, 0.0)), ("offset", (2.0 * MM, 1.9 * MM))):
            loads[f"{oname}|{tag}"] = max_load(obj, tc * 1e-3, xy)
    out[f"tc{tc:g}"] = {"heldout_rms_vs_drake_mm": rms, "max_load_N": {k: v[0] for k, v in loads.items()}, "depth_at_stop_mm": {k: v[1] for k, v in loads.items()}}
    print(f"{tc:5.2f} | {rms:.3f} | " + "  ".join(f"{k} {v[0]}" for k, v in loads.items()), flush=True)
Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
