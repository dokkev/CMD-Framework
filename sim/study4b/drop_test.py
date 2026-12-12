"""SiT Study 4B step 3 (diagnosis, 2): impact reproduction — a free 10 mm cube (30 g) dropped on each pad from height h
with face-, edge- or corner-down orientation (gravity only, then 5 N pressing for 0.5 s); MuJoCo 4.1, training contact
model. Pass-through: the cube's centre below the pad's mounting plane. Also the cube held by a constant torque about x
(0.02 N m, 2 N press) as in the adversary's discovery.

    uv run python study4b/drop_test.py out.json
"""
import dataclasses
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
MM = 1e-3
ORIENT = {"face": (0, 0, 0), "edge": (45, 0, 0), "corner": (45, 35.264, 0)}


def case(args):
    p, orient, h, tau_c = args
    import mujoco
    from scipy.spatial.transform import Rotation as R
    import scenes  # noqa: F401
    from core.contact_surface import pad
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    sc = CouponScene(pad=pad(p), obj=ObjectSpec("box", (5 * MM,) * 3), fixture="free", obj_z=0.05, physics=dataclasses.replace(TRAINING, timeconst_s=tau_c))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m); b = m.body("obj").id
    q = R.from_euler("xyz", ORIENT[orient], degrees=True)
    low = -(np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * 5 * MM @ q.as_matrix().T)[:, 2].min()
    d.qpos[0:3] = (0.0, 0.0, low + h * MM); w, x, y, z = q.as_quat()[[3, 0, 1, 2]]; d.qpos[3:7] = (w, x, y, z)
    g = pad(p).geometry; T = g.thickness_mm * MM; zmin = 1.0; passed = off = False
    for k in range(480):
        if k > 240:
            d.xfrc_applied[b, 2] = -5.0
        mujoco.mj_step(m, d); zmin = min(zmin, d.qpos[2])
        off = off or abs(d.qpos[0]) > g.length_mm / 2 * MM or abs(d.qpos[1]) > g.width_mm / 2 * MM  # rolled off the pad: not a contact failure
        passed = passed or (not off and (d.qpos[2] < -T or not np.isfinite(d.qpos[2])))
    return (p, orient, h, tau_c), {"passed": bool(passed), "off_pad": bool(off), "z_end_mm": float(d.qpos[2] / MM), "z_min_mm": float(zmin / MM),
                                   "v_impact_m_s": float(np.sqrt(2 * 9.81 * h * MM))}


def main():
    jobs = [(p, o, h, 0.012) for p in ("flat", "F", "C", "W", "bump_s6") for o in ORIENT for h in (5, 10, 20, 50, 100)]
    out = {}
    with Pool(3) as pool:
        for k, r in pool.imap_unordered(case, jobs):
            out["|".join(map(str, k))] = r
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
    for p in ("flat", "F", "C", "W", "bump_s6"):
        print(p, " ".join(f"{o}:" + "".join("X" if out[f"{p}|{o}|{h}|0.012"]["passed"] else ("o" if out[f"{p}|{o}|{h}|0.012"]["off_pad"] else ".") for h in (5, 10, 20, 50, 100)) for o in ORIENT), "(h = 5,10,20,50,100 mm; X = passed through on the pad, o = rolled off the pad)")


if __name__ == "__main__":
    main()
