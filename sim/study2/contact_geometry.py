"""SiT Study 2, R1 (geometric representation): which contacts the solver receives when different objects are pressed
on each pad. The S2-20 held-indenter press (native CPU MuJoCo 4.1, each pad's calibrated time constant), F = 5 N;
loaded 2 N for 90 steps then 5 N for 90 (as S2-20), the force-bearing contacts on the object are recorded: position, normal, force, collider, distance.
Objects: sphere R10, cylinder R5 x 16 mm across the pad, 10 mm cube. Data for Figure 1.

    uv run python study2/contact_geometry.py out.json"""
import dataclasses, json, sys
from pathlib import Path
import mujoco, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import calibrate_native as cn
from core.contact_surface import pad
from scenes.coupon import CouponScene
from scenes.mjcf import to_mjcf

MM = 1e-3
CAL = json.loads((Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_native_mj41.json").read_text())
out = {"_meta": {"mujoco": mujoco.__version__, "F_N": 5.0, "script": "sim/study2/contact_geometry.py"}}
for p, mc in (("C", 0), ("C", 1), ("F", 0), ("F", 1), ("flat", 0), ("W", 0), ("bump", 0)):
    tc = CAL[f"{p}|mccd{mc}"]["timeconst_calibrated_s"]
    for oname in ("sphere", "cylinder_across", "cube"):
        obj = cn.OBJECTS[oname]
        sc = CouponScene(pad=pad(p), obj=obj, fixture="slides", physics=dataclasses.replace(cn.TRAINING, multiccd=bool(mc), timeconst_s=tc))
        m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m)
        b = m.body("obj").id; og = m.geom("obj").id; jx, jy = m.joint("x"), m.joint("y"); f6 = np.zeros(6)
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]
        for k in range(180):  # S2-20's sequence: 2 N for 90 steps, then 5 N (a sudden 5 N lodges W and bump: see the _sudden5N file)
            x, y = d.qpos[jx.qposadr[0]], d.qpos[jy.qposadr[0]]; vx, vy = d.qvel[jx.dofadr[0]], d.qvel[jy.dofadr[0]]
            d.xfrc_applied[b, :3] = (-300 * x - 3 * vx, -300 * y - 3 * vy, -2.0 if k < 90 else -5.0); mujoco.mj_step(m, d)
        cs = []
        for i in range(d.ncon):
            c = d.contact[i]
            if og not in (c.geom1, c.geom2): continue
            mujoco.mj_contactForce(m, d, i, f6); Rf = c.frame.reshape(3, 3); sgn = 1.0 if c.geom2 == og else -1.0
            cs.append({"pos_mm": (c.pos / MM).tolist(), "normal": (sgn * Rf[0]).tolist(), "force_N": (sgn * (Rf.T @ f6[:3])).tolist(), "fn_N": float(f6[0]),
                       "active": bool(f6[0] > 1e-4), "dist_mm": float(c.dist / MM), "collider": names[c.geom2 if c.geom1 == og else c.geom1]})
        dep = obj.bottom_offset() - (float(m.body("obj").pos[2]) + d.qpos[m.joint("z").qposadr[0]])
        out[f"{p}|mccd{mc}|{oname}"] = {"timeconst_s": tc, "depth_mm": dep / MM, "contacts": cs, "n_active": sum(c["active"] for c in cs)}
        print(f"{p:5s} {mc} {oname:16s} depth {dep/MM:.3f} mm  active {sum(c['active'] for c in cs)}  colliders {sorted({c['collider'] for c in cs if c['active']})[:4]}")
Path(sys.argv[1]).write_text(json.dumps(out, indent=1))
