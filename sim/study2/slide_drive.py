"""SiT Study 2, S2-24: does the sliding hop of S2-18/S2-19 depend on how the object is driven?

The S2-18 slide (flat box and C, cylinder R15 30 g, 1 N, multi-CCD off; native CPU MuJoCo 4.1, training contact
model) with the object's x driven four ways: the velocity actuator of S2-18 (kv 3000), and position actuators along
the same ramped path (kp 2000 / kv 60, kp 200 / kv 6, kp 50 / kv 1). Speeds 5 and 20 mm/s.

    uv run python study2/slide_drive.py out.json
"""

from __future__ import annotations

import dataclasses
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import roll_slide as rs  # noqa: E402
from core.contact_surface import pad  # noqa: E402
from scenes.coupon import CouponScene  # noqa: E402
from scenes.mjcf import to_mjcf  # noqa: E402

DRIVES = {"velocity kv3000": None, "position kp2000 kv60": (2000, 60), "position kp200 kv6": (200, 6),
          "position kp50 kv1": (50, 1)}


def slide(pad_name, drive, v, F=1.0, mc=False):
    sc = CouponScene(pad=pad(pad_name), obj=rs.CYL, fixture="prescribed_x", obj_xy=(rs.X0, 0.0),
                     physics=dataclasses.replace(rs.TRAINING, multiccd=mc))
    xml = to_mjcf(sc)
    if DRIVES[drive]:
        kp, kv = DRIVES[drive]
        xml = xml.replace('<velocity name="vx" joint="x" kv="3000.0"/>', f'<position name="vx" joint="x" kp="{kp}" kv="{kv}"/>')
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    b = m.body("obj").id; og = m.geom("obj").id; jx, jz = m.joint("x"), m.joint("z"); dt = m.opt.timestep
    extra = F - rs.CYL.mass * 9.81; x = 0.0; f6 = np.zeros(6); rows = []
    n0, nr, nt = int(rs.SETTLE_S / dt), int(rs.RAMP_S / dt), int((rs.X1 - rs.X0) / v / dt)
    for k in range(n0 + nr + nt):
        d.xfrc_applied[b, 2] = -extra
        vv = 0.0 if k < n0 else v * min(1.0, (k - n0 + 1) / nr); x += vv * dt
        d.ctrl[0] = vv if DRIVES[drive] is None else x
        mujoco.mj_step(m, d)
        if k >= n0 + nr:
            fn = 0.0
            for i in range(d.ncon):
                c = d.contact[i]
                if og in (c.geom1, c.geom2):
                    mujoco.mj_contactForce(m, d, i, f6); fn += f6[0]
            rows.append([fn, d.qpos[jz.qposadr[0]], abs(d.actuator_force[0]), d.qvel[jx.dofadr[0]]])
    a = np.array(rows); fn, z, fd, vx = a.T
    return {"support_lost": float((fn < 0.1 * F).mean()), "height_range_mm": float((z.max() - z.min()) * 1e3),
            "drive_over_F": float(fd.mean() / F), "speed_mean_mm_s": float(vx.mean() * 1e3), "speed_std_mm_s": float(vx.std() * 1e3)}


def main():
    out = {"_meta": {"mujoco": mujoco.__version__, "script": "sim/study2/slide_drive.py"}}
    for p in ("flat", "C"):
        for drive in DRIVES:
            for v in (0.005, 0.020):
                k = f"{p}|{drive}|v{v * 1e3:g}"; r = out[k] = slide(p, drive, v)
                print(f"{k:34s} lost {r['support_lost']:.2f} height range {r['height_range_mm']:.3f} mm drive/F {r['drive_over_F']:.2f} "
                      f"speed {r['speed_mean_mm_s']:.1f} ± {r['speed_std_mm_s']:.1f} mm/s", flush=True)
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
