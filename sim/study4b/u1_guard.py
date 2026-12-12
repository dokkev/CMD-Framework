"""SiT Study 4B U1 follow-up: does a rigid guard along the pad's long edges (the link structure continuing past the pad,
its top `recess` below the pad top, 3 mm wide) stop the edge expulsion of the tilted rim, and at what cost (rigid
contact)? MJCF edit of the coupon scene (two guard boxes beside the pad, rigid contact parameters as the backing).
"""
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "study2")); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
MM = 1e-3


def run(p, dist, tc, recess):
    import mujoco
    import scenes  # noqa: F401
    import tilt_transient as tt
    from core.contact_surface import pad
    from scenes.coupon import CouponScene
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    phys = dataclasses.replace(TRAINING, timeconst_s=tc); low = tt.lowest_rim(tt.CYL.tilt_deg); g = pad(p).geometry
    y_off = (g.width_mm / 2 - dist) * MM - low[1]; z0 = -low[2] + 0.5 * MM
    sc = CouponScene(pad=pad(p), obj=tt.CYL, fixture="slides", obj_xy=(0.0, y_off), obj_z=z0, physics=phys)
    xml = to_mjcf(sc)
    if recess is not None:
        hw = g.width_mm / 2 * MM; T = g.thickness_mm * MM; top = -recess * MM
        guard = "".join(f'<geom name="guard{s}" type="box" size="{g.length_mm / 2 * MM} {1.5 * MM} {(T + top) / 2 + T / 2}" pos="0 {s * (hw + 1.5 * MM)} {(top - T) / 2}" friction="0.5 0.003 0.0001" condim="3"/>'
                        for s in (-1, 1))
        xml = xml.replace('<geom name="backing"', guard + '<geom name="backing"', 1)
    r = tt.Rig.__new__(tt.Rig)
    r.m = mujoco.MjModel.from_xml_string(xml); r.d = mujoco.MjData(r.m); r.b = r.m.body("obj").id; r.og = r.m.geom("obj").id
    r.j = [r.m.joint(n) for n in "xyz"]; r.z0 = float(r.m.body("obj").pos[2]); r.f6 = np.zeros(6)
    gid = [r.m.geom(f"guard{s}").id for s in (-1, 1)] if recess is not None else []
    guard_steps = 0; zmin = 0.0
    for k in range(120):
        d = r.d; q = np.array([d.qpos[j.qposadr[0]] for j in r.j[:2]]); v = np.array([d.qvel[j.dofadr[0]] for j in r.j[:2]])
        f = -300 * q - 3 * v; d.xfrc_applied[r.b, :3] = (f[0], f[1], -5.0); mujoco.mj_step(r.m, d)
        guard_steps += any((c.geom1 in gid or c.geom2 in gid) and (r.og in (c.geom1, c.geom2)) for c in d.contact[: d.ncon])
        zmin = min(zmin, (r.z() - z0) / MM)
    sink = -(r.z() - z0) / MM
    return {"held": bool(np.isfinite(sink) and sink < 10), "sink_mm": float(sink), "guard_contact_steps": int(guard_steps)}


def main():
    out = {}
    for p in ("flat", "bump_s6"):
        for tc in (0.012, 0.017, 0.024):
            for rec in (None, 0.5, 1.0):
                out[f"{p}|{tc}|{rec}"] = run(p, 2.0, tc, rec)
                o = out[f"{p}|{tc}|{rec}"]; print(p, tc, "guard recess", rec, "held" if o["held"] else "FELL", round(o["sink_mm"], 2), "guard contact steps", o["guard_contact_steps"], flush=True)
    Path(sys.argv[1]).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
