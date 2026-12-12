"""SiT Study 2, S2-D: the tilted task cylinder and sudden loads, native CPU MuJoCo 4.1, multi-CCD off and on.

Re-runs S2-5's tilted cylinder and S2-9's transient loads (Newton scenes, ``newton19/study2_dynamic.py``) in the
native coupon (``sim/scenes``, pad SSoT, narrow backing). Held indenter: x, y, z slides, no rotation; x and y guided
by 300 N/m and 3 N s/m around the start. Contact model: training, dt 1/240 s.

- tilted: cylinder R 15 mm x 70 mm, tilted 24 deg about the pad's length axis, its lowest rim 2 mm inside the pad's
  lateral edge, started 0.5 mm above the pad; F = 5 then 20 N, 120 steps each. Sink: centre drop from the start;
  fell through: drop > 20 mm.
- step: 5 N applied at once to an object resting 0.3 mm above the pad (ball R10, 10 mm cube).
- approach: the object starts 2 mm above, moving down at 0.3 m/s, under 5 N.
Depth from the pad's top (crest tops for W and bump); backing: share of steps with a force-carrying contact on the
backing. Status: fell through (final depth > 10 mm), lodged (final depth > 1 mm: no pad settles past 0.8 mm under 5 N
pressed gradually, S2-20), ok.

    uv run python study2/tilt_transient.py out.json
"""

from __future__ import annotations

import dataclasses
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401
from core.contact_surface import pad  # noqa: E402
from scenes.coupon import CouponScene, ObjectSpec  # noqa: E402
from scenes.mjcf import to_mjcf  # noqa: E402
from scenes.physics import TRAINING  # noqa: E402

MM = 1e-3
PADS = ("C", "F", "W", "bump", "flat")
_PADS_ARG = next((a_[7:].split(",") for a_ in sys.argv if a_.startswith("--pads=")), None)
if _PADS_ARG:
    PADS = tuple(_PADS_ARG)
DRAKE_CAL = "--drake-cal" in sys.argv  # each pad's Drake-calibrated time constant (S2-33) instead of the training 12 ms
_CAL = json.loads((Path(__file__).resolve().parents[2] / "report/SiT/data/study2_calibration_native_drake_mj41.json").read_text()) if DRAKE_CAL else None


def _phys(p, mc):
    tc = _CAL[f"{'flat' if p == 'split4' else p}|mccd{int(mc)}"]["timeconst_calibrated_s"] if DRAKE_CAL else TRAINING.timeconst_s
    return dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc)
CYL = ObjectSpec("cylinder", (15 * MM, 35 * MM), tilt_deg=24.0)
OBJ = {"ball": ObjectSpec("sphere", (10 * MM,)), "cube": ObjectSpec("box", (5 * MM,) * 3)}


def lowest_rim(tilt: float):
    th = np.linspace(0, 2 * np.pi, 360, endpoint=False)
    P = np.array([[15 * MM * np.cos(t), s * 35 * MM, 15 * MM * np.sin(t)] for t in th for s in (-1, 1)])
    P = Rotation.from_euler("x", tilt, degrees=True).apply(P)
    return P[np.argmin(P[:, 2])]


class Rig:
    def __init__(self, scene: CouponScene):
        self.m = mujoco.MjModel.from_xml_string(to_mjcf(scene)); self.d = mujoco.MjData(self.m)
        self.b = self.m.body("obj").id; self.og = self.m.geom("obj").id; self.bg = self.m.geom("backing").id
        self.j = [self.m.joint(n) for n in "xyz"]; self.z0 = float(self.m.body("obj").pos[2])
        self.xy0 = np.array(scene.obj_xy); self.f6 = np.zeros(6)

    def z(self):
        return self.z0 + self.d.qpos[self.j[2].qposadr[0]]

    def step(self, F):
        d = self.d; q = np.array([d.qpos[j.qposadr[0]] for j in self.j[:2]]); v = np.array([d.qvel[j.dofadr[0]] for j in self.j[:2]])
        fxy = -300 * q - 3 * v
        d.xfrc_applied[self.b, :3] = (fxy[0], fxy[1], -F)
        mujoco.mj_step(self.m, d)
        back = act = 0
        for i in range(d.ncon):
            c = d.contact[i]
            if self.og not in (c.geom1, c.geom2):
                continue
            mujoco.mj_contactForce(self.m, d, i, self.f6)
            if self.f6[0] > 1e-4:
                act += 1; back += int(self.bg in (c.geom1, c.geom2))
        return act, back


def tilted(pad_name, mc):
    phys = _phys(pad_name, mc)
    low = lowest_rim(CYL.tilt_deg)
    g = pad(pad_name).geometry
    y_off = (g.width_mm / 2 - 2.0) * MM - low[1]; z0 = -low[2] + 0.5 * MM
    r = Rig(CouponScene(pad=pad(pad_name), obj=CYL, fixture="slides", obj_xy=(0.0, y_off), obj_z=z0, physics=phys))
    out = []
    for F in (5.0, 20.0):
        zs, acts, backs = [], [], []
        for _ in range(120):
            a, b = r.step(F); zs.append(r.z()); acts.append(a); backs.append(b)
        z = np.array(zs[-30:])
        st = "held" if np.isfinite(z).all() and z[-1] > z0 - 0.02 else "fell_through"
        out.append({"F": F, "status": st, "sink_mm": float((z0 - z.mean()) / MM), "active": float(np.median(acts[-30:])),
                    "backing_active_frac": float((np.array(backs[-30:]) > 0).mean())})
        if st != "held":
            break
    return out


def transient(pad_name, oname, mc, kind):
    phys = _phys(pad_name, mc)
    o = OBJ[oname]; h = o.bottom_offset()
    z_start = h + (0.3 * MM if kind == "step" else 2 * MM)
    r = Rig(CouponScene(pad=pad(pad_name), obj=o, fixture="slides", obj_z=z_start, physics=phys))
    if kind == "approach":
        r.d.qvel[r.j[2].dofadr[0]] = -0.3
    dep, acts, backs = [], [], []
    for _ in range(240):
        a, b = r.step(5.0); dep.append((h - r.z()) / MM); acts.append(a); backs.append(b)
    dep = np.array(dep); final = float(dep[-60:].mean()); ipk = int(np.argmax(dep))
    return {"peak_depth_mm": float(dep[ipk]), "final_depth_mm": final, "overshoot_mm": float(dep[ipk] - final),
            "status": "fell_through" if final > 10 else ("lodged" if final > 1.0 else "ok"),
            "active_median": float(np.median(acts)), "backing_active_frac": float((np.array(backs) > 0).mean())}


def main():
    path = Path(sys.argv[1]); res = {"_meta": {"mujoco": mujoco.__version__, "contact_model": dataclasses.asdict(TRAINING),
                                               "script": "sim/study2/tilt_transient.py"}}
    for p in PADS:
        for mc in (False, True):
            k = f"tilted|{p}|mccd{int(mc)}"; res[k] = tilted(p, mc)
            print(k, [(x["F"], x["status"], round(x["sink_mm"], 2), x["active"], x["backing_active_frac"]) for x in res[k]], flush=True)
            for oname in OBJ:
                for kind in ("step", "approach"):
                    k = f"{kind}|{p}|{oname}|mccd{int(mc)}"; r = res[k] = transient(p, oname, mc, kind)
                    print(f"{k:28s} peak {r['peak_depth_mm']:.2f} final {r['final_depth_mm']:.2f} {r['status']} act {r['active_median']:.0f} backing {r['backing_active_frac']:.2f}", flush=True)
    path.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
