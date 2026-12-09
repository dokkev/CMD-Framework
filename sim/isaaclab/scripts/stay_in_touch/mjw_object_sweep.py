# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: does the object's shape change MuJoCo-Warp's pad penetration? The press and the force-limited
approach of ``mj_contact_sweep.py``, run in MuJoCo-Warp itself (CPU MuJoCo makes more contacts on flat faces), for
a set of objects on a flat and a domed pad, with the training contact model (solref 0.012 s, solimp (0.95, 0.99,
1 mm), elliptic, impratio 1000, dt 1/240).

Objects (30 g each, so MuJoCo's approximate inverse mass is the same): sphere R15, cylinder R15 x 70 across the pad,
cube 30 mm face-, edge- and vertex-down, square pyramid (30 mm base, 25 mm high) apex-down and edge-down. The object
moves on three slides (translation only), so its orientation is held and the regularizer's inverse mass is 1/m.

Measured per case: MJWarp's contact count and deepest contact distance; the geometric overlap from CPU MuJoCo's
``mj_geomDistance`` on the same state (an independent narrowphase, the truth for convex shapes); the steady-state
single-contact prediction r(F) (mj_contact_sweep.predicted_depth) and the approach peak.

    uv run python scripts/stay_in_touch/mjw_object_sweep.py
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import mujoco_warp as mjw
import numpy as np
import warp as wp

sys.path.insert(0, str(Path(__file__).parent))
from mj_contact_sweep import BASE, HALF, PROFILES, predicted_depth  # noqa: E402

from code_isaaclab.contact_interface import pad_mesh  # noqa: E402

MASS = 0.030
C = 0.015  # cube half edge
PYR = np.array([[0, 0, 0], [-0.015, -0.015, 0.025], [0.015, -0.015, 0.025], [0.015, 0.015, 0.025], [-0.015, 0.015, 0.025]])


def _quat_from_to(a, b):
    a, b = np.asarray(a, float) / np.linalg.norm(a), np.asarray(b, float) / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(v) < 1e-12:
        return np.array([1.0, 0, 0, 0]) if c > 0 else np.array([0.0, 1, 0, 0])
    q = np.array([1 + c, *v])
    return q / np.linalg.norm(q)


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])  # fmt: skip


CUBE_V = np.array([[sx, sy, sz] for sx in (-C, C) for sy in (-C, C) for sz in (-C, C)])
Q_EDGE = np.array([math.cos(math.pi / 8), 0, math.sin(math.pi / 8), 0])  # 45 deg about y: an edge along y down
Q_VERT = _quat_from_to([-1, -1, -1], [0, 0, -1])  # a body diagonal vertical, a vertex down
_n = np.cross(PYR[1] - PYR[0], PYR[2] - PYR[0])
_n = _n if _n @ (PYR[1] + PYR[2] - 2 * PYR.mean(0)) > 0 else -_n
Q_PYR_FACE = _quat_from_to(_n, [0, 0, -1])  # a lateral (triangular) face down

OBJECTS = {  # name: (geom xml without pos/quat, quat, unused: the start height is found by mj_geomDistance)
    "sphere": ('type="sphere" size="0.015"', [1, 0, 0, 0], 0.015),
    "cylinder": ('type="cylinder" size="0.015 0.035" zaxis="0 1 0"', None, 0.015),
    "cube_face": ('type="box" size="{c} {c} {c}"'.format(c=C), [1, 0, 0, 0], C),
    "cube_edge": ('type="box" size="{c} {c} {c}"'.format(c=C), Q_EDGE, -min((CUBE_V @ _rot(Q_EDGE).T)[:, 2])),
    "cube_vertex": ('type="box" size="{c} {c} {c}"'.format(c=C), Q_VERT, -min((CUBE_V @ _rot(Q_VERT).T)[:, 2])),
    "pyramid_apex": ('type="mesh" mesh="pyr"', [1, 0, 0, 0], 0.0),
    "pyramid_face": ('type="mesh" mesh="pyr"', Q_PYR_FACE, 0.0),
}


def mjcf(obj, profile_key, p, z0=0.0, drive=None):
    geom, quat, bottom = OBJECTS[obj]
    sr = f'solref="{p["tc"]} {p["zeta"]}" solimp="{" ".join(str(v) for v in p["solimp"])}"'
    pts, _, _ = pad_mesh(HALF, PROFILES[profile_key])
    q = "" if quat is None else f' quat="{" ".join(f"{v:.8f}" for v in quat)}"'
    act = "" if drive is None else (f'<actuator><position joint="z" kp="5000" kv="24" forcelimited="true" '
                                    f'forcerange="-{drive} {drive}"/></actuator>')  # fmt: skip
    return f"""<mujoco>
  <option timestep="{p['dt']}" gravity="0 0 0" cone="elliptic" impratio="{p['impratio']}" integrator="implicitfast"
          solver="Newton" iterations="100" ls_iterations="50"/>
  <asset>
    <mesh name="padm" vertex="{" ".join(f"{v:.7f}" for v in np.asarray(pts).ravel())}"/>
    <mesh name="pyr" vertex="{" ".join(f"{v:.6f}" for v in PYR.ravel())}"/>
  </asset>
  <worldbody>
    <body name="pad" quat="0.7071068 0.7071068 0 0"><geom name="pad" type="mesh" mesh="padm" {sr}
      friction="1.3 0.003 0.0001" condim="4"/></body>
    <body name="obj" pos="0 0 {z0}">
      <joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/>
      <joint name="z" type="slide" axis="0 0 1"/>
      <geom name="obj" {geom}{q} mass="{MASS}" condim="4" friction="0.5 0.003 0.0001" {sr}/>
    </body>
  </worldbody>
  {act}
</mujoco>"""


def run(obj, profile_key, force, v0=None, t_end=0.7):
    """v0 None: press with F (ramped over 0.1 s); else a force-limited drive approaching at v0 from 0.5 mm above."""
    p = dict(BASE)
    probe = mujoco.MjModel.from_xml_string(mjcf(obj, profile_key, p, z0=0.1))
    pd_ = mujoco.MjData(probe)
    mujoco.mj_forward(probe, pd_)
    gap = mujoco.mj_geomDistance(probe, pd_, probe.geom("pad").id, probe.geom("obj").id, 0.2, np.zeros(6))
    z_start = 0.1 - gap + (0.0 if v0 is None else 0.0005)
    m = mujoco.MjModel.from_xml_string(mjcf(obj, profile_key, p, z0=z_start, drive=None if v0 is None else force))
    d = mujoco.MjData(m)
    mm, dd = mjw.put_model(m), mjw.put_data(m, d, nconmax=64, njmax=512)
    gpad, gobj = m.geom("pad").id, m.geom("obj").id
    peak_mj = peak_geo = 0.0
    tail_mj, tail_geo, ncon, drift = [], [], [], 0.0
    ft = np.zeros(6)
    for i in range(int(t_end / p["dt"])):
        t = i * p["dt"]
        if v0 is None:
            f = np.zeros((1, 3), np.float32)
            f[0, 2] = -force * min(1.0, t / 0.1)
            dd.qfrc_applied.assign(f)
        else:
            dd.ctrl.assign(np.array([[-min(v0 * t, 0.0105)]], np.float32))  # the slide's offset from the start
        mjw.step(mm, dd)
        nac = int(dd.nacon.numpy()[0])
        dmj = -float(dd.contact.dist.numpy()[:nac].min()) if nac else 0.0
        d.qpos[:] = dd.qpos.numpy()[0]
        mujoco.mj_kinematics(m, d)
        dgeo = -mujoco.mj_geomDistance(m, d, gpad, gobj, 0.01, ft)
        if not np.isfinite(d.qpos).all():
            return {"finite": False}
        peak_mj, peak_geo = max(peak_mj, dmj), max(peak_geo, dgeo)
        if t > t_end - 0.2:
            tail_mj.append(dmj)
            tail_geo.append(dgeo)
            ncon.append(nac)
    drift = float(np.hypot(d.qpos[0], d.qpos[1]))
    inv_w = m.body_invweight0[m.body("obj").id, 0]
    return {"finite": True, "ncon": float(np.mean(ncon)), "steady_mj_mm": 1e3 * float(np.mean(tail_mj)),
            "steady_geo_mm": 1e3 * float(np.mean(tail_geo)), "peak_mj_mm": 1e3 * peak_mj, "peak_geo_mm": 1e3 * peak_geo,
            "pred1_mm": 1e3 * predicted_depth(force, p, inv_w), "drift_mm": 1e3 * drift, "inv_w": float(inv_w)}  # fmt: skip


def main() -> int:
    wp.init()
    out = Path("logs/stay_in_touch/mjw_object_sweep.json")
    rows = []
    for obj in OBJECTS:
        for prof in ("flat", "dome1x1"):
            for force, v0 in [(1.0, None), (6.0, None), (30.0, None), (30.0, 0.3)]:
                r = run(obj, prof, force, v0)
                rows.append({"object": obj, "profile": prof, "force": force, "v0": v0, **r})
                print(f"{obj:13s} {prof:8s} F {force:3.0f} {'press' if v0 is None else f'v0 {v0}':7s} | "
                      + " ".join(f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}" for k, v in r.items()), flush=True)
    out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__" and "--traverse" not in sys.argv:
    raise SystemExit(main())


# ---------------------------------------------------------------------------------------------------------------------
# Traverse: the object slides (translation only) from one pad across a gap onto the next, pressed with a load; a rigid
# floor 6 mm below the pad faces stands for the joint under the gap. Overlaps from mj_geomDistance (CPU, independent).


def traverse_mjcf(obj, profile_key, gap, p, z0):
    geom, quat, _ = OBJECTS[obj]
    sr = f'solref="{p["tc"]} {p["zeta"]}" solimp="{" ".join(str(v) for v in p["solimp"])}"'
    pts, _, _ = pad_mesh(HALF, PROFILES[profile_key])
    q = "" if quat is None else f' quat="{" ".join(f"{v:.8f}" for v in quat)}"'
    cx = gap / 2 + HALF[0]
    face = HALF[1]
    return f"""<mujoco>
  <option timestep="{p['dt']}" gravity="0 0 0" cone="elliptic" impratio="{p['impratio']}" integrator="implicitfast"
          solver="Newton" iterations="100" ls_iterations="50"/>
  <asset>
    <mesh name="padm" vertex="{" ".join(f"{v:.7f}" for v in np.asarray(pts).ravel())}"/>
    <mesh name="pyr" vertex="{" ".join(f"{v:.6f}" for v in PYR.ravel())}"/>
  </asset>
  <worldbody>
    <body name="padl" pos="{-cx} 0 0" quat="0.7071068 0.7071068 0 0"><geom name="padl" type="mesh" mesh="padm" {sr}
      friction="1.3 0.003 0.0001" condim="4"/></body>
    <body name="padr" pos="{cx} 0 0" quat="0.7071068 0.7071068 0 0"><geom name="padr" type="mesh" mesh="padm" {sr}
      friction="1.3 0.003 0.0001" condim="4"/></body>
    <geom name="floor" type="box" pos="0 0 {face - 0.006 - 0.001}" size="{cx + HALF[0]} 0.02 0.001" {sr}
      friction="0.5 0.003 0.0001"/>
    <body name="obj" pos="{-cx} 0 {z0}">
      <joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/>
      <joint name="z" type="slide" axis="0 0 1"/>
      <geom name="obj" {geom}{q} mass="{MASS}" condim="4" friction="0.5 0.003 0.0001" {sr}/>
    </body>
  </worldbody>
  <actuator><position name="px" joint="x" kp="2000" kv="40"/></actuator>
</mujoco>"""


def traverse(obj, profile_key, gap, load=6.0, speed=0.02):
    """Overlaps after each step (geometric, CPU mj_geomDistance); dropouts: steps where a pair overlapped by more than
    0.1 mm before the step and MJWarp's contacts for that step (computed from that state) do not include the pair."""
    p = dict(BASE)
    probe = mujoco.MjModel.from_xml_string(traverse_mjcf(obj, profile_key, gap, p, 0.1))
    pd_ = mujoco.MjData(probe)
    mujoco.mj_forward(probe, pd_)
    z0 = 0.1 - mujoco.mj_geomDistance(probe, pd_, probe.geom("padl").id, probe.geom("obj").id, 0.2, np.zeros(6))
    m = mujoco.MjModel.from_xml_string(traverse_mjcf(obj, profile_key, gap, p, z0 - 5e-5))  # start 0.05 mm in
    d = mujoco.MjData(m)
    mm, dd = mjw.put_model(m), mjw.put_data(m, d, nconmax=64, njmax=512)
    g = {k: m.geom(k).id for k in ("padl", "padr", "floor", "obj")}
    travel = gap + 2 * HALF[0]
    settle, t_end = 0.2, 0.2 + travel / speed + 0.3
    f = np.zeros((1, 3), np.float32)
    f[0, 2] = -load
    ft = np.zeros(6)

    def overlaps():
        mujoco.mj_kinematics(m, d)
        return {k: -mujoco.mj_geomDistance(m, d, g[k], g["obj"], 0.01, ft) for k in ("padl", "padr", "floor")}

    pad_max = floor_max = 0.0
    bad_s, drops, drop_depth, steps = 0.0, 0, 0.0, 0
    before = overlaps()
    for i in range(int(t_end / p["dt"])):
        t = i * p["dt"]
        dd.qfrc_applied.assign(f)
        dd.ctrl.assign(np.array([[speed * max(0.0, min(t - settle, travel / speed))]], np.float32))
        mjw.step(mm, dd)
        nac = int(dd.nacon.numpy()[0])
        pairs = {int(a) if int(b) == g["obj"] else int(b) for a, b in dd.contact.geom.numpy()[:nac]}
        missed = [k for k, v in before.items() if v > 1e-4 and g[k] not in pairs]
        d.qpos[:] = dd.qpos.numpy()[0]
        if not np.isfinite(d.qpos).all():
            return {"finite": False}
        after = overlaps()
        if t > settle:
            steps += 1
            drops += int(bool(missed))
            if missed:
                drop_depth = max(drop_depth, max(after[k] for k in missed))
            dp = max(after["padl"], after["padr"])
            pad_max, floor_max = max(pad_max, dp), max(floor_max, after["floor"])
            if dp > 1e-3 or after["floor"] > 2e-4:
                bad_s += p["dt"]
        before = after
    lag = travel - d.qpos[0]
    worst = 4 if (pad_max > 2 * HALF[1] or floor_max > 2e-4) else 3 if pad_max > 1e-3 else 1
    return {"finite": True, "pad_max_mm": 1e3 * pad_max, "floor_max_mm": 1e3 * floor_max, "worst_class": worst,
            "unacceptable_s": bad_s, "dropout_steps": drops, "steps": steps, "depth_after_drop_mm": 1e3 * drop_depth,
            "trapped": bool(lag > 0.005)}  # fmt: skip


def main_traverse() -> int:
    wp.init()
    out = Path("logs/stay_in_touch/mjw_object_traverse.json")
    rows = []
    for obj in ("sphere", "cylinder", "cube_face", "cube_edge", "cube_vertex", "pyramid_apex"):
        for prof in ("flat", "dome1x1"):
            for gap in (5.0, 12.0, 24.0):
                r = traverse(obj, prof, gap * 1e-3)
                rows.append({"object": obj, "profile": prof, "gap_mm": gap, **r})
                print(f"{obj:13s} {prof:8s} G {gap:4.0f} | " + " ".join(
                    f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}" for k, v in r.items()), flush=True)
    out.write_text(json.dumps(rows, indent=1))
    return 0


if __name__ == "__main__" and "--traverse" in sys.argv:
    raise SystemExit(main_traverse())
