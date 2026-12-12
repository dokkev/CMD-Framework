"""SiT Study 4B: contact-failure search on a pad coupon in MuJoCo-Warp 4.1 (matches CPU MuJoCo for the held object, U2),
comparing a learning-based search (cross-entropy method over episode parameters), random search and a designer's
scripted set at a matched budget of episodes.

Scene: 10 mm cube (30 g) on the pad, held by an opposing finger (x, y slides with 300 N/m and 3 N s/m; three hinges
with 0.01 N m/rad and 1e-4 N m s/rad), training contact model, 1/240 s. Episode parameters (one wrench program per
world, 1 s): start position (x0, y0) over the pad, normal press Fz in [0, 10] N, lateral Fx, Fy in [-2, 2] N, torque
tau_x, tau_y in [-0.003, 0.003] N m, and a sinusoidal modulation of the press (amplitude 0-1, 1-30 Hz).
Failure (only while all 8 cube corners lie over the pad): penetration > 2 mm (half the pad; ~2x the largest FEA
face indentation at 5 N), or the cube below the pad's mounting plane. Score per episode: max on-pad penetration [mm]
+ 10 x pass-through. Reported: episodes to the first failure, failures found, distinct failure sites (distance of the
start position from the nearest long edge, binned), the lowest mean press among failing episodes.

    cd sim && uv run python study4b/search41.py --pad=flat --method=cem --budget=4096 --seed=0 --out=...
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
MM = 1e-3
LO = np.array([-1, -1, 0.0, -2.0, -2.0, -0.003, -0.003, 0.0, 1.0])
HI = np.array([1, 1, 10.0, 2.0, 2.0, 0.003, 0.003, 1.0, 30.0])
ALLOW_MM = 2.0
import os
N_WORLD = int(os.environ.get("SEARCH_WORLDS", "128"))  # 64 when sharing the GPU with training


class Coupon:
    def __init__(self, pad_name, multiccd=False):
        import mujoco
        import mujoco_warp as mjw
        import warp as wp

        import scenes  # noqa: F401
        from core.contact_surface import pad
        from scenes.coupon import CouponScene, ObjectSpec
        from scenes.mjcf import to_mjcf
        from scenes.physics import TRAINING
        self.mjw, self.wp = mjw, wp
        sc = CouponScene(pad=pad(pad_name), obj=ObjectSpec("box", (5 * MM,) * 3), fixture="slides", obj_z=5.2 * MM, physics=dataclasses.replace(TRAINING, multiccd=multiccd))
        xml = to_mjcf(sc).replace('<joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/>',
                                  '<joint name="x" type="slide" axis="1 0 0" stiffness="300" damping="3"/><joint name="y" type="slide" axis="0 1 0" stiffness="300" damping="3"/>')
        xml = xml.replace('<joint name="z" type="slide" axis="0 0 1"/>', '<joint name="z" type="slide" axis="0 0 1"/>' + "".join(
            f'<joint name="r{a}" type="hinge" axis="{v}" stiffness="0.01" damping="1e-4"/>' for a, v in (("x", "1 0 0"), ("y", "0 1 0"), ("z", "0 0 1"))), 1)
        self.m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(self.m)
        for _ in range(240):
            mujoco.mj_step(self.m, d)
        self.d0 = d; self.p0 = np.array(self.m.body("obj").pos); self.body = self.m.body("obj").id; self.og = self.m.geom("obj").id
        g = pad(pad_name).geometry; self.half = (g.length_mm / 2 * MM, g.width_mm / 2 * MM); self.thick = g.thickness_mm * MM
        self.wm = mjw.put_model(self.m)

    def run(self, P):
        """P: (N, 9) episode parameters in physical units. Returns per-episode score, failure flag, max penetration."""
        import mujoco
        mjw, wp = self.mjw, self.wp
        n = len(P); d = self.d0
        wd = mjw.put_data(self.m, d, nworld=n, nconmax=24 * n, njmax=96 * n)
        qp = np.tile(d.qpos, (n, 1)); qp[:, 0] = P[:, 0] * (self.half[0] - 6 * MM); qp[:, 1] = P[:, 1] * (self.half[1] - 5.5 * MM)
        wd.qpos.assign(qp.astype(np.float32)); wd.qvel.zero_()
        mjw.forward(self.wm, wd)
        pen = np.zeros(n); thr = np.zeros(n, bool); off = np.zeros(n, bool)
        c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * 5 * MM
        for k in range(60):
            t = k / 60.0
            fz = -P[:, 2] * (1 + P[:, 7] * np.sin(2 * np.pi * P[:, 8] * t)) / (1 + P[:, 7])
            x = np.zeros((n, self.m.nbody, 6), np.float32); x[:, self.body, 0] = P[:, 3]; x[:, self.body, 1] = P[:, 4]; x[:, self.body, 2] = fz
            x[:, self.body, 3] = P[:, 5]; x[:, self.body, 4] = P[:, 6]
            wd.xfrc_applied.assign(x)
            for _ in range(4):
                mjw.step(self.wm, wd)
            q = wd.qpos.numpy(); pos = q[:, 0:3] + self.p0
            # corners over the pad (rotation from the three hinges, x then y then z)
            ax, ay, az = q[:, 3], q[:, 4], q[:, 5]
            Rx = np.stack([np.stack([np.ones(n), 0 * ax, 0 * ax], -1), np.stack([0 * ax, np.cos(ax), -np.sin(ax)], -1), np.stack([0 * ax, np.sin(ax), np.cos(ax)], -1)], -2)
            Ry = np.stack([np.stack([np.cos(ay), 0 * ay, np.sin(ay)], -1), np.stack([0 * ay, np.ones(n), 0 * ay], -1), np.stack([-np.sin(ay), 0 * ay, np.cos(ay)], -1)], -2)
            Rz = np.stack([np.stack([np.cos(az), -np.sin(az), 0 * az], -1), np.stack([np.sin(az), np.cos(az), 0 * az], -1), np.stack([0 * az, 0 * az, np.ones(n)], -1)], -2)
            cw = pos[:, None, :] + np.einsum("nij,kj->nki", Rx @ Ry @ Rz, c)
            over = (np.abs(cw[:, :, 0]) <= self.half[0]).all(1) & (np.abs(cw[:, :, 1]) <= self.half[1]).all(1)
            off |= ~over
            na = int(wd.nacon.numpy()[0])
            if na:
                dist = wd.contact.dist.numpy()[:na]; geom = wd.contact.geom.numpy()[:na]; w = wd.contact.worldid.numpy()[:na]
                msk = (geom == self.og).any(1)
                np.maximum.at(pen, w[msk], np.where(off[w[msk]], 0.0, -dist[msk] / MM))
            thr |= (~off) & (pos[:, 2] < -self.thick)
        fail = (pen > ALLOW_MM) | thr
        return pen + 10 * thr, fail, pen, thr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pad", default="flat"); ap.add_argument("--method", default="cem"); ap.add_argument("--budget", type=int, default=2048)
    ap.add_argument("--seed", type=int, default=0); ap.add_argument("--out", required=True); ap.add_argument("--mccd", type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed); env = Coupon(a.pad, bool(a.mccd)); t0 = time.time()
    hist = []; first = None; found = []; done = 0
    mu, sd = (LO + HI) / 2, (HI - LO) / 2
    while done < a.budget:
        if a.method == "random":
            u = rng.uniform(LO, HI, (N_WORLD, len(LO)))
        elif a.method == "cem":
            u = np.clip(rng.normal(mu, sd, (N_WORLD, len(LO))), LO, HI)
        else:  # scripted: positions centre / quarter / near each edge x presses 2-10 N x 4 torque signs, no modulation
            g = []
            for x0 in (-0.9, 0.0, 0.9):
                for y0 in (-1.0, -0.5, 0.0, 0.5, 1.0):
                    for fz in (2.0, 5.0, 10.0):
                        for tx, ty in ((0.003, 0), (-0.003, 0), (0, 0.003), (0, -0.003)):
                            g.append([x0, y0, fz, 0, 0, tx, ty, 0.0, 1.0])
            g = np.array(g); u = g[(np.arange(N_WORLD) + done) % len(g)]
        score, fail, pen, thr = env.run(u)
        for i in np.nonzero(fail)[0]:
            found.append({"params": u[i].round(5).tolist(), "pen_mm": float(pen[i]), "through": bool(thr[i]),
                          "edge_dist_mm": float(min(env.half[1] / MM - abs(u[i, 1] * (env.half[1] - 5.5 * MM)) / MM, env.half[0] / MM - abs(u[i, 0] * (env.half[0] - 6 * MM)) / MM) - 5.0)})
        if fail.any() and first is None:
            first = done + int(np.argmax(fail)) + 1
        done += N_WORLD
        hist.append({"episodes": done, "failures": int(fail.sum()), "max_score": float(score.max()), "max_pen_mm": float(pen.max())})
        if a.method == "cem":
            elite = u[np.argsort(-score)[: N_WORLD // 10]]; mu = 0.5 * mu + 0.5 * elite.mean(0); sd = 0.5 * sd + 0.5 * (elite.std(0) + 1e-3 * (HI - LO))
        print(json.dumps(hist[-1]), flush=True)
    fz_fail = [f["params"][2] for f in found]
    res = {"pad": a.pad, "multiccd": bool(a.mccd), "method": a.method, "seed": a.seed, "budget_episodes": done, "first_failure_episode": first, "failures": len(found),
           "through": int(sum(f["through"] for f in found)), "lowest_press_among_failures_N": min(fz_fail) if fz_fail else None,
           "edge_dist_hist_mm": np.histogram([f["edge_dist_mm"] for f in found], bins=[-5, 0, 1, 2, 3, 4, 6, 10])[0].tolist() if found else [],
           "history": hist, "failures_sample": found[:50], "wall_s": time.time() - t0}
    Path(a.out).parent.mkdir(parents=True, exist_ok=True); Path(a.out).write_text(json.dumps(res, indent=1))
    print("DONE", json.dumps({k: res[k] for k in ("pad", "method", "seed", "first_failure_episode", "failures", "through", "lowest_press_among_failures_N", "edge_dist_hist_mm", "wall_s")}))


if __name__ == "__main__":
    main()
