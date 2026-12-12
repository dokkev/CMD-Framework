"""Replay failing episodes of search41 on the CPU (MuJoCo 4.1, same model and wrench program); a failure counts as
reproduced if the CPU run also exceeds the allowance (or passes through) while the cube is over the pad."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import search41 as S  # noqa: E402


def cpu_episode(env, p):
    import mujoco
    m = env.m; d = mujoco.MjData(m); d.qpos[:] = env.d0.qpos
    d.qpos[0] = p[0] * (env.half[0] - 6 * S.MM); d.qpos[1] = p[1] * (env.half[1] - 5.5 * S.MM); d.qvel[:] = 0; mujoco.mj_forward(m, d)
    pen = 0.0; thr = False; off = False; c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * 5 * S.MM
    for k in range(60):
        t = k / 60.0; fz = -p[2] * (1 + p[7] * np.sin(2 * np.pi * p[8] * t)) / (1 + p[7])
        for _ in range(4):
            d.xfrc_applied[env.body] = (p[3], p[4], fz, p[5], p[6], 0.0); mujoco.mj_step(m, d)
        pos = d.qpos[0:3] + env.p0; R = d.xmat[env.body].reshape(3, 3); cw = pos + c @ R.T
        off = off or not ((np.abs(cw[:, 0]) <= env.half[0]).all() and (np.abs(cw[:, 1]) <= env.half[1]).all())
        if not off:
            for i in range(d.ncon):
                ci = d.contact[i]
                if env.og in (ci.geom1, ci.geom2):
                    pen = max(pen, -ci.dist / S.MM)
            thr = thr or pos[2] < -env.thick
    return pen, thr, off


def main():
    r = json.loads(Path(sys.argv[1]).read_text()); env = S.Coupon(r["pad"], r.get("multiccd", False)); out = []
    for f in r["failures_sample"][:int(sys.argv[2]) if len(sys.argv) > 2 else 10]:
        pen, thr, off = cpu_episode(env, np.array(f["params"]))
        out.append({"gpu_pen_mm": f["pen_mm"], "gpu_through": f["through"], "cpu_pen_mm": pen, "cpu_through": bool(thr), "cpu_off_pad": bool(off),
                    "reproduced": bool(pen > S.ALLOW_MM or thr), "params": f["params"], "edge_dist_mm": f["edge_dist_mm"]})
        print(json.dumps({k: (round(v, 2) if isinstance(v, float) else v) for k, v in out[-1].items() if k != "params"}), flush=True)
    print("reproduced", sum(o["reproduced"] for o in out), "of", len(out))
    Path(sys.argv[1].replace(".json", "_replay.json")).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
