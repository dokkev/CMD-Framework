"""SiT Study 4B step 3: capture a pass-through episode of the random adversary (GPU) and replay it on the CPU (same
MuJoCo-Warp model's MJCF in MuJoCo 3.12), printing the cube's height, tilt, angular speed and deepest contact before
the failure. Isaac Lab env: cd sim/isaaclab && uv run python ../study4b/replay.py --pad=flat --out=...
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import adversary as A  # noqa: E402


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--pad", default="flat"); ap.add_argument("--out", required=True); ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    import mujoco
    import torch
    env = A.Env(a.pad, 256, a.seed)
    for attempt in range(6):
        acts = []; o = env.reset(); start = env.start.clone(); thr_step = torch.full((env.n,), -1, device="cuda")
        for k in range(A.T_EP):
            act = torch.rand(env.n, 6, device="cuda", generator=env.gen) * 2 - 1; acts.append(act.clone())
            o, r, (exc, th, intr, fn) = env.step(act)
            thr_step[(th > 0) & (thr_step < 0)] = k
        hit = (thr_step >= 0).nonzero().flatten()
        if len(hit):
            break
    if not len(hit):
        print("no pass-through captured"); return
    w = int(hit[0]); K = int(thr_step[w]); seq = torch.stack(acts)[:, w].cpu().numpy(); s0 = start[w].cpu().numpy()
    # CPU replay of the same actions on the same model
    m = env.m; d = mujoco.MjData(m); d.qpos[:] = env.d0.qpos; d.qpos[0:3] = s0; d.qvel[:] = 0
    b = env.body; rows = []
    for k in range(min(K + 3, A.T_EP)):
        ac = np.clip(seq[k], -1, 1); f = np.array([ac[0] * A.F_LAT, ac[1] * A.F_LAT, -(ac[2] + 1) / 2 * A.F_MAX]); tau = ac[3:6] * A.TAU_MAX
        f[0:2] += -300 * (d.qpos[0:2] - s0[0:2]) - 3 * d.qvel[0:2]
        for _ in range(A.DECIM):
            d.xfrc_applied[b, 0:3] = f; d.xfrc_applied[b, 3:6] = tau; mujoco.mj_step(m, d)
        depth = max([-d.contact[i].dist for i in range(d.ncon) if env.obj_geom in (d.contact[i].geom1, d.contact[i].geom2)] + [0.0])
        q = d.qpos[3:7]; tilt = 2 * np.degrees(np.arccos(min(1, abs(q[0]))))
        rows.append({"k": k, "z_mm": float(d.qpos[2] / A.MM), "xy_mm": (d.qpos[0:2] / A.MM).round(2).tolist(), "tilt_deg": float(tilt), "w_rad_s": float(np.linalg.norm(d.qvel[3:6])),
                     "v_mm_s": float(np.linalg.norm(d.qvel[0:3]) / A.MM), "depth_mm": float(depth / A.MM), "ncon": int(d.ncon), "Fz_N": float(f[2]), "tau": tau.round(4).tolist()})
    out = {"pad": a.pad, "world": w, "gpu_failure_step": K, "actions": seq.tolist(), "start": s0.tolist(), "cpu_replay": rows}
    Path(a.out).write_text(json.dumps(out, indent=1))
    for r in rows[max(0, K - 6):]:
        print(r)


if __name__ == "__main__":
    main()
