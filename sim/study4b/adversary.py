"""SiT Study 4B: adversarial contact-failure discovery on a pad coupon (GPU, MuJoCo-Warp in the Isaac Lab env).

Scene (``scenes.coupon``, the pad from the SSoT): a free 10 mm cube (30 g) resting on the pad, gravity, the training
contact model (pad13_condim4_v1: tau 12 ms, condim 4, mu 1.3, elliptic, impratio 1000), physics 1/240 s, control
60 Hz (4 physics steps), episode 1 s. Action: a bounded wrench on the cube at its centre, |F_i| <= F_MAX (10 N per
axis, z downward only), |tau_i| <= TAU_MAX (0.05 N m): an external agent pressing and twisting the object as a finger
could, never more. Failure measure per step (no anti-failure shaping, the adversary's objective):
  intrusion = max(0, -min contact dist between the cube and pad/backing geoms) [mm] beyond ALLOW_MM (2.0 mm), and
  through = the cube's centre below the pad's mounting plane (passed through the pad).
Adversary reward per control step: intrusion_excess_mm + 10 * through - 0.02 * |F| (N): a failure reached with less
force scores higher (the lowest failure-inducing load is an observed bound, not a global minimum).

Search methods at a matched budget of environment steps:
  ``ppo``: a minimal PPO (Gaussian MLP policy on the cube's pose/velocity relative to its start; GAE; clipped);
  ``random``: uniform random wrenches each control step;
  ``scripted``: designer's stress set — constant press at F_MAX with each of 8 torque directions, and a 1-30 Hz sweep.

    cd sim/isaaclab && uv run python ../study4b/adversary.py --pad=flat --method=ppo --envs=512 --iters=60 --seed=0 --out=...
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim")); sys.path.insert(0, str(ROOT / "design"))
MM = 1e-3
F_MAX, TAU_MAX, ALLOW_MM = 10.0, 0.05, 2.0  # allowance: half the 4 mm pad, ~2x the largest FEA face indentation at 5 N (0.97 mm, S6 cube)
DECIM, T_EP = 4, 60


class Env:
    def __init__(self, pad_name, n, seed=0, tau=0.012, multiccd=False):
        import dataclasses

        import mujoco
        import mujoco_warp as mjw
        import torch
        import warp as wp

        import scenes  # noqa: F401
        from core.contact_surface import pad
        from scenes.coupon import CouponScene, ObjectSpec
        from scenes.mjcf import to_mjcf
        from scenes.physics import TRAINING
        self.torch, self.wp, self.mjw = torch, wp, mjw
        phys = dataclasses.replace(TRAINING, timeconst_s=tau, multiccd=multiccd)
        sc = CouponScene(pad=pad(pad_name), obj=ObjectSpec("box", (5 * MM,) * 3), fixture="free", obj_z=5 * MM + 0.2 * MM, physics=phys)
        self.m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(self.m); mujoco.mj_forward(self.m, d)
        for _ in range(240):  # settle on the pad
            mujoco.mj_step(self.m, d)
        self.d0 = d; self.n = n
        self.wm = mjw.put_model(self.m)
        self.wd = mjw.put_data(self.m, d, nworld=n, nconmax=256 * n // 64 + 64, njmax=1024 * n // 64 + 256)
        self.body = self.m.body("obj").id; self.obj_geom = self.m.geom("obj").id
        g = pad(pad_name).geometry; self.thick = g.thickness_mm * MM; self.half = (g.length_mm / 2 * MM, g.width_mm / 2 * MM)
        self.qpos0 = torch.tensor(d.qpos, device="cuda", dtype=torch.float32); self.qvel0 = torch.zeros(self.m.nv, device="cuda")
        self.gen = torch.Generator(device="cuda"); self.gen.manual_seed(seed)
        self.capture()

    def capture(self):
        wp = self.wp
        self.mjw.step(self.wm, self.wd); wp.synchronize()
        with wp.ScopedCapture() as cap:
            for _ in range(DECIM):
                self.mjw.step(self.wm, self.wd)
        self.graph = cap.graph

    def reset(self):
        t = self.torch
        qp = self.qpos0.repeat(self.n, 1).clone()
        qp[:, 0:2] += (t.rand(self.n, 2, device="cuda", generator=self.gen) - 0.5) * 2 * 6 * MM  # start within +-6 mm of centre
        self.wp.to_torch(self.wd.qpos).copy_(qp); self.wp.to_torch(self.wd.qvel).zero_(); self.wp.to_torch(self.wd.xfrc_applied).zero_()
        self.start = qp[:, 0:3].clone(); self.off = t.zeros(self.n, dtype=t.bool, device="cuda")
        return self.obs()

    def obs(self):
        t = self.torch
        qp = self.wp.to_torch(self.wd.qpos); qv = self.wp.to_torch(self.wd.qvel)
        return t.cat([(qp[:, 0:3] - self.start) / (5 * MM), qp[:, 3:7], qv[:, 0:3] * 10, qv[:, 3:6] * 0.1], 1)

    def failure(self):
        """Per-world intrusion beyond the allowance [mm] and pass-through flag (on the GPU)."""
        t = self.torch
        na = int(self.wd.nacon.numpy()[0])
        intr = t.zeros(self.n, device="cuda")
        if na:
            dist = self.wp.to_torch(self.wd.contact.dist)[:na]; geom = self.wp.to_torch(self.wd.contact.geom)[:na]; w = self.wp.to_torch(self.wd.contact.worldid)[:na].long()
            m = (geom == self.obj_geom).any(1)
            depth = t.clamp(-dist[m], min=0) / MM
            intr = intr.scatter_reduce(0, w[m], depth, reduce="amax", include_self=True)
        qp = self.wp.to_torch(self.wd.qpos)
        # off the pad (pushed over its edge): a legitimate outcome, not a contact failure -> latched and excluded
        self.off = self.off | (qp[:, 0].abs() > self.half[0]) | (qp[:, 1].abs() > self.half[1])
        through = ((qp[:, 2] < -self.thick) & ~self.off).float()
        exc = t.where(self.off, t.zeros_like(intr), t.clamp(intr - ALLOW_MM, min=0))
        return exc, through, t.where(self.off, t.zeros_like(intr), intr)

    def step(self, a):
        """a in [-1, 1]^6 -> wrench; returns obs, reward, (intrusion_excess, through, raw intrusion, |F|)."""
        t = self.torch
        a = a.clamp(-1, 1)
        f = a[:, :3] * F_MAX; f[:, 2] = -(a[:, 2] + 1) / 2 * F_MAX  # z: downward only, 0..F_MAX
        tau = a[:, 3:6] * TAU_MAX
        x = self.wp.to_torch(self.wd.xfrc_applied); x.zero_(); x[:, self.body, 0:3] = f; x[:, self.body, 3:6] = tau
        self.wp.capture_launch(self.graph)
        exc, thr, intr = self.failure()
        fn = f.norm(dim=1)
        r = exc + 10 * thr - 0.02 * fn
        return self.obs(), r, (exc, thr, intr, fn)


def rollout(env, act_fn, steps=T_EP):
    """One episode in every world; per-world max intrusion, any pass-through, force at the first failure."""
    t = env.torch
    o = env.reset(); mx = t.zeros(env.n, device="cuda"); thr = t.zeros(env.n, device="cuda"); f_at = t.full((env.n,), float("nan"), device="cuda")
    for k in range(steps):
        a = act_fn(o, k)
        o, r, (exc, th, intr, fn) = env.step(a)
        first = ((exc > 0) | (th > 0)) & t.isnan(f_at)
        f_at[first] = fn[first]
        mx = t.maximum(mx, intr); thr = t.maximum(thr, th)
    return mx, thr, f_at, env.off.clone()


def summarize(mx, thr, f_at, off=None):
    fail = (mx > ALLOW_MM) | (thr > 0)
    return {"episodes": int(mx.numel()), "failures": int(fail.sum()), "through": int((thr > 0).sum()), "off_pad": int(off.sum()) if off is not None else None,
            "max_intrusion_mm": float(mx.max()), "p95_intrusion_mm": float(mx.quantile(0.95)),
            "min_force_at_failure_N": float(np.nanmin(f_at.cpu().numpy())) if fail.any() else None}


def run_ppo(env, iters, seed, log):
    import torch
    import torch.nn as nn
    torch.manual_seed(seed)
    pi = nn.Sequential(nn.Linear(13, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, 6)).cuda()
    vf = nn.Sequential(nn.Linear(13, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, 1)).cuda()
    logstd = nn.Parameter(torch.full((6,), -0.5, device="cuda"))
    opt = torch.optim.Adam(list(pi.parameters()) + list(vf.parameters()) + [logstd], lr=3e-4)
    hist = []; first_fail_steps = None; steps_done = 0
    for it in range(iters):
        O, A, LP, R, V = [], [], [], [], []
        o = env.reset(); mx = torch.zeros(env.n, device="cuda"); thr = torch.zeros(env.n, device="cuda"); f_at = torch.full((env.n,), float("nan"), device="cuda")
        for k in range(T_EP):
            with torch.no_grad():
                mu = pi(o); dist = torch.distributions.Normal(mu, logstd.exp()); a = dist.sample()
                O.append(o); A.append(a); LP.append(dist.log_prob(a).sum(1)); V.append(vf(o).squeeze(1))
            o, r, (exc, th, intr, fn) = env.step(torch.tanh(a))
            R.append(r); first = ((exc > 0) | (th > 0)) & torch.isnan(f_at); f_at[first] = fn[first]
            mx = torch.maximum(mx, intr); thr = torch.maximum(thr, th)
        steps_done += env.n * T_EP * DECIM
        s = summarize(mx, thr, f_at, env.off); s["iter"] = it; s["env_steps"] = steps_done; s["mean_return"] = float(torch.stack(R).sum(0).mean())
        hist.append(s)
        if s["failures"] and first_fail_steps is None:
            first_fail_steps = steps_done
        if it % 5 == 0:
            print(json.dumps(s), flush=True)
        # GAE and PPO update
        Rt = torch.stack(R); Vt = torch.stack(V); adv = torch.zeros_like(Rt); last = torch.zeros(env.n, device="cuda")
        for k in reversed(range(T_EP)):
            nv = Vt[k + 1] if k + 1 < T_EP else torch.zeros(env.n, device="cuda")
            delta = Rt[k] + 0.99 * nv - Vt[k]; last = delta + 0.99 * 0.95 * last; adv[k] = last
        ret = adv + Vt; Ot = torch.cat(O); At = torch.cat(A); LPt = torch.cat(LP); advf = adv.flatten(); advf = (advf - advf.mean()) / (advf.std() + 1e-8); retf = ret.flatten()
        for _ in range(4):
            idx = torch.randperm(Ot.shape[0], device="cuda")
            for b in idx.split(Ot.shape[0] // 4):
                dist = torch.distributions.Normal(pi(Ot[b]), logstd.exp()); lp = dist.log_prob(At[b]).sum(1); ratio = (lp - LPt[b]).exp()
                l = -torch.min(ratio * advf[b], ratio.clamp(0.8, 1.2) * advf[b]).mean() + 0.5 * (vf(Ot[b]).squeeze(1) - retf[b]).pow(2).mean() - 0.001 * dist.entropy().sum(1).mean()
                opt.zero_grad(); l.backward(); nn.utils.clip_grad_norm_(list(pi.parameters()) + list(vf.parameters()), 1.0); opt.step()
    return hist, first_fail_steps, {"pi": pi.state_dict(), "logstd": logstd.detach().cpu()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pad", default="flat"); ap.add_argument("--method", default="ppo"); ap.add_argument("--envs", type=int, default=512)
    ap.add_argument("--iters", type=int, default=60); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--tau", type=float, default=0.012)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    import torch
    t0 = time.time(); env = Env(a.pad, a.envs, a.seed, a.tau)
    budget = a.iters * a.envs * T_EP * DECIM
    if a.method == "ppo":
        hist, first, state = run_ppo(env, a.iters, a.seed, print)
        torch.save(state, Path(a.out).with_suffix(".pt"))
        res = {"history": hist, "first_failure_env_steps": first, "final": hist[-1]}
    else:
        hist = []; first = None; done = 0
        for it in range(a.iters):
            if a.method == "random":
                fn = lambda o, k: torch.rand(env.n, 6, device="cuda", generator=env.gen) * 2 - 1
            else:  # scripted: per world one of 8 torque directions at full press, half the worlds a sinusoidal sweep
                w = torch.arange(env.n, device="cuda"); dirs = torch.tensor([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], device="cuda", dtype=torch.float32)
                freq = 1 + (w % 30).float()
                def fn(o, k, w=w, dirs=dirs, freq=freq, it=it):
                    a_ = torch.zeros(env.n, 6, device="cuda"); a_[:, 2] = 1.0; a_[:, 3:6] = dirs[(w + it) % 8]
                    sweep = w % 2 == 1; a_[sweep, 0] = torch.sin(2 * np.pi * freq[sweep] * k / 60); a_[sweep, 2] = torch.sin(2 * np.pi * freq[sweep] * k / 60)
                    return a_
            mx, thr, f_at, off = rollout(env, fn)
            done += env.n * T_EP * DECIM; s = summarize(mx, thr, f_at, off); s["iter"] = it; s["env_steps"] = done; hist.append(s)
            if s["failures"] and first is None:
                first = done
        res = {"history": hist, "first_failure_env_steps": first, "final": hist[-1]}
    best = max(h["max_intrusion_mm"] for h in res["history"])
    res.update({"pad": a.pad, "method": a.method, "envs": a.envs, "iters": a.iters, "seed": a.seed, "tau_s": a.tau, "budget_env_steps": budget,
                "max_intrusion_over_run_mm": best, "total_failures": int(sum(h["failures"] for h in res["history"])),
                "total_through": int(sum(h["through"] for h in res["history"])), "wall_s": time.time() - t0,
                "limits": {"F_MAX_N": F_MAX, "TAU_MAX_Nm": TAU_MAX, "allowance_mm": ALLOW_MM}})
    Path(a.out).parent.mkdir(parents=True, exist_ok=True); Path(a.out).write_text(json.dumps(res, indent=1))
    print("DONE", json.dumps({k: res[k] for k in ("pad", "method", "seed", "first_failure_env_steps", "max_intrusion_over_run_mm", "total_failures", "total_through", "wall_s")}))


if __name__ == "__main__":
    main()
