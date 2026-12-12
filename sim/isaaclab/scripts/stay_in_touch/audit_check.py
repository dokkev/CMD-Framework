# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch, Phase I: the independent penetration check on a raw audit (audit_walk.py without --online), classified
by report/SiT/penetration_spec.md v1.

For every recorded step and environment, every hand collision shape's surface points (posed by the recorded body
transform) are tested against the cylinder's analytic signed distance (axis y, Isaac Lab's spawn); the deepest overlap
per shape is kept. Pads (labels ending in ``_pad``) are compliant up to eps_pad, deeper than their thickness is rigid
intrusion; every other shape is rigid (eps_rigid). Writes per-(step, env) worst overlap, its shape and class, and prints
the summary by shape and class.

    uv run python scripts/stay_in_touch/audit_check.py logs/stay_in_touch/audit_walk_O_s20_raw.npz
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_walk import cylinder_sdf  # noqa: E402

MAX_POINTS = 3000
EDGE_MM = 3.0
PAD_THICK_MM = 3.0  # the walk hand O's pads (h3to7_h0: 3 mm)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("raw", type=Path)
    ap.add_argument("--eps_pad", type=float, default=1.0)
    ap.add_argument("--eps_rigid", type=float, default=0.2)
    ap.add_argument("--pad_thick_mm", type=float, default=PAD_THICK_MM, help="pad thickness (CoDe v1 hands: 4 mm)")
    args = ap.parse_args()
    z = np.load(args.raw, allow_pickle=True)
    body_q, obj = z["body_q"], z["obj_pose"]  # (T, nbodies, 7) xyz + quat xyzw; (T, n, 7)
    env_body, stf = z["env_shape_body"], z["shape_tf"]  # (n, K), (K, 7)
    local = list(z["local_points"])
    labels = [str(s).split("Robot/")[-1] for s in z["shape_labels"]]
    alive = z["alive"]
    radius, length = float(z["radius"]), float(z["length"])
    bar = bool(z["bar"]) if "bar" in z.files else False
    capsule = bool(z["capsule"]) if "capsule" in z.files else False
    T, n = obj.shape[0], obj.shape[1]
    K = len(labels)
    depth = np.zeros((T, n, K), np.float32)
    where = np.zeros((T, n, K, 3), np.float32)
    body_pts = []
    for k in range(K):
        Ls = Rotation.from_quat(stf[k, 3:]).apply(local[k]) + stf[k, :3]  # in the body frame
        ext = np.linalg.norm(Ls, axis=1).max()
        body_pts.append(Ls)
        if len(Ls) > MAX_POINTS:  # thin the samples (a face's depth error ~ spacing^2 / 8 R: microns)
            Ls = Ls[np.random.default_rng(k).choice(len(Ls), MAX_POINTS, replace=False)]
        for e in range(n):
            bq = body_q[:, env_body[e, k]]  # (T, 7)
            near = np.linalg.norm(bq[:, :3] - obj[:, e, :3], axis=1) < ext + 1.5 * radius + length / 2
            near &= alive[:, e]
            ts = np.nonzero(near)[0]
            for c0 in range(0, len(ts), 64):
                tt = ts[c0:c0 + 64]
                # the shape's points in the cylinder's frame, all frames at once: R_c^T (R_b p + t_b - c)
                Rb = Rotation.from_quat(bq[tt, 3:]).as_matrix()
                Rc = Rotation.from_quat(obj[tt, e, 3:]).as_matrix()
                M = np.einsum("mji,mjk->mik", Rc, Rb)
                off = np.einsum("mji,mj->mi", Rc, bq[tt, :3] - obj[tt, e, :3])
                Q = np.einsum("mik,nk->mni", M, Ls) + off[:, None]
                if bar:  # a square bar: side 2 radius, length along y
                    d = np.abs(Q) - np.array([radius, length / 2, radius])
                    sd = np.linalg.norm(np.maximum(d, 0), axis=-1) + np.minimum(d.max(-1), 0)
                elif capsule:  # hemispherical ends: ``length`` is the cylindrical part
                    ax = np.clip(Q[..., 1], -length / 2, length / 2)
                    sd = np.sqrt(Q[..., 0] ** 2 + (Q[..., 1] - ax) ** 2 + Q[..., 2] ** 2) - radius
                elif length > 0:
                    dr = np.linalg.norm(Q[..., [0, 2]], axis=-1) - radius
                    dz = np.abs(Q[..., 1]) - length / 2
                    sd = np.hypot(np.maximum(dr, 0), np.maximum(dz, 0)) + np.minimum(np.maximum(dr, dz), 0)
                else:  # a ball (Stay in Touch ball rolling): length 0
                    sd = np.linalg.norm(Q, axis=-1) - radius
                depth[tt, e, k] = np.maximum(0.0, -sd.min(1)) * 1e3
                where[tt, e, k] = Ls[sd.argmin(1)]  # the deepest point, in the shape's body frame
    is_pad = np.array([lab.endswith("_pad") for lab in labels])
    cls = np.zeros((T, n), np.int8)
    worst = depth.max(2)
    pad_d = np.where(is_pad[None, None], depth, 0).max(2)
    rig_d = np.where(~is_pad[None, None], depth, 0).max(2)
    cls[(pad_d > 0) | (rig_d > 0)] = 1
    cls[(rig_d > 0) & (rig_d <= args.eps_rigid)] = np.maximum(cls[(rig_d > 0) & (rig_d <= args.eps_rigid)], 2)
    cls[pad_d > args.eps_pad] = 3
    cls[(pad_d > args.pad_thick_mm) | (rig_d > args.eps_rigid)] = 4
    cls[worst > radius * 1e3] = 5
    al = alive
    print(f"{args.raw.name}: {al.sum()} live steps x envs; eps_pad {args.eps_pad}, eps_rigid {args.eps_rigid} mm")
    for c in range(6):
        print(f"  C{c}: {100 * ((cls == c) & al).sum() / al.sum():6.2f}% of steps")
    ep_bad = ((cls >= 3) & al).any(0)
    print(f"  episodes with an unacceptable step (C3+): {ep_bad.sum()}/{n}")
    print("  by shape (steps with overlap > 0; p50 / p99 / max mm; steps over eps):")
    for k in np.argsort(-(depth > 0).sum((0, 1))):
        dk = depth[:, :, k][al]
        if (dk > 0).sum() == 0:
            continue
        eps = args.eps_pad if is_pad[k] else args.eps_rigid
        pos = dk[dk > 0]
        print(f"    {labels[k]:45s} {pos.size:6d}  {np.median(pos):5.2f} / {np.percentile(pos, 99):5.2f} / {pos.max():5.2f}"
              f"  over {int((dk > eps).sum())}")
    out = args.raw.with_name(args.raw.stem + "_check.npz")
    # pads: is the deepest point within EDGE_MM of the pad's ends along its long axis (the finger), or on the face?
    edge_share = {}
    for k in np.nonzero(is_pad)[0]:
        L = body_pts[k]
        c0 = L.mean(0)
        u, sv, vt = np.linalg.svd(L - c0, full_matrices=False)
        ax = vt[0]
        lo, hi = ((L - c0) @ ax).min(), ((L - c0) @ ax).max()
        s_ = (where[:, :, k] - c0) @ ax
        over = (depth[:, :, k] > args.eps_pad) & al
        near = np.minimum(s_ - lo, hi - s_) < EDGE_MM * 1e-3
        edge_share[labels[k]] = (int(over.sum()), int((over & near).sum()), float((hi - lo) * 1e3))
    print(f"  pad violations (> eps_pad) within {EDGE_MM} mm of a pad end:")
    tot = [0, 0]
    for lab, (a_, b_, ln) in edge_share.items():
        tot[0] += a_
        tot[1] += b_
        print(f"    {lab:40s} {b_:6d} / {a_:6d}  (pad length {ln:.1f} mm)")
    print(f"    all pads: {100 * tot[1] / max(tot[0], 1):.1f}% of pad violations at an end zone")
    np.savez_compressed(out, depth=depth, cls=cls, where=where, labels=np.array(labels), alive=al,
                        meta=json.dumps({"spec": "v1", "eps_pad": args.eps_pad, "eps_rigid": args.eps_rigid}))
    print(f"  wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
