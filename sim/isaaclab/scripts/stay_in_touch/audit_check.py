# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch, Phase I: the independent penetration check on a raw audit (audit_walk.py without --online), classified
by paper-iros/penetration_spec.md v1.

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

PAD_THICK_MM = 3.0  # the walk hand O's pads (h3to7_h0: 3 mm)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("raw", type=Path)
    ap.add_argument("--eps_pad", type=float, default=1.0)
    ap.add_argument("--eps_rigid", type=float, default=0.2)
    args = ap.parse_args()
    z = np.load(args.raw, allow_pickle=True)
    body_q, obj = z["body_q"], z["obj_pose"]  # (T, nbodies, 7) xyz + quat xyzw; (T, n, 7)
    env_body, stf = z["env_shape_body"], z["shape_tf"]  # (n, K), (K, 7)
    local = list(z["local_points"])
    labels = [str(s).split("Robot/")[-1] for s in z["shape_labels"]]
    alive = z["alive"]
    radius, length = float(z["radius"]), float(z["length"])
    T, n = obj.shape[0], obj.shape[1]
    K = len(labels)
    depth = np.zeros((T, n, K), np.float32)
    for k in range(K):
        Ls = Rotation.from_quat(stf[k, 3:]).apply(local[k]) + stf[k, :3]  # in the body frame
        ext = np.linalg.norm(Ls, axis=1).max()
        for e in range(n):
            bq = body_q[:, env_body[e, k]]  # (T, 7)
            near = np.linalg.norm(bq[:, :3] - obj[:, e, :3], axis=1) < ext + radius + length / 2
            near &= alive[:, e]
            for t in np.nonzero(near)[0]:
                P = Rotation.from_quat(bq[t, 3:]).apply(Ls) + bq[t, :3]
                Rc = Rotation.from_quat(obj[t, e, 3:]).as_matrix()
                sd = cylinder_sdf(P, obj[t, e, :3], Rc, radius, length / 2, axis=1)
                depth[t, e, k] = max(0.0, -sd.min()) * 1e3
    is_pad = np.array([lab.endswith("_pad") for lab in labels])
    cls = np.zeros((T, n), np.int8)
    worst = depth.max(2)
    pad_d = np.where(is_pad[None, None], depth, 0).max(2)
    rig_d = np.where(~is_pad[None, None], depth, 0).max(2)
    cls[(pad_d > 0) | (rig_d > 0)] = 1
    cls[(rig_d > 0) & (rig_d <= args.eps_rigid)] = np.maximum(cls[(rig_d > 0) & (rig_d <= args.eps_rigid)], 2)
    cls[pad_d > args.eps_pad] = 3
    cls[(pad_d > PAD_THICK_MM) | (rig_d > args.eps_rigid)] = 4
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
    np.savez_compressed(out, depth=depth, cls=cls, labels=np.array(labels), alive=al,
                        meta=json.dumps({"spec": "v1", "eps_pad": args.eps_pad, "eps_rigid": args.eps_rigid}))
    print(f"  wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
