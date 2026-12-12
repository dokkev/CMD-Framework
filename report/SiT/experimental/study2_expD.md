# SiT Study 2 — Experiment D: bump_s6 in the full hand (experimental record)

2026-12-11. Hand V1S6: V1E's base (as V1W) with every pad and bridge face as a bump_s6 array — staggered sphere bumps,
pitch 6 mm, R 1.5 mm, relief 0.8 mm, layout from the geometry SSoT (`bump_centres`), 114 spheres (22 per proximal pad,
16 per distal pad), each pad box kept as the base with its face raised by the relief
(`sim/isaaclab/scripts/stay_in_touch/make_v1_hand.py::bumps`; sphere primitives authored by the hand builder,
`assets/builders.py`). Regenerating V1W from the same base reproduces the stored V1W file exactly. Isaac Lab
environment (Newton 1.6.1, MuJoCo-Warp 3.12), training contact model, multi-CCD off. Driver
`sim/isaaclab/scripts/stay_in_touch/run_expD.sh`; data `report/SiT/data/study2_expD/`. No training.

**Runtime model.** ngeom 166: 114 `mjGEOM_SPHERE` pad geoms (R 1.5 mm) and 22 mesh pads (bases, tip pads);
disableflags 524288 (multi-CCD off); sphere pads solref (0.012, 1), friction (1.3, 0.003, 1e-4), condim 4.

**Contact buffer** (scripted walk, 64 envs, 300 steps, default buffers): contacts reported per env median 255,
p99 297, max 297 against a per-world share of 256 (over the share in
39% of env-steps; the pooled buffer did not overflow); force-bearing per env median
5, max 9. The candidates are spheres within the training model's 10 mm gap. Buffers
sized as V1W's (nconmax 600, njmax 2600) in `env_cfg.py`.

**Training memory** (5 iterations, peak): sized buffers 2,048 envs 15,212 MiB, 3,072 and 4,096 out of memory; default
buffers 4,096 envs 13,634 MiB (V1EC multi-CCD off at 4,096: 13,641 MiB; V1W at 2,048: 15,633 MiB).

**Rollouts of the existing C-face walk policy (S3-1), zero-shot:** walked 74 mm, dropped 0.059 (1,024 envs);
contact usage (64 envs): slip > 5 mm/s in 11% of touching steps, normal force p99 0.4 N,
pad penetration p99 2.51 mm, spin p99 10.1 rad/s, rigid contacts 0%.
Audit (4 mm pads): C0 0.45%, C1 75.66%, C3 22.32%, C4 1.56%; 58/64 episodes with a C3+ step. Scripted walk: walked
1 mm, pad penetration p99 0.76 mm. The policy does not transfer to V1S6 (as to W, S3-2), so its rollouts
are a different motion from V1EC's and their audit classes are not compared.


## D2 — the sphere pads' contact gap

Newton gives every shape a 10 mm contact gap (MuJoCo-Warp `geom_gap`; margin 0), so every bump within 10 mm of an object
is a candidate contact. A switch in the contact model sets the sphere pads' gap only (`CODE_SPHERE_PAD_GAP`,
`contact_model.py`; other shapes keep 10 mm). Scripted walk, 64 envs, default buffers (per-world share 256):

| Sphere-pad gap | Candidates per env, median / p99 / max | Force-bearing per env, median / max | Over the share | Pooled overflow |
|---|---|---|---|---|
| 10 mm (default) | 255 / 297 / 297 | 5 / 9 | 39% of env-steps | 0 |
| 2 mm | 196 / 221 / 221 | 5 / 8 | 0% | 0 |
| 0.5 mm | 188 / 218 / 220 | 5 / 7 | 0% | 0 |

At 2 mm with default buffers: training memory at 4,096 envs 13,637 MiB (passed; the C hand 13,641). The C-face policy's
rollouts are unchanged by the gap (10 mm -> 2 mm: walked 74 -> 79 mm, dropped 0.059 -> 0.062, pad penetration p50 / p99
0.033 / 2.51 -> 0.033 / 2.53 mm, spin p99 10.1 -> 10.0 rad/s, force-bearing pad contacts median 4 -> 4). Data
`hand_buffer_V1S6_gap*.json`, `eval_V1S6_gap2mm.json`, `usage_V1S6_gap2mm.json`. The 2 mm sphere-pad gap is now the
default (only sphere pads, which no earlier hand has); buffers are enlarged only if a gap above 5 mm is requested.
