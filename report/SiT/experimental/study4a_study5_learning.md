# SiT Studies 4A / 5 — ordinary task training: reliability observed and manipulation utility (experimental record)

Started 2026-12-12 02:25. Task `CoDe-Finger-Walk-<hand>` unchanged (reward, observations, PPO; Isaac Lab, Newton
1.6.1 / MuJoCo-Warp 3.12, training contact model, V1S6 with the D2 2 mm sphere-pad gap). Driver
`sim/isaaclab/scripts/stay_in_touch/run_s3_pilot.sh` (train, 2 x 1,024-env evaluation, 64-env penetration audit and
contact usage). One seed (20) per hand: a pilot, not a comparison with confidence intervals.

## Pilot 1 — V1S6 (S6 pads, multi-CCD off) vs V1EC (C pads, off; S3-1)

| Hand | Envs x iterations | Walked mm (seed 94000 / 95000) | Dropped | Slip > 5 mm/s (touching) | Fn p99 [N] | Pad penetration p50 / p99 [mm] | Spin p99 [rad/s] | Audit C3 / C4 (% of steps) | Pad violations at a pad's end zone |
|---|---|---|---|---|---|---|---|---|---|
| V1EC | 2048 x 200 | 733 / 737 | 0.012 / 0.010 | 0.30 | 66.8 | 0.099 / 2.79 | 14.2 | 29.3 / 4.3 | 29.1 % |
| V1EC (S3-1, matched envs) | 4096 x 200 | 715 / 720 | 0.023 / 0.018 | 0.28 | 33.9 | 0.096 / 2.19 | 14.0 | 34.8 / 5.9 (S3-2) | not computed |
| V1S6 | 4096 x 200 | 416 / 400 | 0.086 / 0.087 | 0.26 | 45.6 | 0.053 / 2.50 | 13.5 | 29.6 / 6.4 | 84.4 % |

Learning curve (mean reward, every 25 iterations): V1EC (2048) -2.7, 13.6, 39.3, 58.0, 85.0, 100.1, 112.7, 120.1;
V1EC (4096, matched) -3.4, 7.7, 23.1, 37.1, 56.9, 73.0, 92.6, 105.0; V1S6 (4096) -1.3, 6.0, 21.4, 32.7, 34.8, 46.5, 58.5,
69.7 — the same up to iteration 75, then S6 falls behind. Wall clock: V1EC 27 min; V1S6 56 min (shared with the Study 4B search on the
same GPU, so not a cost measurement).

Observations (one seed): at matched envs and iterations the S6 hand's walk reaches 57 % of the C hand's distance and
drops the object ~4x as often; its learning curve matches C's to iteration 75 and then flattens. Its contact
statistics are not better than the matched C hand's (Fn p99 45.6 vs 33.9 N, penetration p99 2.50 vs 2.19 mm), but its violations sit at the pads' end zones
(84 % vs 29 %) — the edge region where Study 4B located the expulsion failure (U1). Not established: whether this is
the morphology, the 2 mm sphere gap, or seed variance. Next: a second seed for both hands; the end-zone violations
replayed in a coupon.

Data: `report/SiT/data/study4a/` (evaluations, usage, audit summaries); checkpoints under
`sim/isaaclab/logs/rsl_rl/stay_in_touch_s3pilot/` (V1S6: 2026-12-12_02-25-07_..._V1S6m0s20_seg1/model_199.pt).
