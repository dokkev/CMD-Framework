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

## Study 5 probe — why does the S6 hand walk less? Rolling resistance (03:40-04:15)

Scripted walk controller (no learning; `contact_usage.py --scripted`, 64 envs, 300 control steps): V1EC walks the
cylinder 75.5 mm, V1S6 1.1 mm (Fn p99 121.8 vs 0.6 N). The controller rolls the cylinder along the pads; on the S6
pads it does not move. Study 2's roll test gives the mechanism's scale: rolling a cylinder at 20 mm/s, the point
contact on smooth pads needs ~0.002 N (no rolling resistance), S6 0.028-0.056 N, and Drake hydroelastic 0.024-0.135 N
on smooth pads and 0.08-0.2 N on S6 (`study2_roll_wrench.json`, Fx mean at 1 and 2 N).

Probe (`CODE_CONTACT_ROLLING`, `contact_model.py`: rolling friction on pad and object shapes, condim 6; 0 = training
model). Data `report/SiT/data/study4a/usageS_*`, `eval_*_roll*.json`.

| Hand | Rolling friction [m] | Scripted walk [mm] | Trained policy (seed 20, 512 envs): walked [mm], dropped |
|---|---|---|---|
| V1EC | 0 (training) | 75.5 | 718, 0.020 |
| V1EC | 3e-4 | 1.9 | 478, 0.004 |
| V1EC | 1e-3 | 1.7 | – |
| V1S6 | 0 (training) | 1.1 | 412, 0.104 |
| V1S6 | 3e-4 | 1.2 | 138, 0.107 |
| V1S6 | 1e-3 | 1.3 | – |

(A rolling friction of ~9e-4 m reproduces Drake hydroelastic's rolling resistance on C at 1-2 N for a 15 mm
cylinder.) Readings: the scripted walk on the smooth C pads depends on the point contact's absent rolling resistance —
3e-4 m of rolling friction stops it, as the S6 bumps do. The trained policies also lose distance with rolling
friction (C -33 %, S6 -66 %). Interpretation (not established, one seed): the walk's simulated success rests partly on
a representation property (frictionless rolling of a point contact on a smooth face) that a distributed contact does
not have; the S6 surface introduces rolling resistance by its geometry. This makes "S6 walks less" ambiguous between a
worse morphology and a less forgiving (more realistic) contact. A task-level reality check (hydroelastic or a physical
pad) is needed to decide.

Caveat on "realistic" rolling resistance: an elastic layer without dissipation has no steady rolling resistance; an
elastomer pad's comes from its hysteresis, and Drake's from its Hunt-Crossley dissipation, so the hydroelastic numbers
above are model-dependent. The static FEA cannot settle it. What is model-independent: the point contact on a smooth
pad has none, and the walk's success depends on that.

## Study 5 — counterfactual contact stiffness (`run_s5_counterfactual.sh`; 1,024 envs, eval seed 94000)

Trained policies evaluated, without retraining, with the training contact model's solref time constant changed:

| Policy | tau 8 ms: walked mm, dropped | 12 ms (training) | 20 ms |
|---|---|---|---|
| V1EC (2048 envs, seed 20) | 624, 0.188 | 731, 0.014 | 577, 0.094 |
| V1S6 (4096 envs, seed 20) | 333, 0.196 | 419, 0.082 | 151, 0.346 |

Both policies are tuned to the training stiffness; the S6 policy is far more sensitive to a softer contact (distance
-64 %, drops 35 % at 20 ms vs C -21 %, 9 %). One seed per hand; the stiffness here is a numerical parameter, not the
pad's material, so this measures the policy's dependence on the simulator setting.

## Pilot 2 — multi-CCD hands in the task (2048 envs x 200 iterations, seed 20; 4096 envs do not fit with multi-CCD)

| Hand | Walked mm (94000 / 95000) | Dropped | Fn p99 [N] | Pad penetration p99 [mm] | Audit C3 / C4 (% of steps) | Violations at an end zone |
|---|---|---|---|---|---|---|
| V1EC, multi-CCD off | 733 / 737 | 0.012 / 0.010 | 66.8 | 2.79 | 29.3 / 4.3 | 29.1 % |
| V1EC, multi-CCD on | 639 / 649 | 0.063 / 0.044 | 54.7 | 3.02 | 34.2 / 7.4 | 31.7 % |
| V1EFR, multi-CCD on | 664 / 667 | 0.029 / 0.031 | 32.8 | 2.41 | 41.1 / 8.0 | 37.6 % |

Observation (one seed): multi-CCD, which halves C's and F's static wrench error on the coupon (Study 2 E1), does not
lower the walk's audit violations (C3 + C4 rise from 33.6 to 41.6 % on C and reach 49.1 % on F) and costs ~12 % of the
walked distance, at 2048 envs because it does not fit 4096 (E6). Static wrench fidelity and task-level contact
validity did not move together.

Check (04:50): Drake's rolling resistance does not change with its Hunt-Crossley dissipation (0, 1, 5 s/m: flat
0.0668, C 0.1346, S6 0.1946 N at 2 N, identical; `scenes/drake_pad.py` `SIT_DRAKE_HC_DISSIPATION`), so under SAP it is
not a material dissipation parameter — most likely the discrete solver's own dissipation. The hydroelastic numbers are
therefore not evidence of a physical rolling resistance. What stands: the point contact on a smooth pad has none; a
real elastomer pad has some through hysteresis, of a size that needs material data.

## Second seed (21; 4096 envs x 200 iterations)

| Hand | Seed | Walked mm (94000 / 95000) | Dropped | Mean reward every 25 it. |
|---|---|---|---|---|
| V1S6 | 20 | 416 / 400 | 0.086 / 0.087 | -1.3, 6.0, 21.4, 32.7, 34.8, 46.5, 58.5, 69.7 |
| V1S6 | 21 | 420 / 432 | 0.185 / 0.178 | -1.9, 4.2, 13.0, 30.4, 39.7, 44.1, 50.5, 60.7 |
| V1EC | 20 | 715 / 720 | 0.023 / 0.018 | -3.4, 7.7, 23.1, 37.1, 56.9, 73.0, 92.6, 105.0 |
| V1EC | 21 | 711 / 710 | 0.023 / 0.028 | -3.9, 10.5, 28.4, 38.9, 54.1, 72.6, 88.5, 96.7 |

Across two seeds the gap is consistent: the C hand walks ~715 mm with ~2 % drops, the S6 hand ~417 mm with 9-18 %
drops; the learning curves separate after iteration ~75 in both seeds.

Queued: V1EC trained and evaluated with 0.3 mm rolling friction (tag V1ECm0s30, `CODE_CONTACT_ROLLING=0.0003`): if the C
hand then walks like the S6 hand, rolling resistance explains most of the gap.

## Discriminating test — the C hand trained and evaluated with rolling friction (tag V1ECm0s30, seed 30)

`CODE_CONTACT_ROLLING=0.0003` during training and evaluation, otherwise as the 4096 x 200 runs:

| Hand | Contact | Walked mm (94000 / 95000) | Dropped | Mean reward every 25 it. |
|---|---|---|---|---|
| V1EC (seeds 20, 21) | training model | 715 / 720, 711 / 710 | 0.018-0.028 | ... 105.0 / 96.7 at 175 |
| V1EC (seed 30) | + 0.3 mm rolling friction | 590 / 588 | 0.039 / 0.047 | -2.7, 3.5, 15.9, 29.4, 39.9, 46.3, 65.6, 72.1 |
| V1S6 (seeds 20, 21) | training model | 416 / 400, 420 / 432 | 0.086-0.185 | ... 69.7 / 60.7 at 175 |

Reading: rolling resistance alone slows the C hand's learning to the S6 hand's curve and costs ~18 % of its distance
(715 -> 589 mm, ~40 % of the C-S6 gap); the rest of the gap (589 vs ~417 mm) and S6's higher drop rate (9-18 % vs 4 %)
come from other properties of the S6 hand (candidates: features catching the cylinder, the end-zone contacts of
Pilot 1). Limits: one seed for the rolling-friction run; the rolling coefficient is a probe value, not a material.


## Third seed (22) and the three-seed summary

| Hand | Seed 20 | Seed 21 | Seed 22 | Mean walked [mm] | Drops |
|---|---|---|---|---|---|
| V1EC (C) | 718 | 711 | 743 | 724 | 0.8-2.8 % |
| V1S6 (S6) | 408 | 426 | 477 | 437 | 8.6-18.5 % |

(walked = mean of the two evaluation seeds per training seed.) The gap holds over three training seeds.
