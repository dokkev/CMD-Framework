# SiT Study 2 — Experiment G: tuned hydroelastic vs physical morphology (experimental record)

2026-12-12 (night). Reviewer question: could tuning hydroelastic contact give the fidelity, reliability and cost that
S6 gets from point contact? A limited sweep of what Newton 1.9 exposes, not a hydroelastic optimization.
G1 ran on the GPU in parallel with the FEA (researcher's permission, 00:00).

## G0 — can Newton's hydroelastic be calibrated to the FEA's compliance? (blocker)

Target: the FEA R10 sphere at 5 N (F pad: 1.01 mm). `expG_newton_hydro.sphere_depth` (one world, z-only joint,
4 substeps). kh 1e9: 0.14–0.22 mm; kh 1e8 and 1e7: the sphere does not settle — its depth grows 0.03–0.04 mm/s for
12.5 s simulated (0.37 -> 0.70 mm at kh 1e7), at the same rate for kh 1e7 and 1e8, SDF 64 and 128, 20 and 100 solver
iterations, with and without stiffness-proportional damping (`generate_damping`, tau 20 ms). Recovery attempts stopped
there (instruction: do not over-invest). Consequence: Newton's hydroelastic is used at its stable stiff settings
(kh 1e9, 3e9) and the FEA-calibrated hydroelastic is evaluated in Drake (G2, CPU, fidelity only).

## G1 — Newton hydroelastic settings sweep (GPU)

`sim/study2/expG_newton_hydro.py`, drivers `run_expG1.sh`, `run_expG1b.sh`; MuJoCo-Warp solver (Newton, implicitfast,
elliptic, impratio 10, 20 iterations), block 16 mm at 5 N on a z-only prismatic joint at the commanded tilt, world w
holds tilt w mod 13 (x: 0, +-0.5..4; y: 0.5..4, -1, -4); wrench of the first 13 worlds from the CONTACT_F observable
(mean of the last 30 of 150 steps); cost from 40 CUDA-graph steps; damping generated with tau 20 ms (G0). Data
`study2_expG1_newton_hydro.json` (successful runs), `study2_expG1_run_log.txt` (failures), summary
`study2_expG_summary.json` (`expG_analysis.py`). Error: tilt CoP RMS against the FEA (E0) over these 13 conditions. Valid: carries the load (|Fz/F - 1| < 0.05) and
its CoP lies under the block (|CoP| <= 8 mm); a CoP outside the block is a corrupted contact set (seen with reduced
buffers, G stage 3) and counts as failed.

| Pad | Worlds | SDF res | band [mm] | reduce | extra | substeps | kh | CoP RMS vs FEA, 5 N [mm] (valid) | world-steps/s | mempool [MiB] | contacts/world |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C | 256 | 64 | 6 | 1 | - | 4 | 1e+09 | 2.66 (13/13) | 28808 | 2580 | 51 |
| C | 256 | 32 | 1 | 1 | - | 1 | 1e+09 | 2.41 (13/13) | 110094 | 2580 | 52 |
| C | 1024 | 128 | 6 | 1 | - | 4 | 1e+09 | 2.70 (13/13) | 25353 | 10124 | 50 |
| C | 1024 | 64 | 6 | 1 | - | 4 | 1e+09 | 2.66 (13/13) | 26670 | 10121 | 51 |
| C | 1024 | 64 | 6 | 0 | - | 4 | 1e+09 | 1.25 (10/13) | 20805 | 9353 | 9834 |
| C | 1024 | 64 | 6 | 1 | - | 1 | 1e+09 | 2.33 (13/13) | 103188 | 10121 | 53 |
| C | 1024 | 64 | 6 | 1 | - | 4 | 3e+09 | 2.91 (13/13) | 24163 | 10121 | 49 |
| C | 1024 | 32 | 1 | 1 | - | 1 | 1e+09 | 2.41 (13/13) | 105934 | 10121 | 52 |
| F | 256 | 64 | 6 | 1 | - | 4 | 1e+09 | 3.38 (13/13) | 25719 | 2579 | 49 |
| F | 256 | 32 | 1 | 1 | - | 1 | 1e+09 | 2.72 (13/13) | 96283 | 2579 | 54 |
| F | 1024 | 128 | 6 | 1 | - | 4 | 1e+09 | 3.38 (13/13) | 24080 | 10120 | 50 |
| F | 1024 | 64 | 6 | 1 | - | 4 | 1e+09 | 3.38 (13/13) | 23500 | 10117 | 49 |
| F | 1024 | 64 | 6 | 0 | - | 4 | 1e+09 | 1.28 (13/13) | 21059 | 9349 | 10416 |
| F | 1024 | 64 | 6 | 1 | - | 1 | 1e+09 | 3.10 (13/13) | 97820 | 10117 | 50 |
| F | 1024 | 64 | 6 | 1 | - | 4 | 3e+09 | 3.44 (13/13) | 19461 | 10117 | 47 |
| F | 1024 | 32 | 1 | 1 | - | 1 | 1e+09 | 2.73 (13/13) | 90220 | 10117 | 53 |
| W | 13 | 64 | 6 | 1 | - | 4 | 1e+09 | 3.25 (13/13) | 3041 | 4697 | 424 |
| W | 13 | 64 | 6 | 0 | - | 4 | 1e+09 | n/a (0/13) | 3702 | 4137 | 7099 |
| W | 13 | 64 | 6 | 1 | - | 1 | 1e+09 | 2.58 (13/13) | 8605 | 4697 | 472 |
| W | 13 | 64 | 6 | 1 | - | 4 | 3e+09 | 3.48 (13/13) | 3025 | 4697 | 415 |
| W | 13 | 32 | 1 | 1 | - | 1 | 1e+09 | 3.32 (13/13) | 16691 | 3024 | 192 |
| bump_s6 | 13 | 64 | 6 | 1 | - | 4 | 1e+09 | 1.21 (11/13) | 1834 | 4538 | 351 |
| bump_s6 | 13 | 64 | 6 | 0 | - | 4 | 1e+09 | n/a (0/13) | 1636 | 3894 | 111051 |
| bump_s6 | 13 | 64 | 6 | 1 | - | 1 | 1e+09 | 0.73 (11/13) | 7184 | 4538 | 380 |
| bump_s6 | 13 | 64 | 6 | 1 | - | 4 | 3e+09 | 2.31 (11/13) | 1756 | 4538 | 329 |
| bump_s6 | 13 | 32 | 1 | 1 | - | 1 | 1e+09 | 0.80 (11/13) | 12729 | 701 | 382 |
| bump_s6 | 64 | 32 | 1 | 1 | - | 1 | 1e+09 | 3.05 (10/13) | 24493 | 2961 | 373 |
| bump_s6 | 256 | 32 | 1 | 1 | - | 1 | 1e+09 | 1.57 (11/13) | 26146 | 11646 | 372 |

Out of memory (16 GB): S6 and W at 1,024 worlds in every setting, and at 64 / 256 worlds in every setting but the
cheapest (SDF 32, band 1 mm, 1 substep); SDF 128 for S6 exceeds Warp's 32-bit array size; F and C at 4,096 worlds.
Without contact reduction S6 and W give no valid tilt (0 of 13). The same S6 setting gives 0.80 / 3.05 / 1.57 mm at
13 / 64 / 256 worlds.

Point contact on the same 13 conditions (5 N) against the FEA: S6 nominal 1.48 mm (holds the tilted rim; coupon
8.2 M world-steps/s and < 1 GB at 4,096 worlds, E6), S6 FEA-calibrated 0.35 mm (loses the rim), F + multi-CCD nominal
2.02, C + multi-CCD 2.32, W 2.21; Drake hydroelastic k 1e9 (CPU): S6 0.83, F 1.15, C 1.09, W 1.38 mm.

## G2 — Drake hydroelastic calibrated to the FEA (CPU; the hydroelastic model's fidelity ceiling)

`sim/study2/expG_drake.py`: k bisected so the R10 sphere at 5 N matches the FEA, frozen; held-out: sphere 2 / 20 N, cube
and bar at 5 N; then the S2-36 tilt with that k (`tilt_measurands.py --drake-only --drake-k`). Data
`study2_expG_drake_calibration.json`, `study2_expG_drake_tilt_calfea.json`; errors from `study2_master_tilt.json`
(regime cal_fea, reference fea). Drake's pad geometry is the collision shapes as compliant hydroelastic (S6: the
spheres; W: the hulls), as in every earlier Drake reference.

| Pad | k calibrated [Pa/m] | FEA R10 5 N depth [mm] | held-out normal RMS [mm] (n) | tilt CoP RMS vs FEA, x / y tilts [mm] | moment RMS [N mm] | indentation RMS [mm] |
|---|---|---|---|---|---|---|
| F | 1.33e+08 | 1.01 | 0.062 (4) | 0.92 / 0.73 | 4.25 | 0.023 |
| C | 1.6e+08 | 1.09 | 0.075 (4) | 0.06 / 0.43 | 2.05 | 0.028 |
| W | 1.9e+08 | 1.53 | 0.071 (4) | 0.26 / 0.19 | 1.43 | 0.108 |
| flat | 1.28e+08 | 1.01 | 0.054 (4) | 0.41 / 0.72 | 2.93 | 0.017 |
| bump_s6 | 1.58e+08 | 1.60 | 0.048 (4) | 0.55 / 0.46 | 1.57 | 0.123 |

For comparison, the point-contact configurations calibrated the same way (F5) miss the held-out normal points by
(RMS, mm): F|mccd0 1.10, C|mccd1 1.04, flat|mccd0 0.99, F|mccd1 0.98, C|mccd0 1.13, flat|mccd1 0.99, bump_s6|mccd0 1.56, bump_s6|mccd1 1.56, W|mccd0 2.94, W|mccd1 3.64, bump_s6_mesh16|mccd0 1.36, bump_s6_mesh16|mccd1 1.36. One compliance parameter carries the continuum's load scaling for hydroelastic (pressure over a
growing area) but not for a point contact. Dynamic reliability of the calibrated Drake hydroelastic: not tested.


## G stages 1-3 — sequential tuning on C and F (researcher's G specification, 2026-12-12 01:10)

`run_expG_seq.sh` (stage 1: SDF 16/32/64/128 x 1/4 substeps, band 2 mm, 64 worlds), `run_expG_seq2.sh` (stage 2:
reduction variants moment_matching / anchor_contact / off; stage 3: batch 1..1024 and buffer_fraction 0.25 / 0.5);
data `study2_expG_seq.json`, summary `study2_expG_seq_summary.json`. Acceptance fixed before the runs: tilt CoP RMS
against the FEA at or below S6 point contact's on the same 13 conditions (1.48 mm, nominal), all 13 valid, and the
reliability tests passed (stage 4).

| Pad | Worlds | SDF res | band [mm] | reduce | extra | substeps | kh | CoP RMS vs FEA, 5 N [mm] (valid) | world-steps/s | mempool [MiB] | contacts/world |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C | 1 | 32 | 2 | 1 | - | 1 | 1e+09 | 0.10 (1/1) | 3077 | 77 | 53 |
| C | 1 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 0.12 (1/1) | 2617 | 77 | 53 |
| C | 4 | 32 | 2 | 1 | - | 1 | 1e+09 | 0.10 (4/4) | 10925 | 106 | 52 |
| C | 4 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 0.08 (4/4) | 9881 | 107 | 52 |
| C | 16 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.40 (13/13) | 35234 | 224 | 51 |
| C | 16 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.05 (12/13) | 30785 | 230 | 53 |
| C | 64 | 128 | 2 | 1 | - | 1 | 1e+09 | 2.35 (13/13) | 80476 | 695 | 52 |
| C | 64 | 128 | 2 | 1 | - | 4 | 1e+09 | 2.69 (13/13) | 21000 | 695 | 51 |
| C | 64 | 64 | 2 | 1 | - | 1 | 1e+09 | 2.32 (13/13) | 79947 | 695 | 53 |
| C | 64 | 64 | 2 | 1 | - | 4 | 1e+09 | 2.66 (13/13) | 21855 | 695 | 51 |
| C | 64 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.40 (13/13) | 87575 | 695 | 51 |
| C | 64 | 32 | 2 | 1 | - | 4 | 1e+09 | 2.72 (13/13) | 21044 | 695 | 50 |
| C | 64 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.08 (13/13) | 73256 | 719 | 52 |
| C | 64 | 32 | 2 | 1 | anchor_contact | 1 | 1e+09 | 2.40 (13/13) | 83875 | 695 | 51 |
| C | 64 | 32 | 2 | 0 | - | 1 | 1e+09 | 1.19 (3/13) | 70774 | 647 | 850 |
| C | 64 | 32 | 2 | 1 | moment_matching | 4 | 1e+09 | 2.82 (12/13) | 18964 | 719 | 52 |
| C | 64 | 32 | 2 | 1 | anchor_contact | 4 | 1e+09 | 2.72 (13/13) | 21501 | 695 | 50 |
| C | 64 | 32 | 2 | 0 | - | 4 | 1e+09 | 0.37 (3/13) | 18824 | 647 | 895 |
| C | 64 | 16 | 2 | 1 | - | 1 | 1e+09 | 2.25 (13/13) | 84687 | 695 | 52 |
| C | 64 | 16 | 2 | 1 | - | 4 | 1e+09 | 2.67 (13/13) | 21279 | 695 | 51 |
| C | 256 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.39 (13/13) | 111547 | 2580 | 52 |
| C | 256 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.06 (12/13) | 105716 | 2676 | 51 |
| C | 1024 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.41 (13/13) | 107563 | 10121 | 51 |
| C | 1024 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.05 (12/13) | 106405 | 10505 | 52 |
| C | 1024 | 32 | 2 | 1 | buffer_fraction | 1 | 1e+09 | 0.61 (11/13) | 228912 | 2713 | 26 |
| C | 1024 | 32 | 2 | 1 | buffer_fraction | 1 | 1e+09 | 1.10 (8/13) | 114969 | 5182 | 46 |
| F | 1 | 32 | 2 | 1 | - | 1 | 1e+09 | 0.23 (1/1) | 2557 | 77 | 64 |
| F | 1 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.97 (1/1) | 2265 | 77 | 65 |
| F | 4 | 32 | 2 | 1 | - | 1 | 1e+09 | 1.77 (4/4) | 9381 | 106 | 59 |
| F | 4 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 1.98 (4/4) | 8343 | 107 | 53 |
| F | 16 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.92 (13/13) | 29606 | 224 | 53 |
| F | 16 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 1.85 (10/13) | 26110 | 230 | 54 |
| F | 64 | 128 | 2 | 1 | - | 1 | 1e+09 | 3.11 (13/13) | 66672 | 695 | 51 |
| F | 64 | 128 | 2 | 1 | - | 4 | 1e+09 | 3.38 (13/13) | 17505 | 695 | 50 |
| F | 64 | 64 | 2 | 1 | - | 1 | 1e+09 | 3.10 (13/13) | 71106 | 695 | 51 |
| F | 64 | 64 | 2 | 1 | - | 4 | 1e+09 | 3.38 (13/13) | 18545 | 695 | 50 |
| F | 64 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.91 (13/13) | 70941 | 695 | 54 |
| F | 64 | 32 | 2 | 1 | - | 4 | 1e+09 | 3.20 (13/13) | 18865 | 695 | 50 |
| F | 64 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.25 (12/13) | 56756 | 719 | 57 |
| F | 64 | 32 | 2 | 1 | anchor_contact | 1 | 1e+09 | 3.14 (13/13) | 71231 | 695 | 54 |
| F | 64 | 32 | 2 | 0 | - | 1 | 1e+09 | 1.12 (3/13) | 76225 | 647 | 999 |
| F | 64 | 32 | 2 | 1 | moment_matching | 4 | 1e+09 | 2.18 (8/13) | 14514 | 719 | 53 |
| F | 64 | 32 | 2 | 1 | anchor_contact | 4 | 1e+09 | 3.20 (13/13) | 18510 | 695 | 50 |
| F | 64 | 32 | 2 | 0 | - | 4 | 1e+09 | 2.01 (3/13) | 18750 | 647 | 1038 |
| F | 64 | 16 | 2 | 1 | - | 1 | 1e+09 | 2.99 (13/13) | 72700 | 695 | 51 |
| F | 64 | 16 | 2 | 1 | - | 4 | 1e+09 | 3.10 (13/13) | 19299 | 695 | 50 |
| F | 256 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.91 (13/13) | 96933 | 2579 | 53 |
| F | 256 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.24 (11/13) | 90950 | 2675 | 55 |
| F | 1024 | 32 | 2 | 1 | - | 1 | 1e+09 | 2.91 (13/13) | 87487 | 10117 | 53 |
| F | 1024 | 32 | 2 | 1 | moment_matching | 1 | 1e+09 | 2.03 (11/13) | 85767 | 10501 | 54 |
| F | 1024 | 32 | 2 | 1 | buffer_fraction | 1 | 1e+09 | 1.58 (8/13) | 196460 | 2709 | 30 |
| F | 1024 | 32 | 2 | 1 | buffer_fraction | 1 | 1e+09 | 7.71 (1/13) | 102023 | 5178 | 48 |


Readings: SDF resolution 16-128 changes neither cost nor error for C and F (the reduced contact set sets the error);
1 substep costs a quarter of 4; memory grows ~10 MB per world (695 MiB at 64, 10.1 GB at 1024) and throughput
saturates near 0.1 M world-steps/s from 256 worlds; moment matching helps C (2.40 -> 2.08 mm) and breaks F (7.7 mm,
15 mm at 4 substeps); no reduction at 64 worlds leaves 3-4 of 13 tilts valid (buffer overflow); buffer_fraction 0.25 /
0.5 cuts memory to 2.7 / 5.2 GB but corrupts 2-12 of 13 tilts (CoP outside the block). No configuration met the
acceptance criterion: the only one under 1.48 mm with all 13 valid is F without reduction at 1,024 worlds, SDF 64
(1.28 mm, 21 k world-steps/s, 9.3 GB), ~400x slower than S6 point contact (8.2 M at 4,096 worlds, < 1 GB).

## G stage 4 — reliability at the tuned settings (Newton scenes of E5; `run_expG_rel.sh`)

Settings: base = SDF 64, band 6 mm, reduction on, 4 substeps (the E5 rows); cheap = SDF 32, band 2 mm, reduction on,
1 substep (the cheapest G1/G stage-1 setting); no reduction = SDF 64, band 6 mm, 4 substeps. The scenes take the
settings from `SIT_HYDRO_RES`, `SIT_HYDRO_BAND`, `SIT_HYDRO_REDUCE`, `SIT_SUBSTEPS` (`newton19/curvature.py`). Data
`study2_expG_rel_cheap.json`, `study2_expG_rel_noreduce.json`, `study2_expG_rel_opp_*.json`. S6 without reduction not
run (no valid tilt in G1; 111 k contacts per world).

| Pad | Hydro setting | Tilted rim at edge, 5 N | Step on sphere: peak / final [mm] | Roll sphere Fn std [N] | Squeeze sphere 5 N: status, spin [rad/s] |
|---|---|---|---|---|---|
| C | base (SDF 64, band 6, reduce, 4 substeps) | held (sink 3.4 mm, backing 0.00) | 1.05 / 0.45 | 0.28 | held, 0.42 |
| C | cheap (SDF 32, band 2, reduce, 1 substep) | held (sink 11.9 mm, backing 1.00) | 1.19 / 0.48 | 0.00 | held, 0.07 |
| C | no reduction (SDF 64, band 6, 4 substeps) | held (sink 9.9 mm, backing 0.00) | 0.79 / 0.79 | 8.36 | held, 0.19 |
| F | base (SDF 64, band 6, reduce, 4 substeps) | held (sink 10.4 mm, backing 0.00) | 0.77 / 0.41 | 0.39 | held, 0.15 |
| F | cheap (SDF 32, band 2, reduce, 1 substep) | held (sink 10.1 mm, backing 0.00) | 1.04 / 0.42 | 0.00 | held, 0.11 |
| F | no reduction (SDF 64, band 6, 4 substeps) | held (sink 9.8 mm, backing 0.00) | 0.77 / 0.77 | 5.81 | held, 0.31 |
| bump_s6 | base (SDF 64, band 6, reduce, 4 substeps) | held (sink 2.1 mm, backing 0.00) | 1.23 / 0.89 | 1.20 | held, 0.07 |
| bump_s6 | cheap (SDF 32, band 2, reduce, 1 substep) | held (sink 3.0 mm, backing 0.00) | 4.78 / 0.64 | 7.77 | held, 0.05 |
| bump_s6 | no reduction (SDF 64, band 6, 4 substeps) | not tested | – / – | – | not tested, – |

Readings: the cheap setting lets the tilted cylinder's rim sink to the rigid backing on C (11.9 mm, backing contact
throughout) and makes S6's step and rolling noisy (step peak 4.8 mm; Fn std 7.8 N on a 5 N load); without reduction
the rolling normal force fluctuates by 5.8-8.4 N on C and F. The settings that pass these tests are the expensive
ones (base: 18-27 k world-steps/s at 1,024 worlds, 10 GB).

## G conclusion (within the tested range)

- Tuning Newton's hydroelastic (SDF 16-128, band, reduction variants, substeps, buffers, kh) did not produce a setting
  that matches S6 point contact's tilt error against the FEA (1.48 mm, 13 conditions, 5 N) with all conditions
  valid and the reliability tests passed, except reduction off at 1,024 worlds (1.28 mm on F) — which is ~400x slower,
  needs 9 GB, and makes rolling unstable (Fn std 5.8 N).
- Hydroelastic as a model is more faithful when its compliance can be calibrated (Drake, G2: tilt 0.2-0.8 mm,
  held-out normal 0.05-0.07 mm), but Newton's GPU hydroelastic cannot reach that compliance (G0) and its reduced
  contact set, not the SDF resolution, sets its error.
- Combining S6 with hydroelastic is not complementary in this pipeline: per-feature SDFs exhaust memory at 64-1,024
  worlds and the error changes with batch size (0.80 / 3.05 / 1.57 mm at 13 / 64 / 256 worlds).
- Limits: Newton 1.9 only, one GPU (16 GB), the FEA's assumed material, the block-tilt and Newton-scene reliability
  tests; the point and hydroelastic cost workloads differ (flat vs tilted blocks; 1 vs 1-4 substeps), so ratios are
  orders of magnitude, not exact. Figure: `figures/study2/figG_fidelity_cost.png`.

## G-R — hydroelastic re-calibrated at each resolution (researcher's addition; Drake, CPU)

`sim/study2/expG_drake.py --res=<hint>`: at each resolution hint the pad's k is re-fitted to the FEA R10 / 5 N
indentation, then the S2-36 tilt is run at that hint (`study2_expG_drake_calibration_res*.json`,
`study2_expG_drake_tilt_calfea_res*.json`). Drake builds a compliant hydroelastic Convex from the hull itself and
ignores the hint for C and F (their k and errors are identical at every hint: C 0.31, F 0.83 mm), so only S6's
spheres are resolution-dependent:

| S6 hint [mm] | k re-fitted [Pa/m] | tilt CoP RMS vs FEA [mm] (44) |
|---|---|---|
| 0.25 | 1.58e8 | 0.42 |
| 1 | 1.60e8 | 0.50 |
| 2 | 1.67e8 | 0.73 |

Re-fitting k absorbs the stiffness change (k moves 6 %), and the remaining loss at 2 mm (0.42 -> 0.73 mm) is the
geometry's resolution. (The G2 table's S6 row used 0.5 mm for the press and 1 mm for the tilt.)

SDF 16 for S6 and W (band 2 mm, `study2_expG_seq.json`): S6 1.62-1.64 mm with all 13 valid at 4 substeps (2.14 mm, 12
of 13, at 1 substep), 11.8 GB at 64 worlds, 10 k world-steps/s; W 3.28-3.58 mm, 3.0 GB at 13 worlds. The coarsest SDF
makes S6's hydroelastic valid at 64 worlds, still above S6 point contact's 1.48 mm and ~800x its cost.
