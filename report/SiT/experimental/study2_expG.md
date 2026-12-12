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
`study2_expG_summary.json` (`expG_analysis.py`). Error: tilt CoP RMS against the FEA (E0) over these 13 conditions.

| Pad | Worlds | SDF res | band [mm] | reduce | substeps | kh | CoP RMS vs FEA, 5 N [mm] (valid) | world-steps/s | mempool [MiB] | contacts/world |
|---|---|---|---|---|---|---|---|---|---|---|
| C | 256 | 64 | 6 | 1 | 4 | 1e+09 | 2.66 (13/13) | 28808 | 2580 | 51 |
| C | 256 | 32 | 1 | 1 | 1 | 1e+09 | 2.41 (13/13) | 110094 | 2580 | 52 |
| C | 1024 | 128 | 6 | 1 | 4 | 1e+09 | 2.70 (13/13) | 25353 | 10124 | 50 |
| C | 1024 | 64 | 6 | 1 | 4 | 1e+09 | 2.66 (13/13) | 26670 | 10121 | 51 |
| C | 1024 | 64 | 6 | 0 | 4 | 1e+09 | 1.25 (10/13) | 20805 | 9353 | 9834 |
| C | 1024 | 64 | 6 | 1 | 1 | 1e+09 | 2.33 (13/13) | 103188 | 10121 | 53 |
| C | 1024 | 64 | 6 | 1 | 4 | 3e+09 | 2.91 (13/13) | 24163 | 10121 | 49 |
| C | 1024 | 32 | 1 | 1 | 1 | 1e+09 | 2.41 (13/13) | 105934 | 10121 | 52 |
| F | 256 | 64 | 6 | 1 | 4 | 1e+09 | 3.38 (13/13) | 25719 | 2579 | 49 |
| F | 256 | 32 | 1 | 1 | 1 | 1e+09 | 2.72 (13/13) | 96283 | 2579 | 54 |
| F | 1024 | 128 | 6 | 1 | 4 | 1e+09 | 3.38 (13/13) | 24080 | 10120 | 50 |
| F | 1024 | 64 | 6 | 1 | 4 | 1e+09 | 3.38 (13/13) | 23500 | 10117 | 49 |
| F | 1024 | 64 | 6 | 0 | 4 | 1e+09 | 1.28 (13/13) | 21059 | 9349 | 10416 |
| F | 1024 | 64 | 6 | 1 | 1 | 1e+09 | 3.10 (13/13) | 97820 | 10117 | 50 |
| F | 1024 | 64 | 6 | 1 | 4 | 3e+09 | 3.44 (13/13) | 19461 | 10117 | 47 |
| F | 1024 | 32 | 1 | 1 | 1 | 1e+09 | 2.73 (13/13) | 90220 | 10117 | 53 |
| W | 13 | 64 | 6 | 1 | 4 | 1e+09 | 3.25 (13/13) | 3041 | 4697 | 424 |
| W | 13 | 64 | 6 | 0 | 4 | 1e+09 | n/a (0/13) | 3702 | 4137 | 7099 |
| W | 13 | 64 | 6 | 1 | 1 | 1e+09 | 2.58 (13/13) | 8605 | 4697 | 472 |
| W | 13 | 64 | 6 | 1 | 4 | 3e+09 | 3.48 (13/13) | 3025 | 4697 | 415 |
| W | 13 | 32 | 1 | 1 | 1 | 1e+09 | 3.32 (13/13) | 16691 | 3024 | 192 |
| bump_s6 | 13 | 64 | 6 | 1 | 4 | 1e+09 | 1.21 (11/13) | 1834 | 4538 | 351 |
| bump_s6 | 13 | 64 | 6 | 0 | 4 | 1e+09 | n/a (0/13) | 1636 | 3894 | 111051 |
| bump_s6 | 13 | 64 | 6 | 1 | 1 | 1e+09 | 0.73 (11/13) | 7184 | 4538 | 380 |
| bump_s6 | 13 | 64 | 6 | 1 | 4 | 3e+09 | 2.31 (11/13) | 1756 | 4538 | 329 |
| bump_s6 | 13 | 32 | 1 | 1 | 1 | 1e+09 | 0.80 (11/13) | 12729 | 701 | 382 |
| bump_s6 | 64 | 32 | 1 | 1 | 1 | 1e+09 | 3.05 (10/13) | 24493 | 2961 | 373 |
| bump_s6 | 256 | 32 | 1 | 1 | 1 | 1e+09 | 1.57 (11/13) | 26146 | 11646 | 372 |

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
