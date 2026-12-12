# SiT Study 2 — Experiment E: master comparison and controlled representation ablations (experimental record)

2026-12-11 (night). Instruction: "SiT Study 2 — Final Comparative Evaluation and Continuum Reference". Engines: MuJoCo
4.1 (CPU, coupon), MuJoCo-Warp 4.1 / Warp 1.20 (GPU cost), Drake 1.58 hydroelastic (reference until Experiment F).
Aggregation: `sim/study2/master_dataset.py` -> `report/SiT/data/study2_master_tilt.{csv,json}` (one row per
configuration x regime x reference x tilt direction x load; pooled RMS = sqrt(mean of group RMS^2)).

## P0 — what existed, what was missing

Reused without rerunning: S2-20 calibration (`study2_calibration_native_drake_mj41.json`: one solref time constant per
pad from the Drake R10 / 5 N press), S2-36 tilt measurands (`study2_tilt_measurands.json`: MuJoCo at the calibrated tau
for C0, F0, F1, flat0, W0, bump0, bump_s6/c6/p8 0; Drake hydroelastic for every pad), Experiment B/C reliability and
cost, Experiment D/D2 full hand. Not mixed in: `study2_tilt_wrench*_mj41.json` (earlier CoP convention, before S2-36).

Missing before E (now run unless marked): the S2-36 protocol for C1, flat1, W1, S6-1 (calibrated); every configuration
at the nominal 12 ms (only F0/F1/W0/S6-0 existed, at 5 N, in the central figure); any S6 mesh representation; positions
other than the pad centre in MuJoCo; reliability of C, flat, W1 and S6 meshes; coupon cost of C, flat, W1, bump, S6-1
and S6 meshes; full-hand throughput at a common batch; any continuum reference (Experiment F).

Requested vs achieved compliance: the calibrated time constants of C (8.47 ms), F (6.63 ms) and flat (6.31 ms) are
below MuJoCo's refsafe floor 2 dt = 8.33 ms at dt = 1/240 s, so for F and flat (and marginally C) the achieved stiffness
is the floor's, not the requested one; W (17.97), bump (22.45) and S6 (17.59 ms) are above it and achieved as requested.

## E1 — directional wrench, multi-CCD off and on (block 16 x 16 x 8 mm, 2 and 5 N, +-0.25..4 deg, both axes)

`sim/study2/tilt_measurands.py --cases=... [--tc=0.012] [--mu=0.001]`; data `study2_expE_tilt_calibrated.json`
(cal_hydro: C1, flat1, W1, bump_s6 1), `study2_expE_tilt_nominal.json`, `study2_expE_tilt_nominal_mu0.json`. Error
against Drake hydroelastic of the same pad. "x tilts" = rotation about the pad's length axis x (CoP along the width y).

| Config | Regime | Valid | CoP RMS, x tilts [mm] | CoP RMS, y tilts [mm] | CoP pooled [mm] | Moment RMS, x tilts [N mm] | Moment RMS, y tilts [N mm] | Indentation RMS [mm] |
|---|---|---|---|---|---|---|---|---|
| C-P0 | nominal | 44/44 | 0.22 | 4.12 | 2.92 | 0.86 | 17.36 | 0.350 |
| C-P1 | nominal | 44/44 | 0.26 | 1.86 | 1.33 | 1.26 | 7.10 | 0.119 |
| F-P0 | nominal | 44/44 | 3.01 | 3.24 | 3.13 | 13.03 | 14.02 | 0.392 |
| F-P1 | nominal | 44/44 | 1.22 | 1.24 | 1.23 | 4.40 | 4.67 | 0.195 |
| FL-P0 | nominal | 44/44 | 1.40 | 1.21 | 1.31 | 5.47 | 5.13 | 0.201 |
| FL-P1 | nominal | 44/44 | 1.40 | 1.21 | 1.31 | 5.47 | 5.13 | 0.201 |
| W-P0 | nominal | 44/44 | 1.17 | 0.55 | 0.91 | 6.10 | 3.06 | 0.194 |
| W-P1 | nominal | 44/44 | 1.17 | 0.55 | 0.91 | 6.10 | 3.06 | 0.194 |
| B-P0 | nominal | 44/44 | 2.54 | 1.32 | 2.02 | 9.79 | 5.64 | 0.224 |
| S6-P0 | nominal | 44/44 | 0.80 | 0.75 | 0.78 | 4.50 | 4.39 | 0.219 |
| S6-P1 | nominal | 44/44 | 0.80 | 0.75 | 0.78 | 4.50 | 4.39 | 0.219 |
| C-P0 | cal_hydro | 44/44 | 0.22 | 4.30 | 3.05 | 0.86 | 17.54 | 0.209 |
| C-P1 | cal_hydro | 44/44 | 0.25 | 2.67 | 1.89 | 1.23 | 10.20 | 0.046 |
| F-P0 | cal_hydro | 44/44 | 3.01 | 3.25 | 3.13 | 13.03 | 14.03 | 0.240 |
| F-P1 | cal_hydro | 44/44 | 1.56 | 1.73 | 1.64 | 6.06 | 7.16 | 0.080 |
| FL-P0 | cal_hydro | 44/44 | 1.79 | 1.50 | 1.65 | 8.20 | 6.11 | 0.086 |
| FL-P1 | cal_hydro | 44/44 | 1.79 | 1.50 | 1.65 | 8.20 | 6.11 | 0.086 |
| W-P0 | cal_hydro | 44/44 | 0.41 | 0.50 | 0.46 | 3.22 | 0.76 | 0.083 |
| W-P1 | cal_hydro | 44/44 | 0.41 | 0.50 | 0.46 | 3.22 | 0.76 | 0.083 |
| B-P0 | cal_hydro | 44/44 | 0.82 | 0.36 | 0.63 | 3.56 | 0.49 | 0.082 |
| S6-P0 | cal_hydro | 44/44 | 0.14 | 0.14 | 0.14 | 1.87 | 1.95 | 0.101 |
| S6-P1 | cal_hydro | 44/44 | 0.14 | 0.14 | 0.14 | 1.87 | 1.95 | 0.101 |
Verified equivalences (identical to the printed precision in every case): multi-CCD has no effect on flat (box-box
already returns the face's corners), W (hull array) or S6 (sphere primitives), in both regimes. Friction 0.001 vs 1.3
gives the same wrench in this fixture (largest difference in any force component 1e-6 N): with x, y and the
orientation held, friction carries no load, so the frictionless FEA of Experiment F is a matched comparison here.

## E3 — collider type on a matched physical surface (nominal, against Drake of the same surface)

S6 as meshes: `CollisionSpec("sphere_hull_array", segments=16|32)` (catalog `bump_s6_mesh16`, `bump_s6_mesh32`; same
centres, radius, base, gap; latitude-longitude hull with vertices on the sphere, inside it by at most
R (1 - cos(pi/segments)) = 0.029 / 0.007 mm; an 8-segment mesh (0.11 mm) fails the SSoT face-tolerance test and was
dropped). Flat control: `flat_hull` (one convex mesh) vs `flat` (box). Data `study2_expE3_tilt_nominal.json`.

| Config | Collider | Regime | Valid | CoP pooled [mm] | Moment pooled [N mm] | Indentation RMS [mm] |
|---|---|---|---|---|---|---|
| S6-P0 | sphere primitives | nominal | 44/44 | 0.78 | 4.44 | 0.219 |
| S6-P1 | sphere primitives | nominal | 44/44 | 0.78 | 4.44 | 0.219 |
| S6-M0 | 16-segment meshes | nominal | 44/44 | 0.75 | 4.30 | 0.218 |
| S6-M1 | 16-segment meshes | nominal | 44/44 | 0.75 | 4.30 | 0.218 |
| S6-M0(32) | 32-segment meshes | nominal | 44/44 | 0.75 | 4.30 | 0.218 |
| S6-M1(32) | 32-segment meshes | nominal | 44/44 | 1.50 | 7.89 | 0.297 |
| FL-P0 | box | nominal | 44/44 | 1.31 | 5.30 | 0.201 |
| FL-P1 | box | nominal | 44/44 | 1.31 | 5.30 | 0.201 |
| FL-M0(hull) | one convex mesh | nominal | 44/44 | 3.30 | 14.01 | 0.397 |
| FL-M1(hull) | one convex mesh | nominal | 44/44 | 1.31 | 5.30 | 0.201 |
Force-bearing contacts (distinct contact points carrying > 1e-4 N) at 5 N, x tilts, per tilt -4..4 deg, mesh32 off /
mesh32 on / mesh16 on: -2: 5/3/5, -1: 8/5/8, 1: 8/5/8, 2: 5/3/5 (y tilts at 2 N: 3/2/3 at |tilt| >= 2). A direct count at
2 deg, 5 N: mesh32 with multi-CCD returns 3 contacts on each of the 3 front bumps (9 contacts, 1.67 N per bump) and
none on the two rear bumps, which carry 0.38 N each in every other representation (5 contacts, one per bump).

