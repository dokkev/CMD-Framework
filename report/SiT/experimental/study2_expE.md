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
Verified equivalences (identical to the printed precision in every case): multi-CCD has no effect on the static tilt
wrench of flat (box-box already returns the face's corners), W (hull array) or S6 (sphere primitives), in both
regimes. This equivalence is static only: W with multi-CCD behaves differently in the dynamic tests (E5). Friction 0.001 vs 1.3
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


## E3 (cost) and E6 — coupon cost at one matched workload

`sim/study2/expE_cost.py` (one process per case; MuJoCo-Warp 4.1, Warp 1.20, RTX 4070 Ti SUPER 16 GB): block 16 mm at
5 N on the pad, z_only, tau 12 ms for every configuration, dt 1/240 s, warm-up 60 steps, 120 steps replayed from a
CUDA graph, nconmax 64 / njmax 512 per world. Collision and solver time are not separated (not available from the graph
replay). Data `study2_expE_cost.json`. Hydroelastic is not in this workload (Experiment C4: Newton F at 256 worlds,
4 substeps, 9.1 k world-steps/s; 1,024 worlds out of memory) and is redone in Experiment G.

| Config | N | world-steps/s [M] | sim-s per wall-s | contacts/world | constraint rows/world | buffer use | peak mempool [MiB] |
|---|---|---|---|---|---|---|---|
| C-P0 | 1024 | 3.51 | 14616 | 1 | 4 | 0.016 | 400 |
| C-P0 | 4096 | 8.33 | 34693 | 1 | 4 | 0.016 | 1600 |
| C-P1 | 1024 | 3.29 | 13691 | 4 | 16 | 0.062 | 571 |
| C-P1 | 4096 | 7.66 | 31897 | 4 | 16 | 0.062 | 2282 |
| F-P0 | 1024 | 4.30 | 17937 | 1 | 4 | 0.016 | 400 |
| F-P0 | 4096 | 9.28 | 38647 | 1 | 4 | 0.016 | 1600 |
| F-P1 | 1024 | 3.53 | 14700 | 4 | 16 | 0.062 | 477 |
| F-P1 | 4096 | 8.29 | 34548 | 4 | 16 | 0.062 | 1908 |
| FL-P0 | 1024 | 4.00 | 16648 | 4 | 16 | 0.062 | 243 |
| FL-P0 | 4096 | 9.28 | 38681 | 4 | 16 | 0.062 | 973 |
| FL-P1 | 1024 | 4.01 | 16706 | 4 | 16 | 0.062 | 243 |
| FL-P1 | 4096 | 9.12 | 38013 | 4 | 16 | 0.062 | 973 |
| W-P0 | 1024 | 2.76 | 11512 | 10 | 40 | 0.156 | 401 |
| W-P0 | 4096 | 4.05 | 16871 | 10 | 40 | 0.156 | 1603 |
| W-P1 | 1024 | 2.66 | 11078 | 10 | 40 | 0.156 | 421 |
| W-P1 | 4096 | 3.58 | 14922 | 10 | 40 | 0.156 | 1683 |
| B-P0 | 1024 | 3.14 | 13071 | 20 | 80 | 0.312 | 245 |
| B-P0 | 4096 | 5.43 | 22616 | 20 | 80 | 0.312 | 979 |
| S6-P0 | 1024 | 4.32 | 17982 | 8 | 32 | 0.125 | 244 |
| S6-P0 | 4096 | 8.22 | 34261 | 8 | 32 | 0.125 | 975 |
| S6-P1 | 1024 | 4.24 | 17681 | 8 | 32 | 0.125 | 244 |
| S6-P1 | 4096 | 8.42 | 35082 | 8 | 32 | 0.125 | 975 |
| S6-M0 | 1024 | 2.59 | 10811 | 8 | 32 | 0.125 | 401 |
| S6-M0 | 4096 | 3.55 | 14790 | 8 | 32 | 0.125 | 1603 |
| S6-M1 | 1024 | 2.19 | 9122 | 8 | 32 | 0.125 | 447 |
| S6-M1 | 4096 | 2.79 | 11635 | 8 | 32 | 0.125 | 1785 |
| FL-M0(hull) | 1024 | 4.37 | 18213 | 1 | 4 | 0.016 | 400 |
| FL-M0(hull) | 4096 | 9.38 | 39063 | 1 | 4 | 0.016 | 1600 |
| FL-M1(hull) | 1024 | 3.87 | 16114 | 4 | 16 | 0.062 | 400 |
| FL-M1(hull) | 4096 | 8.80 | 36687 | 4 | 16 | 0.062 | 1600 |

## E4 — positional robustness (nominal, against Drake hydroelastic at the same object position)

`tilt_measurands.py --xy=x,y --obj=block16|cube10` (o and the CoP move with the object). S6 positions relative to its
bumps (rows y = -6, 0, 6; row y = 0 at x = +-3, +-9, ...; rows y = +-6 at x = 0, +-6, ...): (0, 0) midway between two
bumps of the middle row (the position of every earlier experiment); (3, 0) over a bump; (0, 2) the centroid of the
triangle (-3, 0), (3, 0), (0, 6) (cell centre); (1.5, 1) intermediate; (11, 1.5) near the pad's end and side. Data
`study2_expE4/`, summary `study2_expE4_summary.json` (`sim/study2/expE4_analysis.py`).

| Config | Object | Position (x, y) [mm] | Valid | CoP RMS [mm] | CoP worst [mm] | Moment RMS [N mm] | Force-bearing contacts, median (min) | Reference CoP travel at 4 deg [mm] |
|---|---|---|---|---|---|---|---|---|
| S6-P0 | block16 | 0,0 | 44/44 | 0.78 | 1.63 | 4.44 | 8 (3) | 5.57 |
| F-P1 | block16 | 0,0 | 44/44 | 1.23 | 2.24 | 4.53 | 4 (2) | 6.26 |
| W-P0 | block16 | 0,0 | 44/44 | 0.91 | 1.82 | 4.82 | 8 (2) | 5.81 |
| S6-P0 | block16 | 0,2 | 44/44 | 1.57 | 3.69 | 6.47 | 8 (3) | 4.96 |
| F-P1 | block16 | 0,2 | 44/44 | 1.23 | 2.48 | 4.82 | 4 (2) | 5.81 |
| W-P0 | block16 | 0,2 | 44/44 | 0.30 | 0.72 | 2.22 | 8 (2) | 5.47 |
| S6-P0 | block16 | 1.5,1 | 44/44 | 1.09 | 1.90 | 5.87 | 8 (3) | 5.63 |
| F-P1 | block16 | 1.5,1 | 44/44 | 1.25 | 2.42 | 4.68 | 4 (2) | 6.11 |
| W-P0 | block16 | 1.5,1 | 44/44 | 1.06 | 1.88 | 5.46 | 8 (2) | 5.49 |
| S6-P0 | block16 | 11,1.5 | 44/44 | 1.22 | 2.56 | 6.10 | 8 (3) | 5.49 |
| F-P1 | block16 | 11,1.5 | 44/44 | 1.25 | 2.52 | 5.42 | 4 (2) | 5.95 |
| W-P0 | block16 | 11,1.5 | 44/44 | 0.42 | 1.19 | 3.10 | 8 (2) | 5.41 |
| S6-P0 | block16 | 3,0 | 44/44 | 0.68 | 1.22 | 4.02 | 7 (2) | 4.96 |
| F-P1 | block16 | 3,0 | 44/44 | 1.22 | 2.35 | 4.54 | 4 (2) | 6.26 |
| W-P0 | block16 | 3,0 | 44/44 | 0.95 | 1.82 | 5.08 | 8 (2) | 5.72 |
| S6-P0 | cube10 | 0,0 | 44/44 | 0.42 | 1.32 | 2.14 | 2 (1) | 1.57 |
| F-P1 | cube10 | 0,0 | 44/44 | 0.84 | 1.56 | 3.28 | 4 (2) | 3.36 |
| W-P0 | cube10 | 0,0 | 44/44 | 0.49 | 1.22 | 3.38 | 4 (2) | 2.05 |
| S6-P0 | cube10 | 0,2 | 44/44 | 0.40 | 1.44 | 2.73 | 3 (2) | 2.01 |
| F-P1 | cube10 | 0,2 | 44/44 | 0.82 | 1.51 | 3.21 | 4 (2) | 3.40 |
| W-P0 | cube10 | 0,2 | 44/44 | 0.66 | 1.55 | 3.58 | 5 (3) | 1.63 |
| S6-P0 | cube10 | 1.5,1 | 44/44 | 1.25 | 2.77 | 4.77 | 4 (2) | 1.81 |
| F-P1 | cube10 | 1.5,1 | 44/44 | 0.84 | 1.57 | 3.28 | 4 (2) | 3.36 |
| W-P0 | cube10 | 1.5,1 | 44/44 | 0.60 | 1.40 | 3.48 | 4 (3) | 1.96 |
| S6-P0 | cube10 | 11,1.5 | 44/44 | 1.07 | 2.38 | 4.98 | 4 (2) | 2.04 |
| F-P1 | cube10 | 11,1.5 | 44/44 | 0.82 | 1.57 | 3.29 | 4 (2) | 3.39 |
| W-P0 | cube10 | 11,1.5 | 44/44 | 0.78 | 1.66 | 3.68 | 4 (3) | 1.78 |
| S6-P0 | cube10 | 3,0 | 44/44 | 0.96 | 2.20 | 3.80 | 6 (3) | 1.83 |
| F-P1 | cube10 | 3,0 | 44/44 | 0.84 | 1.57 | 3.27 | 4 (2) | 3.37 |
| W-P0 | cube10 | 3,0 | 44/44 | 0.52 | 1.33 | 2.98 | 4 (3) | 2.05 |

## E5 — reliability battery (Experiment C1's, `expE5_reliability.py`; C1 rows reused)

Tilted rim: cylinder R 15 x 70 mm at 24 deg, rim 2 mm inside the pad, 5 then 20 N ("fell_through": the object passed
the pad). Step: 5 N applied at once, final depth. Squeeze: cube and cylinder between two pads at 5 N, hold then shear.
Data `study2_expE5_reliability.json`, `study2_expC_sensitivity.json` (C1: `train12ms` = nominal, `k1` = cal_hydro).

| Config | Regime | Tilted rim (sink) | 5 N step, final depth ball / cube [mm] | Squeeze max spin [rad/s] | Squeeze max penetration [mm] | Squeeze backing-contact fraction | Source |
|---|---|---|---|---|---|---|---|
| C-P0 | cal_hydro | 5 N held (2.5 mm), 20 N held (2.7 mm) | 0.45 / 0.45 | 120.4 | 5.58 | 0.00 | E5 |
| C-P1 | cal_hydro | 5 N held (2.5 mm), 20 N held (2.7 mm) | 0.45 / 0.17 | 1.8 | 0.40 | 0.00 | E5 |
| F-P0 | cal_hydro | 5 N fell_through | 0.44 / 0.44 | 108.6 | 5.68 | 0.04 | C1 |
| F-P1 | cal_hydro | 5 N fell_through | 0.44 / 0.16 | 1.7 | 0.40 | 0.00 | C1 |
| FL-M0(hull) | cal_hydro | 5 N held (0.9 mm), 20 N held (1.1 mm) | 0.44 / 0.44 | 102.7 | 5.51 | 0.03 | E5 |
| FL-M1(hull) | cal_hydro | 5 N held (0.9 mm), 20 N held (1.1 mm) | 0.44 / 0.16 | 1.8 | 0.40 | 0.00 | E5 |
| FL-P0 | cal_hydro | 5 N held (0.9 mm), 20 N held (1.1 mm) | 0.44 / 0.16 | 1.8 | 0.53 | 0.00 | E5 |
| FL-P1 | cal_hydro | 5 N held (0.9 mm), 20 N held (1.1 mm) | 0.44 / 0.16 | 1.8 | 0.38 | 0.00 | E5 |
| S6-M0 | cal_hydro | 5 N fell_through | 1.02 / 0.61 | 2.2 | 0.87 | 0.00 | E5 |
| S6-M1 | cal_hydro | 5 N fell_through | 1.02 / 0.61 | 3.0 | 0.86 | 0.00 | E5 |
| S6-P0 | cal_hydro | 5 N fell_through | 1.01 / 0.61 | 2.0 | 0.85 | 0.00 | C1 |
| W-P0 | cal_hydro | 5 N fell_through | 0.95 / 0.49 | 1.9 | 0.78 | 0.00 | C1 |
| W-P1 | cal_hydro | 5 N fell_through | 0.95 / 5.49 | 2.2 | 0.78 | 0.00 | E5 |
| C-P0 | nominal | 5 N held (3.5 mm), 20 N held (3.6 mm) | 0.60 / 0.60 | 76.4 | 5.55 | 0.53 | E5 |
| C-P1 | nominal | 5 N held (3.5 mm), 20 N held (3.6 mm) | 0.60 / 0.30 | 2.4 | 0.55 | 0.00 | E5 |
| F-P0 | nominal | 5 N fell_through | 0.60 / 0.60 | 105.5 | 7.02 | 0.78 | C1 |
| F-P1 | nominal | 5 N fell_through | 0.60 / 0.29 | 2.5 | 0.63 | 0.00 | C1 |
| FL-M0(hull) | nominal | 5 N fell_through | 0.60 / 0.60 | 115.5 | 6.56 | 0.67 | E5 |
| FL-M1(hull) | nominal | 5 N fell_through | 0.60 / 0.29 | 2.4 | 0.55 | 0.00 | E5 |
| FL-P0 | nominal | 5 N fell_through | 0.60 / 0.29 | 4.0 | 0.69 | 0.00 | E5 |
| FL-P1 | nominal | 5 N fell_through | 0.60 / 0.29 | 2.4 | 0.56 | 0.00 | E5 |
| S6-M0 | nominal | 5 N held (2.0 mm), 20 N held (2.4 mm) | 0.88 / 0.44 | 1.5 | 0.69 | 0.00 | E5 |
| S6-M1 | nominal | 5 N held (2.0 mm), 20 N held (2.4 mm) | 0.88 / 0.44 | 2.2 | 0.69 | 0.00 | E5 |
| S6-P0 | nominal | 5 N held (2.0 mm), 20 N held (2.4 mm) | 0.88 / 0.45 | 1.6 | 0.69 | 0.00 | C1 |
| W-P0 | nominal | 5 N held (1.0 mm), 20 N held (1.3 mm) | 0.80 / 0.32 | 2.1 | 0.65 | 0.00 | C1 |
| W-P1 | nominal | 5 N fell_through | 0.80 / 3.97 | 1.6 | 0.64 | 0.00 | E5 |

S6 by tilt direction (block, CoP RMS x tilts / y tilts [mm]): (0, 0) 0.80 / 0.75; (3, 0) 0.77 / 0.59; (1.5, 1) 0.90 /
1.26; (11, 1.5) 1.04 / 1.37; (0, 2) **2.00** / 0.99. At (0, 2) the block's edge y = -6 lies on the bump row y = -6
(centres on the edge line). At +1 deg about x, 5 N: MuJoCo CoP -5.21 mm (relative to o), Drake -2.02; at +4 deg -7.61
vs -5.22 — MuJoCo puts the load on the half-covered edge row (sphere-box contacts at the block's edge), Drake gives
those bumps only the part of their cap under the block. Across all S6 positions MuJoCo's CoP travel is larger than
Drake's (4 deg at (0, 0): 6.09 vs 5.64 mm).

## E6 — full-hand cost (finger-walk task, scripted controller)

`sim/isaaclab/scripts/stay_in_touch/run_expE6_hand.sh` -> `hand_cost.py` (Isaac Lab, Newton 1.6.1 / MuJoCo-Warp 3.12,
physics=newton_mjwarp): after build and reset, 100 warm-up and 300 timed control steps (the full environment step:
observation, action, physics with its substeps); contacts counted afterwards; GPU memory of the process (nvidia-smi).
Physics-only throughput is not separated. V1S6 runs with the D2 default sphere-pad gap 2 mm (the other hands keep
Newton's 10 mm) and default buffers; V1W with its enlarged buffers (env_cfg). Data `study2_expE6_hand/`.

| Config | Envs | env-steps/s | ms per control step | contacts per env (nacon) | process GPU memory [MB] | Status |
|---|---|---|---|---|---|---|
| V1EC MCCD OFF | 2048 | 13840 | 148 | 80 | 6274 | ran |
| V1EC MCCD ON | 2048 | 12289 | 167 | 80 | 9256 | ran |
| V1EFR MCCD ON | 2048 | 12324 | 166 | 80 | 8168 | ran |
| V1W MCCD OFF | 2048 | 4566 | 448 | 378 | 14402 | ran |
| V1S6 MCCD OFF | 2048 | 11591 | 177 | 183 | 6402 | ran |
| V1EC MCCD OFF | 4096 | 15658 | 262 | 81 | 12196 | ran |
| V1EC MCCD ON | 4096 | – | – | – | – | out of memory (CUDA graph creation) |
| V1EFR MCCD ON | 4096 | – | – | – | – | out of memory (CUDA graph creation) |
| V1W MCCD OFF | 4096 | – | – | – | – | out of memory (CUDA graph creation) |
| V1S6 MCCD OFF | 4096 | 13228 | 310 | 184 | 12484 | ran |

Maximum tested batch on the 16 GB GPU: 4096 for V1EC (OFF) and V1S6; 2048 for V1EC and V1EFR with multi-CCD and for V1W.

### E5 — hydroelastic subset (Newton 1.9 scenes, MuJoCo-Warp 4.1 solver)

The equivalent fixtures that exist for hydroelastic are the Newton scenes of `sim/newton19/study2_dynamic.py` and
`study2_opposing.py` (4 substeps per 1/240 s; point rows: MuJoCo-Warp's own collision with the training contact model;
hydro rows: Newton's SDF hydroelastic, pad kh 1e9 Pa/m, SDF 64 / +-6 mm). C, F, flat, W, bump were run before
(`study2_dynamic_mjw41.json`, `study2_opposing_mjw41.json`); S6 added now through the SSoT shapes
(`newton19/curvature.py`, data `study2_expE5_newton_dynamic_s6.json`, `study2_expE5_newton_opposing_s6.json`). These
scenes differ from the CPU battery above (substeps, object set), so their rows are compared only with each other.

| Pad | Model | Step on sphere: peak / final depth [mm] | Tilted-cylinder rim at edge (5 N) | Roll sphere: Fn std [N], contact-set changes/s | Squeeze sphere 5 N: status, spin peak [rad/s] | Squeeze flat 5 N: status, backing fraction |
|---|---|---|---|---|---|---|
| C | point (MJWarp, training model) | 3.40 / 0.60 | held (3.4 mm) | 0.00, 0.0 | held, 0.00 | held, 0.49 |
| C | Newton hydro (kh 1e9) | 1.05 / 0.45 | held (3.4 mm) | 0.28, 133.8 | held, 0.42 | held, 0.00 |
| F | point (MJWarp, training model) | 3.40 / 0.60 | held (14.0 mm) | 0.00, 0.0 | held, 0.00 | held, 0.96 |
| F | Newton hydro (kh 1e9) | 0.77 / 0.41 | held (10.4 mm) | 0.39, 166.7 | held, 0.15 | held, 0.00 |
| flat | point (MJWarp, training model) | 3.40 / 0.60 | held (8.9 mm) | 0.00, 0.0 | held, 0.00 | held, 0.00 |
| flat | Newton hydro (kh 1e9) | 0.77 / 0.41 | held (7.9 mm) | 0.25, 144.0 | held, 0.15 | held, 0.00 |
| W | point (MJWarp, training model) | 3.27 / 0.81 | held (1.5 mm) | 0.02, 3.5 | held, 0.01 | held, 0.00 |
| W | Newton hydro (kh 1e9) | 1.25 / 1.00 | held (1.4 mm) | 3.41, 546.9 | held, 0.04 | held, 0.00 |
| bump | point (MJWarp, training model) | 3.13 / 0.64 | held (1.6 mm) | 0.00, 3.8 | held, 0.00 | held, 0.00 |
| bump | Newton hydro (kh 1e9) | 0.87 / 0.85 | held (1.1 mm) | 0.76, 806.1 | not tested, – | not tested, – |
| bump_s6 | point (MJWarp, training model) | 2.64 / 0.84 | held (8.1 mm) | 0.01, 5.1 | held, 0.00 | held, 0.00 |
| bump_s6 | Newton hydro (kh 1e9) | 1.23 / 0.89 | held (2.1 mm) | 1.20, 725.8 | held, 0.07 | held, 0.00 |

**Correction (2026-12-12, Study 3 Results 4).** Position (0, 2) puts the 16 mm block 0.5 mm over the pad's side (the
block can move only +-1.5 mm across the 19 mm pad). At eight random positions where the block stays on the pad, S6's
CoP RMS against Drake is 0.78 mm on average and 1.05 mm at worst (`study3/random/`), so the E4 worst case is an
overhang case, not a property of S6 within the block's feasible range.
