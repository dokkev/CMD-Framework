# SiT Study 2 — controlled contact experiments (raw records)

Raw data and setup for [SiT Study 2](../study2/study2.md); readings are in [study2_working.md](study2_working.md). Data in `report/SiT/data/`, scripts in `sim/newton19/`.

## Common setup

| Item | Value |
|---|---|
| Pads | 40 × 19 mm, 4 mm maximum, on a rigid backing (60 × 40 × 10 mm box under the pad). C: `PadProfile(ellipse_mm=4, across_width=True)`, one convex hull (70 vertices in Newton 1.9); F: `ellipse_mm=6`, one hull; W: base 3.2 mm + 25 crest hulls of 29 vertices (`wave_pad.py`); flat box: one box |
| Objects | 30 g, external load (not weight). Sphere R10; cylinder R5, half-length 8 mm, across (axis along the pad's width) or along; 10 mm cube; 10 mm square bar, 70 mm long, along the width |
| Fixture (held indenter) | lateral position guided (300 N/m, 3 N·s/m), orientation held by rotational inertia 10 kg·m², load applied as a step at each level, 90 steps of 1/240 s per level, depth = mean of the last 30 steps from the nominal face (crest tops for W) |
| Point contact, training model | `SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train SIT_SUBSTEPS=1`: MuJoCo-Warp collision, ke = (1/0.012)², kd = 2/0.012, solimp (0.95, 0.99, 0.001, 0.5, 2), condim 4 with torsional friction 0.003 m on pad and object, impratio 1000, elliptic cone, Newton solver, 100 iterations, tolerance 1e-6, geom gap 10 mm, 1/240 s steps; pad friction 1.3, others 0.5 (pair: max) |
| Hydroelastic | Newton HydroelasticSDF, kh pad 1e9, object and backing 1e11 Pa/m, SDF resolution 64 (W crests 32), 4 substeps per 1/240 s |
| Versions | MuJoCo-Warp 3.12 = Newton 1.6.1 (Isaac Lab environment's Python); MuJoCo-Warp 4.1 = Newton 1.9 (`/home/dk/workspace/newton_latest`) |
| Hardware | RTX 4070 Ti SUPER 16 GB; other sessions' CPU jobs running |

## S2-1. Held indentation across point-contact implementations (2026-12-11)

`held_indent.py`; data `study2_held_indent_{mjw312,mjw41,newton}.json`. Depth [mm] at 2 / 5 / 20 N (median active + inactive contacts within the 10 mm gap).

| Pad | Object | MuJoCo-Warp 3.12 | MuJoCo-Warp 4.1 | Newton collision |
|---|---|---|---|---|
| flat box | sphere | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) |
| flat box | cylinder across | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.263 / 0.450 / 0.746 (4) |
| flat box | cylinder along | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.263 / 0.450 / 0.746 (4) |
| flat box | 10 mm cube | 0.144 / 0.293 / 0.589 (5) | 0.144 / 0.293 / 0.589 (5) | 0.147 / 0.295 / 0.591 (8) |
| flat box | bar | 0.144 / 0.293 / 0.589 (5) | 0.144 / 0.293 / 0.589 (5) | 0.144 / 0.293 / 0.589 (8) |
| F | sphere | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) |
| F | cylinder across | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.263 / 0.450 / 0.746 (4) |
| F | cylinder along | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.263 / 0.450 / 0.746 (4) |
| F | 10 mm cube | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.147 / 0.295 / 0.590 (8) |
| F | bar | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.145 / 0.294 / 0.590 (8) |
| C | sphere | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) |
| C | cylinder across | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (3) |
| C | cylinder along | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (3) |
| C | 10 mm cube | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (5) |
| C | bar | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (2) | 0.418 / 0.598 / 0.978 (5) |
| W | sphere | 0.650 / 0.813 / 1.091 (27) | 0.650 / 0.813 / 1.091 (27) | 0.638 / 0.809 / 1.081 (27) |
| W | cylinder across | 0.429 / 0.507 / 0.815 (27) | 0.427 / 0.506 / 0.814 (27) | 0.418 / 0.498 / 0.806 (29) |
| W | cylinder along | 0.263 / 0.451 / 0.748 (27) | 0.263 / 0.451 / 0.748 (27) | 0.268 / 0.457 / 0.751 (29) |
| W | 10 mm cube | 0.184 / 0.292 / 0.570 (27) | 0.184 / 0.292 / 0.570 (27) | 0.184 / 0.287 / 0.569 (33) |
| W | bar | 0.117 / 0.217 / 0.451 (27) | 0.117 / 0.217 / 0.451 (27) | 0.117 / 0.215 / 0.451 (33) |

## S2-2. Calibration generalization, P (MuJoCo-Warp 4.1, training model) vs H (2026-12-11)

`study2_calibration.py`; data `study2_calibration_mjw41.json`. Calibration: one ke per pad on sphere, 5 N, to the same pad's H depth (5 iterations), frozen. Depth [mm] at 2 / 5 / 20 N; L = object lost.

### C half-ellipse — calibrated ke 14805 N/m (training ke 6944)

| Object | H | P nominal | P calibrated | P cal × 0.5 | P cal × 2 | contacts (P cal, 5 N) |
|---|---|---|---|---|---|---|
| sphere R10 | 0.237 / 0.429 / 0.826 | 0.418 / 0.598 / 0.978 | 0.250 / 0.436 / 0.731 | 0.404 / 0.584 / 0.940 | 0.136 / 0.279 / 0.575 | 2 |
| cylinder R5 across | 0.274 / 0.406 / 0.781 | 0.418 / 0.598 / 0.978 | 0.250 / 0.436 / 0.731 | 0.404 / 0.584 / 0.940 | 0.136 / 0.279 / 0.575 | 2 |
| cylinder R5 along | 0.120 / 0.184 / 0.415 | 0.418 / 0.598 / 0.978 | 0.250 / 0.436 / 0.731 | 0.404 / 0.584 / 0.941 | 0.136 / 0.280 / 0.575 | 2 |
| 10 mm cube | 0.094 / 0.154 / 0.361 | 0.418 / 0.598 / 0.978 | 0.250 / 0.436 / 0.731 | 0.404 / 0.584 / 0.940 | 0.136 / 0.279 / 0.575 | 2 |
| 10 mm bar, 70 mm | 0.109 / 0.183 / 0.401 | 0.418 / 0.598 / 0.978 | 0.250 / 0.436 / 0.731 | 0.404 / 0.584 / 0.940 | 0.136 / 0.279 / 0.575 | 2 |

RMS of P − H [mm] over the three loads (valid pairs; 15 per row):

| P | all | sphere R10 | cylinder R5 across | cylinder R5 along | 10 mm cube | 10 mm bar, 70 mm |
|---|---|---|---|---|---|---|
| nominal | 0.369 | 0.168 | 0.179 | 0.439 | 0.477 | 0.448 |
| calibrated | 0.205 | 0.056 | 0.037 | 0.245 | 0.283 | 0.253 |
| calibrated_x0.5 | 0.348 | 0.147 | 0.157 | 0.415 | 0.454 | 0.424 |
| calibrated_x2 | 0.144 | 0.178 | 0.161 | 0.108 | 0.145 | 0.116 |

### F rounded flat — calibrated ke 20974 N/m (training ke 6944)

| Object | H | P nominal | P calibrated | P cal × 0.5 | P cal × 2 | contacts (P cal, 5 N) |
|---|---|---|---|---|---|---|
| sphere R10 | 0.182 / 0.353 / 0.754 | 0.418 / 0.598 / 0.978 | 0.186 / 0.356 / 0.650 | 0.324 / 0.510 / 0.819 | 0.453 / 0.211 / 0.502 | 2 |
| cylinder R5 across | 0.118 / 0.205 / 0.491 | 0.418 / 0.598 / 0.978 | 0.186 / 0.356 / 0.650 | 0.324 / 0.510 / 0.819 | 0.453 / 0.211 / 0.502 | 2 |
| cylinder R5 along | 0.108 / 0.170 / 0.396 | 0.418 / 0.598 / 0.978 | 0.186 / 0.357 / 0.651 | 0.324 / 0.511 / 0.819 | 0.453 / 0.211 / 0.502 | 2 |
| 10 mm cube | 0.024 / 0.055 / 0.195 | 0.418 / 0.598 / 0.978 | 0.186 / 0.356 / 0.650 | 0.324 / 0.510 / 0.819 | 0.453 / 0.211 / 0.502 | 2 |
| 10 mm bar, 70 mm | 0.022 / 0.051 / 0.177 | 0.418 / 0.598 / 0.978 | 0.186 / 0.356 / 0.650 | 0.324 / 0.510 / 0.819 | 0.453 / 0.211 / 0.502 | 2 |

RMS of P − H [mm] over the three loads (valid pairs; 15 per row):

| P | all | sphere R10 | cylinder R5 across | cylinder R5 along | 10 mm cube | 10 mm bar, 70 mm |
|---|---|---|---|---|---|---|
| nominal | 0.478 | 0.235 | 0.401 | 0.454 | 0.595 | 0.605 |
| calibrated | 0.236 | 0.060 | 0.133 | 0.188 | 0.329 | 0.339 |
| calibrated_x0.5 | 0.368 | 0.128 | 0.285 | 0.337 | 0.478 | 0.488 |
| calibrated_x2 | 0.261 | 0.229 | 0.193 | 0.209 | 0.317 | 0.325 |

### W sine-wave — calibrated ke 5725 N/m (training ke 6944)

| Object | H | P nominal | P calibrated | P cal × 0.5 | P cal × 2 | contacts (P cal, 5 N) |
|---|---|---|---|---|---|---|
| sphere R10 | 0.627 / 0.858 / 1.061 | 0.650 / 0.812 / 1.089 | 0.693 / 0.841 / 1.147 | 0.829 / 0.969 / 1.442 | 0.538 / 0.724 / 0.981 | 27 |
| cylinder R5 across | 0.638 / 0.657 / 0.767 | 0.429 / 0.504 / 0.811 | 0.459 / 0.555 / 0.848 | 0.607 / 0.693 / 0.991 | 0.363 / 0.426 / 0.703 | 27 |
| cylinder R5 along | 0.488 / 0.625 / 0.945 | 0.263 / 0.451 / 0.748 | 0.305 / 0.493 / 0.796 | 0.462 / 0.641 / 1.118 | 0.172 / 0.337 / 0.633 | 27 |
| 10 mm cube | 0.384 / 0.446 / 0.709 | 0.184 / 0.291 / 0.569 | 0.211 / 0.318 / 0.612 | 0.359 / 0.460 / 0.776 | 0.118 / 0.224 / 0.459 | 27 |
| 10 mm bar, 70 mm | 0.328 / 0.402 / 0.545 | 0.117 / 0.217 / 0.450 | 0.140 / 0.237 / 0.493 | 0.256 / 0.348 / 0.650 | 0.072 / 0.160 / 0.345 | 27 |

RMS of P − H [mm] over the three loads (valid pairs; 15 per row):

| P | all | sphere R10 | cylinder R5 across | cylinder R5 along | 10 mm cube | 10 mm bar, 70 mm |
|---|---|---|---|---|---|---|
| nominal | 0.156 | 0.034 | 0.152 | 0.200 | 0.167 | 0.171 |
| calibrated | 0.130 | 0.063 | 0.128 | 0.156 | 0.136 | 0.147 |
| calibrated_x0.5 | 0.143 | 0.257 | 0.132 | 0.102 | 0.042 | 0.080 |
| calibrated_x2 | 0.230 | 0.104 | 0.211 | 0.306 | 0.247 | 0.234 |

### flat box (control) — calibrated ke 20477 N/m (training ke 6944)

| Object | H | P nominal | P calibrated | P cal × 0.5 | P cal × 2 | contacts (P cal, 5 N) |
|---|---|---|---|---|---|---|
| sphere R10 | 0.189 / 0.358 / 0.754 | 0.418 / 0.598 / 0.978 | 0.190 / 0.362 / 0.656 | 0.329 / 0.515 / 0.826 | 0.463 / 0.215 / 0.507 | 2 |
| cylinder R5 across | 0.108 / 0.170 / 0.397 | 0.418 / 0.598 / 0.978 | 0.190 / 0.362 / 0.656 | 0.329 / 0.516 / 0.826 | 0.463 / 0.215 / 0.507 | 2 |
| cylinder R5 along | 0.108 / 0.170 / 0.397 | 0.418 / 0.598 / 0.978 | 0.190 / 0.362 / 0.656 | 0.329 / 0.515 / 0.826 | 0.463 / 0.215 / 0.507 | 2 |
| 10 mm cube | 0.024 / 0.055 / 0.195 | 0.144 / 0.293 / 0.589 | 0.050 / 0.114 / 0.352 | 0.100 / 0.215 / 0.507 | 0.421 / 0.833 / 9.021 | 5 |
| 10 mm bar, 70 mm | 0.017 / 0.038 / 0.128 | 0.144 / 0.293 / 0.589 | 0.050 / 0.114 / 0.352 | 0.100 / 0.215 / 0.507 | 0.421 / 0.833 / 9.021 | 5 |

RMS of P − H [mm] over the three loads (valid pairs; 15 per row):

| P | all | sphere R10 | cylinder R5 across | cylinder R5 along | 10 mm cube | 10 mm bar, 70 mm |
|---|---|---|---|---|---|---|
| nominal | 0.357 | 0.231 | 0.454 | 0.454 | 0.274 | 0.313 |
| calibrated | 0.145 | 0.057 | 0.192 | 0.192 | 0.098 | 0.138 |
| calibrated_x0.5 | 0.266 | 0.129 | 0.343 | 0.343 | 0.207 | 0.246 |
| calibrated_x2 | 3.255 | 0.229 | 0.216 | 0.216 | 5.120 | 5.160 |

Note: flat box, calibrated × 2, cube and bar reach about 5 mm at 20 N (beyond the 4 mm pad); not yet examined.


## S2-3. Directional loading, free object, training model (2026-12-11)

`angle_sweep.py` with `SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train SIT_SUBSTEPS=1 SWEEP_PLANES=width SWEEP_LOADS=5 SWEEP_ANGLES=0,30,60`; data `study2_angle_train_mjw41.json` (MuJoCo-Warp 4.1). Load tilted θ from the pad normal across the width, ramped to 5 N over 60 steps, held 240 steps (1/240 s; point 1 substep, hydroelastic 4); no lateral guide; orientation held by rotational inertia 10 kg·m²; point at the training stiffness (no calibration). Expected (pad friction 1.3): hold for θ < 52°, slide beyond.

Cell: outcome, sliding distance [mm], contact retention, median contacts; for runs that left the pad before the hold, the load reached when they did.

| Pad | Object | point 0° | H 0° | point 30° | H 30° | point 60° | H 60° |
|---|---|---|---|---|---|---|---|
| C half-ellipse | sphere | held, 0.00, 1.00, 2 | held, 0.00, 1.00, 28 | held, 0.16, 1.00, 2 | held, 0.13, 1.00, 27 | left pad at 3.2 N | left pad, 72.43, 0.95, 26 |
| C half-ellipse | cylinder | held, 0.01, 1.00, 2 | held, 0.01, 1.00, 52 | held, 0.15, 1.00, 2 | held, 0.09, 1.00, 53 | left pad at 3.0 N | left pad, 71.46, 0.84, 42 |
| C half-ellipse | block | held, 0.00, 1.00, 2 | held, 0.00, 1.00, 50 | held, 0.15, 1.00, 2 | held, 0.09, 1.00, 51 | left pad at 3.8 N | held, 2.11, 1.00, 40 |
| F rounded flat | sphere | held, 0.00, 1.00, 2 | held, 0.00, 1.00, 37 | held, 0.16, 1.00, 2 | held, 0.13, 1.00, 36 | left pad at 3.8 N | held, 0.32, 1.00, 32 |
| F rounded flat | cylinder | held, 0.00, 1.00, 2 | held, 0.01, 1.00, 51 | held, 0.15, 1.00, 2 | held, 0.09, 1.00, 52 | left pad at 3.8 N | left pad, 60.96, 0.90, 43 |
| F rounded flat | block | held, 0.00, 1.00, 2 | held, 0.01, 1.00, 47 | held, 0.14, 1.00, 2 | held, 0.10, 1.00, 46 | left pad at 3.9 N | left pad, 69.69, 0.90, 24 |
| W sine-wave | sphere | held, 0.02, 1.00, 27 | held, 0.15, 1.00, 253 | held, 0.16, 1.00, 27 | held, 0.18, 1.00, 242 | left pad, 67.93, 0.96, 27 | left pad at 3.5 N |
| W sine-wave | cylinder | held, 0.00, 1.00, 27 | held, 0.01, 1.00, 264 | held, 0.15, 1.00, 27 | held, 0.42, 1.00, 269 | left pad at 4.0 N | left pad at 4.4 N |
| W sine-wave | block | held, 0.01, 1.00, 27 | held, 0.00, 1.00, 156 | held, 0.14, 1.00, 27 | held, 0.09, 1.00, 153 | left pad, 70.01, 0.83, 14 | left pad, 76.47, 0.89, 123 |

## S2-4. Bump static baseline (2026-12-11)

Same protocol as S2-2. Bump: box base (top 0.8 mm below the face) + 50 sphere primitives R1.5 mm on a 4 mm grid (x −18…18, y −8…8 mm), tops at the face. Calibrated ke 5157 N/m.

| Object | H | P nominal | P calibrated | contacts reported (P cal, 5 N) |
|---|---|---|---|---|
| sphere | 0.591 / 0.685 / 0.951 | 0.485 / 0.610 / 0.916 | 0.559 / 0.674 / 0.972 | 52 |
| cylinder_across | 0.418 / 0.445 / 0.525 | 0.425 / 0.428 / 0.660 | 0.463 / 0.467 / 0.730 | 52 |
| cylinder_along | 0.379 / 0.491 / 0.868 | 0.144 / 0.293 / 0.589 | 0.189 / 0.360 / 0.654 | 52 |
| cube | 0.517 / 0.496 / 0.569 | 0.098 / 0.212 / 0.476 | 0.130 / 0.270 / 0.532 | 52 |
| bar | 0.357 / 0.368 / 0.505 | 0.059 / 0.134 / 0.387 | 0.080 / 0.176 / 0.436 | 52 |

## Contact logging (from S2-5 on)

`study2_contacts.contact_state`: a contact is active when its normal constraint force exceeds 1e-4 N. MuJoCo-Warp reports every contact within the 10 mm gap, so reported counts (S2-1, S2-2: "contacts") include inactive ones. Active contacts on a held sphere at 5 N: C, F, flat 1; W 1–4; bump 2.

## S2-5. Contact location (2026-12-11)

`study2_dynamic.py location`; data `study2_dynamic_mjw41.json`. Held indenter; object centre at y = 0 (centre), 6 mm, 7.5 mm (2 mm from the 9.5 mm edge); loads 2 / 5 / 20 N. Point: MuJoCo-Warp 4.1 collision, training model, 1/240 s; H: 4 substeps. Cell: depth from the undeformed face at y [mm] / median active contacts / fraction of steps with an active backing contact. On curved pads a block's depth is from the face height under its centre, so it can be negative (the block rests on the crown's sides).

| Pad | Object | Position | point | hydroelastic |
|---|---|---|---|---|
| C | sphere | centre | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.23/16/0.0 ; 0.43/16/0.0 ; 0.83/27/0.0 |
| C | sphere | off6 | 0.12/1/0.0 ; 0.30/1/0.0 ; 0.66/1/0.0 | 0.05/12/0.0 ; 0.16/15/0.0 ; 0.54/22/0.0 |
| C | sphere | edge2 | -0.19/1/0.0 ; -0.01/1/0.0 ; 0.34/1/0.0 | 1.11/11/0.0 ; 1.21/16/0.0 ; 1.60/17/0.0 |
| C | cube | centre | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.09/24/0.0 ; 0.15/25/0.0 ; 0.36/37/0.0 |
| C | cube | off6 | -0.44/1/0.0 ; -0.26/1/0.0 ; 0.13/1/0.0 | -0.65/23/0.0 ; -0.60/24/0.0 ; -0.33/28/0.0 |
| C | cube | edge2 | -0.96/1/0.0 ; -0.78/1/0.0 ; -0.40/1/0.0 | -1.12/22/0.0 ; -1.06/21/0.0 ; -0.78/29/0.0 |
| F | sphere | centre | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.17/16/0.0 ; 0.35/17/0.0 ; 0.75/29/0.0 |
| F | sphere | off6 | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.16/16/0.0 ; 0.39/11/0.0 ; 0.85/21/0.0 |
| F | sphere | edge2 | 0.12/1/0.0 ; 0.30/1/0.0 ; 0.67/1/0.0 | 0.09/11/0.0 ; 0.29/11/0.0 ; 0.70/22/0.0 |
| F | cube | centre | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.02/25/0.0 ; 0.06/34/0.0 ; 0.19/44/0.0 |
| F | cube | off6 | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.04/16/0.0 ; 0.09/25/0.0 ; 0.30/32/0.0 |
| F | cube | edge2 | 0.10/1/0.0 ; 0.28/1/0.0 ; 0.66/1/0.0 | -0.26/20/0.0 ; -0.20/22/0.0 ; 0.04/31/0.0 |
| W | sphere | centre | 0.65/1/0.0 ; 0.81/4/0.0 ; 1.09/4/0.0 | 0.79/44/0.0 ; 0.87/76/0.0 ; 1.06/109/0.0 |
| W | sphere | off6 | 0.71/2/0.0 ; 0.81/3/0.0 ; 1.11/3/0.0 | 0.78/61/0.0 ; 0.84/82/0.0 ; 1.06/91/0.0 |
| W | sphere | edge2 | 0.65/1/0.0 ; 0.82/3/0.0 ; 1.11/3/0.0 | 0.78/43/0.0 ; 0.88/61/0.0 ; 1.13/82/0.0 |
| W | cube | centre | 0.18/4/0.0 ; 0.29/6/0.0 ; 0.57/6/0.0 | 0.38/52/0.0 ; 0.45/52/0.0 ; 0.71/80/0.0 |
| W | cube | off6 | 0.25/4/0.0 ; 0.34/5/0.0 ; 0.63/6/0.0 | 0.42/45/0.0 ; 0.47/54/0.0 ; 0.70/72/0.0 |
| W | cube | edge2 | 0.25/4/0.0 ; 0.36/4/0.0 ; 0.66/4/0.0 | 0.42/41/0.0 ; 0.50/46/0.0 ; 0.79/59/0.0 |
| flat | sphere | centre | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.29/13/0.0 ; 0.38/21/0.0 ; 0.75/29/0.0 |
| flat | sphere | off6 | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.25/18/0.0 ; 0.38/21/0.0 ; 0.76/29/0.0 |
| flat | sphere | edge2 | 0.42/1/0.0 ; 0.60/1/0.0 ; 0.98/1/0.0 | 0.26/18/0.0 ; 0.41/14/0.0 ; 0.82/24/0.0 |
| flat | cube | centre | 0.14/4/0.0 ; 0.29/4/0.0 ; 0.59/4/0.0 | 0.02/25/0.0 ; 0.06/34/0.0 ; 0.19/44/0.0 |
| flat | cube | off6 | 0.14/4/0.0 ; 0.29/4/0.0 ; 0.59/4/0.0 | 0.03/26/0.0 ; 0.07/31/0.0 ; 0.23/39/0.0 |
| flat | cube | edge2 | 0.14/4/0.0 ; 0.29/4/0.0 ; 0.59/4/0.0 | 0.04/22/0.0 ; 0.08/28/0.0 ; 0.27/36/0.0 |
| bump | sphere | centre | 0.49/2/0.0 ; 0.61/2/0.0 ; 0.92/7/0.0 | 0.59/50/0.0 ; 0.68/63/0.0 ; 0.95/129/0.0 |
| bump | sphere | off6 | 0.56/4/0.0 ; 0.61/4/0.0 ; 0.92/5/0.0 | 0.80/119/0.0 ; 0.82/130/0.0 ; 0.95/151/0.0 |
| bump | sphere | edge2 | 0.50/2/0.0 ; 0.62/2/0.0 ; 0.90/5/0.0 | 0.51/43/0.0 ; 0.63/52/0.0 ; 0.89/119/0.0 |
| bump | cube | centre | 0.10/6/0.0 ; 0.21/6/0.0 ; 0.48/12/0.0 | 0.52/212/0.0 ; 0.50/206/0.0 ; 0.57/250/0.0 |
| bump | cube | off6 | 0.14/4/0.0 ; 0.29/4/0.0 ; 0.54/10/0.0 | 0.63/192/0.0 ; 0.61/186/0.0 ; 0.68/219/0.0 |
| bump | cube | edge2 | 0.14/4/0.0 ; 0.29/4/0.0 ; 0.56/8/0.0 | 0.41/92/0.0 ; 0.50/128/0.0 ; 0.63/180/0.0 |

## S2-6. The walk policy's tilted-cylinder state (2026-12-11)

Cylinder R15 × 70 mm (the walk task's object), tilted 24° about the pad's length axis, its lowest rim 2 mm from the pad's lateral edge (A6's mined state); held indenter; backing no wider than the pad (`narrow_backing`). Loads 5 / 20 N, 120 steps each. Cell: status, sink from the start height [mm] (start 0.5 mm above first contact), median active contacts, mean backing force [N], deepest active penetration [mm]. A first run with a 60 × 40 mm backing (wider than the pad) is kept in `study2_dynamic_mjw41_rig_v1.json`; there the cylinder rested on the exposed backing beside the pad.

| Pad | point 5 N | point 20 N | H 5 N | H 20 N |
|---|---|---|---|---|
| C | held, 3.42, 1, 0.00, 0.54 | held, 3.87, 1, 0.00, 0.85 | held, 3.42, 17, 0.00, 0.38 | held, 4.05, 22, 0.00, 0.75 |
| F | held, 14.04, 2, 0.63, 0.49 | fell_through | held, 10.36, 16, 0.00, 0.12 | fell_through |
| W | held, 1.49, 2, 0.00, 0.57 | held, 2.01, 3, 0.00, 0.89 | held, 1.35, 27, 0.00, 0.48 | held, 2.03, 62, 0.00, 0.68 |
| flat | held, 8.86, 1, 0.00, 0.51 | fell_through | held, 7.92, 17, 0.00, 0.23 | held, 8.83, 16, 0.00, 0.36 |
| bump | held, 1.59, 3, 0.00, 0.42 | held, 2.06, 3, 0.00, 0.68 | held, 1.10, 60, 0.00, 0.37 | held, 1.56, 73, 0.00, 0.60 |

## S2-7. Rolling and sliding (2026-12-11)

`study2_dynamic.py roll`. Object free to rotate, dragged along the pad's length by a spring on its centre (300 N/m, 3 N·s/m; a 3000 N/m spring diverges at 1/240 s with 30 g) from x = −12 to +12 mm at 8 mm/s under 5 N (ramped over 60 steps), lateral guide 300 N/m. Sphere R10; cylinder R15 × 70 mm across the width (rolls along the length). split4: the flat box in 4 colliders (seams at x = −10, 0, 10 mm). Metrics over the traverse at physics-step resolution. An R5 × 16 mm cylinder free to rotate sinks through a flat box from the start in MuJoCo-Warp collision (held, it does not; `rig_v1` file); it was replaced by the task's cylinder.

| Pad | Object | Model | depth range [mm] | drive force std / peak [N] | normal force std [N] | active-count changes /s | contact-loss events /s | backing frac | peak |vz| [mm/s] | active (median) |
|---|---|---|---|---|---|---|---|---|---|---|
| C | sphere | point | 0.023 | 0.002 / 0.02 | 0.000 | 0.0 | 0.0 | 0.00 | 1 | 1 |
| C | sphere | hydro | 0.553 | 0.123 / 0.46 | 0.281 | 133.8 | 1.9 | 0.00 | 232 | 18 |
| C | cylinder R15 | point | 0.019 | 0.013 / 0.05 | 0.002 | 0.0 | 0.0 | 0.00 | 2 | 1 |
| C | cylinder R15 | hydro | 0.009 | 0.025 / 0.11 | 0.000 | 33.9 | 0.0 | 0.00 | 0 | 15 |
| F | sphere | point | 0.000 | 0.002 / 0.02 | 0.000 | 0.0 | 0.0 | 0.00 | 0 | 1 |
| F | sphere | hydro | 1.088 | 0.110 / 0.41 | 0.387 | 166.7 | 2.9 | 0.00 | 296 | 20 |
| F | cylinder R15 | point | 1.068 | 0.010 / 0.03 | 0.262 | 0.0 | 0.0 | 0.00 | 67 | 1 |
| F | cylinder R15 | hydro | 0.017 | 0.092 / 0.16 | 0.000 | 426.2 | 0.0 | 0.00 | 0 | 18 |
| W | sphere | point | 0.363 | 0.390 / 0.95 | 0.019 | 3.5 | 0.0 | 0.00 | 43 | 5 |
| W | sphere | hydro | 33.580 | 0.643 / 6.14 | 3.409 | 546.9 | 17.6 | 0.05 | 3290 | 71 |
| W | cylinder R15 | point | 0.097 | 0.127 / 0.30 | 0.002 | 5.4 | 0.0 | 0.00 | 3 | 5 |
| W | cylinder R15 | hydro | 4.404 | 0.251 / 2.12 | 1.485 | 791.0 | 16.3 | 0.00 | 1076 | 74 |
| flat | sphere | point | 0.000 | 0.002 / 0.02 | 0.000 | 0.0 | 0.0 | 0.00 | 0 | 1 |
| flat | sphere | hydro | 0.435 | 0.103 / 0.42 | 0.251 | 144.0 | 1.9 | 0.00 | 114 | 20 |
| flat | cylinder R15 | point | 0.012 | 0.013 / 0.05 | 0.014 | 0.0 | 0.0 | 0.00 | 3 | 1 |
| flat | cylinder R15 | hydro | 0.015 | 0.082 / 0.16 | 0.000 | 347.8 | 0.0 | 0.00 | 0 | 17 |
| bump | sphere | point | 0.066 | 0.119 / 0.31 | 0.002 | 3.8 | 0.0 | 0.00 | 2 | 2 |
| bump | sphere | hydro | 1.396 | 0.264 / 1.38 | 0.760 | 806.1 | 6.1 | 0.00 | 477 | 52 |
| bump | cylinder R15 | point | 0.034 | 0.162 / 0.36 | 0.002 | 3.8 | 0.0 | 0.00 | 3 | 10 |
| bump | cylinder R15 | hydro | 1.153 | 0.216 / 0.91 | 0.669 | 874.2 | 7.0 | 0.00 | 429 | 106 |
| split4 | sphere | point | 0.155 | 0.208 / 0.38 | 0.001 | 1.3 | 0.0 | 0.00 | 3 | 2 |
| split4 | sphere | hydro | 0.753 | 0.122 / 0.39 | 0.557 | 618.9 | 7.0 | 0.00 | 250 | 26 |
| split4 | cylinder R15 | point | 0.429 | 0.326 / 0.77 | 0.316 | 5.1 | 0.0 | 0.00 | 36 | 3 |
| split4 | cylinder R15 | hydro | 0.022 | 0.038 / 0.13 | 0.000 | 193.0 | 0.0 | 0.00 | 0 | 36 |

## S2-8. Transient loading (2026-12-11)

`study2_dynamic.py transient`. Held indenter. step: 5 N applied at once on an object 0.3 mm above the face; 0.1 / 0.3: the object starts 2 mm above moving down at that speed under the same 5 N (set through the free joint's coordinates). 240 steps. Cell: peak depth / final depth [mm], overshoot, settling time to within 0.02 mm of final [ms], backing fraction, peak contact force [N].

| Pad | Object | Start | point | hydroelastic |
|---|---|---|---|---|
| C | sphere | step | 3.40 / 0.60, 2.80, 58, 0.00, 9.5 | 1.05 / 0.45, 0.60, 228, 0.00, 11.7 |
| C | sphere | 0.1 | 2.42 / 0.60, 1.82, 50, 0.00, 9.7 | 1.11 / 0.45, 0.66, 374, 0.00, 17.2 |
| C | sphere | 0.3 | 3.38 / 0.60, 2.79, 58, 0.00, 10.9 | 1.06 / 0.46, 0.61, 325, 0.00, 16.0 |
| C | cube | step | 3.40 / 0.60, 2.80, 58, 0.00, 9.5 | 0.39 / 0.16, 0.23, 147, 0.00, 12.8 |
| C | cube | 0.1 | 2.42 / 0.60, 1.82, 50, 0.00, 9.7 | 0.59 / 0.16, 0.43, 162, 0.00, 22.3 |
| C | cube | 0.3 | 3.38 / 0.60, 2.79, 58, 0.00, 10.9 | 0.55 / 0.16, 0.39, 217, 0.00, 20.0 |
| F | sphere | step | 3.40 / 0.60, 2.80, 58, 0.00, 9.5 | 0.77 / 0.41, 0.36, 35, 0.00, 10.7 |
| F | sphere | 0.1 | 2.42 / 0.60, 1.82, 50, 0.00, 9.7 | 1.18 / 0.41, 0.77, 43, 0.00, 15.7 |
| F | sphere | 0.3 | 3.38 / 0.60, 2.79, 58, 0.00, 10.9 | 0.98 / 0.41, 0.57, 258, 0.00, 17.0 |
| F | cube | step | 3.40 / 0.60, 2.80, 58, 0.00, 9.5 | 0.27 / 0.06, 0.22, 108, 0.00, 16.3 |
| F | cube | 0.1 | 2.42 / 0.60, 1.82, 50, 0.00, 9.7 | 0.33 / 0.06, 0.28, 122, 0.00, 30.4 |
| F | cube | 0.3 | 3.38 / 0.60, 2.79, 58, 0.00, 10.9 | 0.39 / 0.06, 0.33, 173, 0.00, 21.5 |
| W | sphere | step | 3.27 / 0.81, 2.46, 42, 0.00, 9.7 | 1.25 / 1.00, 0.26, 106, 0.00, 13.4 |
| W | sphere | 0.1 | 2.41 / 0.81, 1.60, 42, 0.00, 9.7 | 1.54 / 1.02, 0.52, 71, 0.00, 19.5 |
| W | sphere | 0.3 | 3.31 / 0.81, 2.50, 42, 0.00, 11.0 | 1.81 / 0.97, 0.84, 106, 0.00, 23.0 |
| W | cube | step | 3.81 / 0.34, 3.47, 367, 0.00, 9.2 | 0.64 / 0.56, 0.08, 225, 0.00, 15.8 |
| W | cube | 0.1 | 2.70 / 0.33, 2.37, 142, 0.00, 9.5 | 0.68 / 0.57, 0.11, 454, 0.00, 19.6 |
| W | cube | 0.3 | 3.92 / 0.34, 3.58, 375, 0.00, 10.7 | 0.96 / 0.63, 0.33, 740, 0.00, 30.5 |
| flat | sphere | step | 3.40 / 0.60, 2.80, 58, 0.00, 9.5 | 0.77 / 0.41, 0.36, 218, 0.00, 10.2 |
| flat | sphere | 0.1 | 2.42 / 0.60, 1.82, 50, 0.00, 9.7 | 1.18 / 0.41, 0.77, 339, 0.00, 15.7 |
| flat | sphere | 0.3 | 3.38 / 0.60, 2.79, 58, 0.00, 10.9 | 1.00 / 0.41, 0.59, 100, 0.00, 17.0 |
| flat | cube | step | 3.36 / 0.29, 3.06, 79, 0.00, 9.6 | 0.27 / 0.06, 0.22, 107, 0.00, 16.3 |
| flat | cube | 0.1 | 2.35 / 0.29, 2.06, 75, 0.00, 9.8 | 0.33 / 0.06, 0.28, 122, 0.00, 30.4 |
| flat | cube | 0.3 | 3.34 / 0.29, 3.04, 79, 0.00, 11.0 | 0.39 / 0.06, 0.33, 168, 0.00, 21.5 |
| bump | sphere | step | 3.13 / 0.64, 2.49, 83, 0.00, 10.0 | 0.87 / 0.85, 0.01, 999, 0.00, 9.9 |
| bump | sphere | 0.1 | 2.36 / 0.64, 1.72, 142, 0.00, 9.8 | 0.95 / 0.70, 0.25, 1000, 0.00, 16.1 |
| bump | sphere | 0.3 | 3.25 / 0.64, 2.61, 104, 0.00, 11.1 | 1.75 / 0.89, 0.86, 598, 0.00, 23.8 |
| bump | cube | step | 3.95 / 2.88, 1.07, 721, 0.00, 9.0 | 0.67 / 0.53, 0.15, 739, 0.00, 14.7 |
| bump | cube | 0.1 | 2.57 / 0.22, 2.35, 767, 0.00, 9.7 | 1.00 / 0.80, 0.20, 655, 0.00, 24.8 |
| bump | cube | 0.3 | 3.81 / 2.88, 0.93, 721, 0.00, 10.8 | 0.95 / 0.78, 0.18, 625, 0.00, 30.4 |

## S2-9. Computational cost in the training setting (2026-12-11)

`study2_cost.py`; data `study2_cost_mjw41.json`. Held sphere at 5 N per world, replicated; point: MuJoCo-Warp 4.1 collision, training model, 1 step of 1/240 s, nconmax 96 / njmax 768 per world; hydroelastic: 4 substeps, 512 / 3072. 100 warm-up steps, 300 steps replayed as a CUDA graph. GPU alone; CPU load average 1.6 at start (other sessions' CPU jobs).

| Pad | Model | Worlds | ms / physics step | world-steps /s | memory [MB] | contacts reported / active per world | buffer use |
|---|---|---|---|---|---|---|---|
| C | point | 1 | 0.171 | 5845 | 1 | 2.0 / 1.0 | 0.02 |
| C | point | 128 | 0.197 | 650839 | 71 | 2.0 / 1.0 | 0.02 |
| C | point | 1024 | 0.267 | 3833636 | 569 | 2.0 / 1.0 | 0.02 |
| C | point | 4096 | 0.534 | 7669434 | 2275 | 2.0 / 1.0 | 0.02 |
| C | hydro | 1 | 1.321 | 757 | 94 | 30.0 / 18.0 | 0.06 |
| C | hydro | 128 | 2.933 | 43639 | 3498 | 30.1 / 18.1 | 0.06 |
| F | point | 1 | 0.183 | 5476 | 1 | 2.0 / 1.0 | 0.02 |
| F | point | 128 | 0.211 | 605658 | 71 | 2.0 / 1.0 | 0.02 |
| F | point | 1024 | 0.271 | 3776469 | 569 | 2.0 / 1.0 | 0.02 |
| F | point | 4096 | 0.515 | 7961116 | 2275 | 2.0 / 1.0 | 0.02 |
| F | hydro | 1 | 1.368 | 731 | 94 | 38.0 / 22.0 | 0.07 |
| F | hydro | 128 | 3.118 | 41053 | 3498 | 37.5 / 21.5 | 0.07 |
| W | point | 1 | 0.193 | 5191 | 1 | 27.0 / 4.0 | 0.28 |
| W | point | 128 | 0.250 | 512865 | 73 | 27.0 / 4.0 | 0.28 |
| W | point | 1024 | 0.355 | 2882042 | 585 | 27.0 / 4.0 | 0.28 |
| W | point | 4096 | 0.848 | 4833020 | 2337 | 27.0 / 4.0 | 0.28 |
| W | hydro | 1 | 1.953 | 512 | 139 | 274.0 / 101.0 | 0.54 |
| W | hydro | 128 | 13.213 | 9687 | 9339 | 273.6 / 96.6 | 0.53 |
| flat | point | 1 | 0.153 | 6535 | 0 | 2.0 / 1.0 | 0.02 |
| flat | point | 128 | 0.176 | 728746 | 17 | 2.0 / 1.0 | 0.02 |
| flat | point | 1024 | 0.260 | 3939485 | 138 | 2.0 / 1.0 | 0.02 |
| flat | point | 4096 | 0.512 | 7994025 | 552 | 2.0 / 1.0 | 0.02 |
| flat | hydro | 1 | 1.272 | 786 | 93 | 38.0 / 22.0 | 0.07 |
| flat | hydro | 128 | 3.156 | 40555 | 3498 | 37.4 / 21.4 | 0.07 |
| bump | point | 1 | 0.153 | 6516 | 0 | 52.0 / 2.0 | 0.54 |
| bump | point | 128 | 0.184 | 695857 | 21 | 52.0 / 2.0 | 0.54 |
| bump | point | 1024 | 0.285 | 3595688 | 169 | 52.0 / 2.0 | 0.54 |
| bump | point | 4096 | 0.649 | 6315882 | 675 | 52.0 / 2.0 | 0.54 |
| bump | hydro | 1 | 2.044 | 489 | 797 | 299.0 / 107.0 | 0.58 |
| bump | hydro | 128 | out of GPU memory | | | | |

## S2-10. Doubled-stiffness instability (2026-12-11)

Flat box, 10 mm cube, held indenter, point (MuJoCo-Warp 4.1, training model), ke = 20,477 (calibrated) and 40,954 N/m:

| ke | 2 N | 5 N | 20 N |
|---|---|---|---|
| × 1 | depth 0.050, std 0, 4 active | 0.114, std 0 | 0.352, std 0, no backing |
| × 2 | 0.421, std 0.444, vz up to 270 mm/s | 0.833, std 1.025, vz up to 624 mm/s | 9.02 (through the pad), 4 backing contacts, backing force 2,467 N |

The training model fixes kd = 2/0.012, so doubling ke keeps the solref time constant at 12 ms (above 2 dt = 8.3 ms) and lowers the damping ratio from 1 to about 0.41; the stiffness time scale τζ = 1/√ke drops to 4.9 ms, near the 4.2 ms step. The cube has 4 active contacts whose stiffnesses add; a sphere at the same doubled stiffness (S2-2) was stable. The mechanism (under-damping, contact multiplicity, step size) is not separated further.


## MultiCCD labelling (2026-12-11)

All point-contact results above (S2-1 to S2-10) and the P0 runs below up to S2-14 use MuJoCo-Warp collision with **multi-CCD OFF** (`disableflags` contains `mjDSBL_MULTICCD` = 524288), as in the training environment (Isaac Lab `MJWarpSolverCfg.enable_multiccd = False`). Box–box and other specialized pairs still produce several contacts with it off. From S2-15 on, `SIT_MULTICCD=0|1` selects it; the effective flag is read back from the converted model (`curvature.effective_config`).

## S2-11. Bump lodging after a sudden load (MultiCCD OFF, 2026-12-11)

10 mm cube on the bump pad, 5 N applied at once (`transient` step). Step 0: the cube moves 2.8 mm with no active contact (it starts 0.3 mm above, so no contact is active in that step); it passes the 0.8 mm bump tops and rests on the base box at its four corners (2 mm penetration, 40 N each) with bumps inside it pushing sideways (normals ±x). Peak / final depth versus physics step:

| Physics step | bump cube | flat sphere | W cube |
|---|---|---|---|
| 1/240 s (training) | 3.95 / 2.88 | 3.40 / 0.60 | 3.81 / 0.34 |
| 1/480 s | 1.53 / 0.21 | 1.56 / 0.60 | 1.58 / 0.33 |
| 1/960 s | 1.67 / 0.21 | 1.69 / 0.60 | 1.71 / 0.32 |

## S2-12. Opposing contacts (MultiCCD OFF, 2026-12-11)

`study2_opposing.py`; data `study2_opposing_mjw41.json` (Newton 1.9 / MJWarp 4.1) and `study2_opposing_mjw312.json` (Newton 1.6.1 / MJWarp 3.12, point only). Bottom pad static; top pad the same morphology face-down on a 0.1 kg body: squeeze (translation only, pressed by F) or hinge (revolute 25 mm behind the pad, torque giving F at the pad's middle). Object free. Both backings narrow. Cell: status; object drift [mm]; peak spin [rad/s]; median active contacts; contact-count changes /s; backing fraction; deepest active penetration [mm].

| Kind | Pad | Object | F [N] | point 4.1 | hydro 4.1 | point 3.12 |
|---|---|---|---|---|---|---|
| squeeze | C | sphere | 5 | 0.0; 0.0; 2; 0; 0.0; 0.7 | 0.0; 0.4; 33; 104; 0.0; 0.5 | 0.0; 0.0; 2; 0; 0.0; 0.7 |
| squeeze | C | sphere | 20 | 1.4; 4.6; 2; 0; 0.0; 1.3 | 0.7; 0.3; 55; 229; 0.0; 0.9 | 1.4; 4.6; 2; 0; 0.0; 1.3 |
| squeeze | C | cube | 5 | 0.6; 64.8; 2; 154; 0.5; 6.5 | 0.0; 0.0; 49; 893; 0.0; 0.2 | 5.0; 105.7; 2; 20; 0.0; 9.1 |
| squeeze | C | cube | 20 | 9.9; 189.8; 3; 106; 0.5; 8.4 | 0.0; 0.0; 74; 76; 0.0; 0.4 | ejected |
| squeeze | C | cylinder R15 | 5 | 0.0; 0.0; 2; 0; 0.0; 0.7 | 0.0; 0.0; 30; 0; 0.0; 0.3 | 0.0; 0.0; 2; 0; 0.0; 0.7 |
| squeeze | C | cylinder R15 | 20 | 0.6; 3.1; 2; 0; 0.0; 1.3 | 0.0; 0.0; 47; 311; 0.0; 0.6 | 0.5; 2.9; 2; 0; 0.0; 1.3 |
| squeeze | F | sphere | 5 | 0.0; 0.0; 2; 0; 0.0; 0.7 | 0.0; 0.2; 41; 43; 0.0; 0.4 | 0.0; 0.0; 2; 0; 0.0; 0.7 |
| squeeze | F | sphere | 20 | 0.0; 0.0; 2; 0; 0.0; 1.3 | 0.5; 0.2; 56; 120; 0.0; 0.8 | 0.0; 0.0; 2; 0; 0.0; 1.3 |
| squeeze | F | cube | 5 | 2.9; 90.9; 4; 99; 1.0; 6.6 | 0.0; 0.0; 59; 884; 0.0; 0.1 | 0.4; 35.4; 2; 0; 1.0; 7.6 |
| squeeze | F | cube | 20 | ejected | 0.0; 0.1; 78; 789; 0.0; 0.2 | 1.2; 35.3; 2; 0; 1.0; 7.5 |
| squeeze | F | cylinder R15 | 5 | 0.3; 5.3; 2; 0; 0.0; 1.1 | 0.0; 0.0; 45; 457; 0.0; 0.2 | 0.1; 3.6; 2; 0; 0.0; 1.0 |
| squeeze | F | cylinder R15 | 20 | 0.1; 26.0; 2; 0; 0.0; 4.2 | 0.0; 0.1; 48; 525; 0.0; 0.4 | 1.5; 25.6; 2; 0; 0.0; 4.1 |
| squeeze | W | sphere | 5 | 0.0; 0.0; 8; 0; 0.0; 0.7 | 0.1; 0.0; 159; 551; 0.0; 0.7 | 0.0; 0.0; 8; 0; 0.0; 0.7 |
| squeeze | W | sphere | 20 | 0.1; 0.0; 8; 0; 0.0; 1.0 | 0.2; 0.1; 249; 712; 0.0; 0.7 | 0.1; 0.0; 8; 0; 0.0; 1.0 |
| squeeze | W | cube | 5 | 0.0; 0.0; 12; 0; 0.0; 0.4 | 0.1; 0.0; 141; 184; 0.0; 0.5 | 0.0; 0.0; 12; 0; 0.0; 0.4 |
| squeeze | W | cube | 20 | 0.0; 0.0; 12; 0; 0.0; 0.7 | 0.0; 0.1; 210; 357; 0.0; 0.7 | 0.0; 0.0; 12; 0; 0.0; 0.7 |
| squeeze | W | cylinder R15 | 5 | 0.0; 0.0; 10; 0; 0.0; 0.3 | 0.5; 0.2; 244; 522; 0.0; 0.5 | 0.0; 0.0; 10; 0; 0.0; 0.3 |
| squeeze | W | cylinder R15 | 20 | 0.0; 0.0; 10; 0; 0.0; 0.6 | 0.8; 0.3; 376; 932; 0.0; 0.7 | 0.0; 0.0; 10; 0; 0.0; 0.6 |
| squeeze | flat | sphere | 5 | 0.0; 0.0; 2; 0; 0.0; 0.7 | 0.0; 0.1; 41; 57; 0.0; 0.4 | 0.0; 0.0; 2; 0; 0.0; 0.7 |
| squeeze | flat | sphere | 20 | 0.0; 0.0; 2; 0; 0.0; 1.3 | 0.5; 0.2; 56; 114; 0.0; 0.8 | 0.0; 0.0; 2; 0; 0.0; 1.3 |
| squeeze | flat | cube | 5 | 0.0; 0.0; 8; 0; 0.0; 0.4 | 0.0; 0.0; 59; 875; 0.0; 0.1 | 0.0; 0.0; 8; 0; 0.0; 0.4 |
| squeeze | flat | cube | 20 | 0.0; 0.0; 8; 0; 0.0; 0.7 | 0.0; 0.1; 78; 851; 0.0; 0.2 | 0.0; 0.0; 8; 0; 0.0; 0.7 |
| squeeze | flat | cylinder R15 | 5 | 0.3; 7.4; 2; 0; 0.0; 1.8 | 0.0; 0.0; 44; 568; 0.0; 0.1 | 0.3; 7.4; 2; 0; 0.0; 1.8 |
| squeeze | flat | cylinder R15 | 20 | 0.3; 31.6; 2; 0; 0.0; 6.9 | 0.0; 0.0; 48; 599; 0.0; 0.3 | 1.4; 31.6; 2; 0; 0.0; 7.0 |
| squeeze | bump | sphere | 5 | 0.0; 0.0; 4; 0; 0.0; 0.5 | out of GPU memory | 0.0; 0.0; 4; 0; 0.0; 0.5 |
| squeeze | bump | sphere | 20 | 0.0; 0.0; 14; 1; 0.0; 0.8 | out of GPU memory | 0.0; 0.0; 14; 1; 0.0; 0.8 |
| squeeze | bump | cube | 5 | 0.0; 0.0; 12; 0; 0.0; 0.3 | out of GPU memory | 0.0; 0.0; 12; 0; 0.0; 0.3 |
| squeeze | bump | cube | 20 | 0.0; 0.0; 24; 0; 0.0; 0.5 | out of GPU memory | 0.0; 0.0; 24; 0; 0.0; 0.5 |
| squeeze | bump | cylinder R15 | 5 | 0.0; 0.0; 20; 0; 0.0; 0.2 | out of GPU memory | 0.0; 0.0; 20; 0; 0.0; 0.2 |
| squeeze | bump | cylinder R15 | 20 | 0.0; 0.0; 20; 0; 0.0; 0.5 | out of GPU memory | 0.0; 0.0; 20; 0; 0.0; 0.5 |
| hinge | C | sphere | 5 | 0.0; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 33; 31; 0.0; 0.5 | 0.0; 0.0; 2; 0; 0.0; 0.6 |
| hinge | C | sphere | 20 | 0.0; 0.0; 2; 0; 0.0; 1.1 | 0.0; 0.0; 53; 44; 0.0; 0.9 | 0.0; 0.0; 2; 0; 0.0; 1.1 |
| hinge | C | cube | 5 | 0.1; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 55; 70; 0.0; 0.2 | 0.1; 0.0; 2; 0; 0.0; 0.6 |
| hinge | C | cube | 20 | 0.2; 0.0; 2; 0; 0.0; 1.0 | 0.0; 0.0; 75; 78; 0.0; 0.5 | 0.2; 0.0; 2; 0; 0.0; 1.0 |
| hinge | C | cylinder R15 | 5 | 0.0; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 31; 49; 0.0; 0.3 | 0.0; 0.0; 2; 0; 0.0; 0.6 |
| hinge | C | cylinder R15 | 20 | 0.0; 0.0; 2; 0; 0.0; 1.1 | 0.0; 0.0; 40; 42; 0.0; 0.6 | 0.0; 0.0; 2; 0; 0.0; 1.1 |
| hinge | F | sphere | 5 | 0.0; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 40; 53; 0.0; 0.4 | 0.0; 0.0; 2; 0; 0.0; 0.6 |
| hinge | F | sphere | 20 | 0.0; 0.0; 2; 0; 0.0; 1.1 | 0.0; 0.0; 55; 165; 0.0; 0.8 | 0.0; 0.0; 2; 0; 0.0; 1.1 |
| hinge | F | cube | 5 | 0.1; 0.0; 2; 0; 0.0; 0.6 | 0.2; 0.0; 64; 207; 0.0; 0.2 | 0.1; 0.0; 2; 0; 0.0; 0.6 |
| hinge | F | cube | 20 | 0.0; 0.0; 2; 0; 0.0; 1.0 | 0.0; 0.0; 82; 764; 0.0; 0.3 | 0.0; 0.0; 2; 0; 0.0; 1.0 |
| hinge | F | cylinder R15 | 5 | 0.1; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 47; 103; 0.0; 0.2 | 0.1; 0.0; 2; 0; 0.0; 0.6 |
| hinge | F | cylinder R15 | 20 | 0.1; 0.0; 2; 0; 0.0; 1.1 | 0.0; 0.0; 50; 31; 0.0; 0.3 | 0.1; 0.0; 2; 0; 0.0; 1.1 |
| hinge | W | sphere | 5 | 0.1; 0.0; 8; 0; 0.0; 0.6 | 0.0; 0.0; 167; 568; 0.0; 0.7 | 0.1; 0.0; 8; 0; 0.0; 0.6 |
| hinge | W | sphere | 20 | 0.1; 0.0; 9; 0; 0.0; 0.9 | 0.1; 0.0; 255; 693; 0.0; 0.7 | 0.1; 0.0; 9; 0; 0.0; 0.9 |
| hinge | W | cube | 5 | 0.0; 0.0; 10; 1; 0.0; 0.4 | 0.0; 0.0; 132; 115; 0.0; 0.5 | 0.0; 0.0; 10; 1; 0.0; 0.4 |
| hinge | W | cube | 20 | 0.0; 0.0; 12; 0; 0.0; 0.7 | 0.0; 0.0; 197; 309; 0.0; 0.7 | 0.0; 0.0; 12; 0; 0.0; 0.7 |
| hinge | W | cylinder R15 | 5 | 0.0; 0.0; 10; 0; 0.0; 0.4 | 0.2; 7.9; 210; 729; 0.0; 0.6 | 0.0; 0.0; 10; 0; 0.0; 0.4 |
| hinge | W | cylinder R15 | 20 | 0.0; 0.0; 10; 0; 0.0; 0.7 | 0.0; 0.0; 373; 878; 0.0; 0.7 | 0.0; 0.0; 10; 0; 0.0; 0.7 |
| hinge | flat | sphere | 5 | 0.0; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 40; 70; 0.0; 0.4 | 0.0; 0.0; 2; 0; 0.0; 0.6 |
| hinge | flat | sphere | 20 | 0.0; 0.0; 2; 0; 0.0; 1.1 | 0.0; 0.0; 55; 132; 0.0; 0.8 | 0.0; 0.0; 2; 0; 0.0; 1.1 |
| hinge | flat | cube | 5 | 0.0; 0.0; 8; 0; 0.0; 0.4 | 0.4; 0.0; 63; 188; 0.0; 0.2 | 0.0; 0.0; 6; 0; 0.0; 0.5 |
| hinge | flat | cube | 20 | 0.0; 0.0; 8; 0; 0.0; 0.7 | 0.0; 0.0; 82; 753; 0.0; 0.3 | 0.0; 0.1; 6; 79; 0.0; 0.7 |
| hinge | flat | cylinder R15 | 5 | 0.1; 0.0; 2; 0; 0.0; 0.6 | 0.0; 0.0; 39; 92; 0.0; 0.1 | 0.1; 0.0; 2; 0; 0.0; 0.6 |
| hinge | flat | cylinder R15 | 20 | 0.1; 0.0; 2; 0; 0.0; 1.1 | 0.0; 0.0; 49; 56; 0.0; 0.3 | 0.1; 0.0; 2; 0; 0.0; 1.1 |
| hinge | bump | sphere | 5 | 0.0; 0.0; 4; 0; 0.0; 0.5 | out of GPU memory | 0.0; 0.0; 4; 0; 0.0; 0.5 |
| hinge | bump | sphere | 20 | 0.0; 0.0; 12; 2; 0.0; 0.8 | out of GPU memory | 0.0; 0.0; 12; 2; 0.0; 0.8 |
| hinge | bump | cube | 5 | 0.0; 0.0; 12; 0; 0.0; 0.3 | out of GPU memory | 0.0; 0.0; 12; 0; 0.0; 0.3 |
| hinge | bump | cube | 20 | 0.0; 0.0; 21; 0; 0.0; 0.5 | out of GPU memory | 0.0; 0.0; 21; 0; 0.0; 0.5 |
| hinge | bump | cylinder R15 | 5 | 0.0; 0.0; 20; 0; 0.0; 0.2 | out of GPU memory | 0.0; 0.0; 20; 0; 0.0; 0.2 |
| hinge | bump | cylinder R15 | 20 | 0.0; 0.0; 20; 0; 0.0; 0.5 | out of GPU memory | 0.0; 0.0; 20; 0; 0.0; 0.5 |

## S2-13. Full-hand contact buffer (MultiCCD OFF, 2026-12-11)

`hand_buffer.py`; data `study2_hand_buffer_{V1B,V1CB,V1W}.json`. Isaac Lab finger-walk evaluation tasks, 64 environments, scripted walk, 300 control steps; per environment and control step, contacts reported by MuJoCo-Warp and contacts with normal force > 1e-4 N.

| Hand | buffer per env | reported median / p99 / max | active median / p99 / max | overflow |
|---|---|---|---|---|
| V1B | 256 | 62 / 71 / 72 | 3 / 6 / 6 | none |
| V1CB | 256 | 56 / 62 / 63 | 3 / 6 / 7 | none |
| V1W | 600 | 410 / 410 / 410 | 7 / 12 / 13 | none |

## S2-14. Training-engine reproduction (MuJoCo-Warp 3.12, MultiCCD OFF, 2026-12-11)

Data `study2_dynamic_mjw312.json`, `study2_angle_train_mjw312.json`; same scripts in the Isaac Lab environment's Python (Newton 1.6.1), point only. Against MuJoCo-Warp 4.1: 75 of 77 location/tilted-cylinder/roll/transient conditions agree in status and within 0.05 mm (split4 cylinder roll depth range differs by 1.07 mm); 25 of 27 directional-loading conditions agree (W at 60°: sphere slide distance differs by 1.1 mm, cylinder held in 3.12 and left in 4.1). Opposing-contact anomalies (S2-12) reproduce in class: C/F cube squeeze spins and penetrates or is ejected; F and flat cylinder at 20 N spin 26–32 rad/s with 4–7 mm penetration; W and bump stable.

## Sliding with a spring drive (superseded, MultiCCD OFF, 2026-12-11)

Data `study2_slide_spring_v1.json` (5 and 20 N) and the `slide|` entries of `study2_dynamic_mjw41.json` (1 and 2 N): the object, orientation held, dragged by a 300 N/m spring. At 5–20 N the spring could not exceed static friction (objects barely moved); at 1–2 N they moved with stick-slip and ended 0–8 mm short of the 24 mm path. Kept as records; replaced by the prescribed-velocity test (S2-17).

## S2-15. MultiCCD screening A1: contact generation and static indentation (2026-12-11)

`study2_multiccd_screen.py`; data `study2_multiccd_screen_mccd{0,1}.json`. Held indenter, nominal training model, MuJoCo-Warp 4.1 collision, loads 2 / 5 / 20 N; only `enable_multiccd` differs (effective flag read back). Cell: depth [mm] at 2 / 5 / 20 N (active contacts); every active contact's position, normal and force is in the data. No backing contact in any case.

| Pad | Object | OFF | ON |
|---|---|---|---|
| C | sphere | 0.418 / 0.598 / 0.978 (1/1/1) | 0.418 / 0.598 / 0.978 (1/1/1) |
| C | cylinder_across | 0.418 / 0.598 / 0.978 (1/1/1) | 0.295 / 0.481 / 0.778 (2/2/2) |
| C | cylinder_along | 0.418 / 0.598 / 0.978 (1/1/1) | 0.264 / 0.451 / 0.978 (2/2/1) |
| C | cube | 0.418 / 0.598 / 0.978 (1/1/1) | 0.177 / 0.326 / 0.621 (4/4/4) |
| C | bar | 0.418 / 0.598 / 0.978 (1/1/1) | 0.177 / 0.326 / 0.621 (4/4/4) |
| F | sphere | 0.418 / 0.598 / 0.978 (1/1/1) | 0.418 / 0.598 / 0.978 (1/1/1) |
| F | cylinder_across | 0.418 / 0.598 / 0.978 (1/1/1) | 0.263 / 0.450 / 0.746 (2/2/2) |
| F | cylinder_along | 0.418 / 0.598 / 0.978 (1/1/1) | 0.263 / 0.450 / 0.746 (2/2/2) |
| F | cube | 0.418 / 0.598 / 0.978 (1/1/1) | 0.144 / 0.293 / 0.589 (4/4/4) |
| F | bar | 0.418 / 0.598 / 0.978 (1/1/1) | 0.144 / 0.293 / 0.589 (4/4/4) |
| flat | sphere | 0.418 / 0.598 / 0.978 (1/1/1) | 0.418 / 0.598 / 0.978 (1/1/1) |
| flat | cylinder_across | 0.418 / 0.598 / 0.978 (1/1/1) | 0.263 / 0.450 / 0.746 (2/2/2) |
| flat | cylinder_along | 0.418 / 0.598 / 0.978 (1/1/1) | 0.263 / 0.451 / 0.746 (2/2/2) |
| flat | cube | 0.144 / 0.293 / 0.589 (4/4/4) | 0.144 / 0.293 / 0.589 (4/4/4) |
| flat | bar | 0.144 / 0.293 / 0.589 (4/4/4) | 0.144 / 0.293 / 0.589 (4/4/4) |
| W | sphere | 0.650 / 0.812 / 1.089 (1/4/4) | 0.650 / 0.812 / 1.089 (1/4/4) |
| W | cylinder_across | 0.429 / 0.504 / 0.811 (5/5/6) | 0.429 / 0.504 / 0.811 (5/5/7) |
| W | cylinder_along | 0.263 / 0.451 / 0.748 (2/2/2) | 0.263 / 0.451 / 0.748 (2/2/2) |
| W | cube | 0.184 / 0.291 / 0.569 (4/6/6) | 0.184 / 0.291 / 0.569 (4/6/6) |
| W | bar | 0.117 / 0.217 / 0.450 (5/10/10) | 0.117 / 0.217 / 0.450 (5/10/10) |
| bump | sphere | 0.485 / 0.610 / 0.916 (2/2/7) | 0.485 / 0.610 / 0.916 (2/2/7) |
| bump | cylinder_across | 0.425 / 0.428 / 0.660 (10/10/10) | 0.425 / 0.428 / 0.660 (10/10/10) |
| bump | cylinder_along | 0.144 / 0.293 / 0.589 (4/4/4) | 0.144 / 0.293 / 0.589 (4/4/4) |
| bump | cube | 0.098 / 0.212 / 0.476 (6/6/12) | 0.098 / 0.212 / 0.476 (6/6/12) |
| bump | bar | 0.059 / 0.134 / 0.387 (10/10/20) | 0.059 / 0.134 / 0.387 (10/10/20) |

Nominal P − H RMS over 5 objects × 3 loads [mm] (H from S2-2) and bar/sphere depth ratio at 5 N:

| Pad | OFF RMS | ON RMS | P bar/sphere OFF | ON | H |
|---|---|---|---|---|---|
| C | 0.369 | 0.213 | 1.00 | 0.54 | 0.43 |
| F | 0.478 | 0.259 | 1.00 | 0.49 | 0.14 |
| flat | 0.357 | 0.274 | 0.49 | 0.49 | 0.11 |
| W | 0.156 | 0.156 | 0.27 | 0.27 | 0.47 |
| bump | 0.205 | 0.205 | 0.22 | 0.22 | 0.54 |

## S2-16. MultiCCD screening A2: computational cost (2026-12-11)

`study2_cost.py`; data `study2_cost_mjw41.json` (OFF sphere), `study2_cost_mccd0_cube.json` (OFF cube), `study2_cost_mccd1.json` (ON). Point, training model, MuJoCo-Warp 4.1, CUDA graph, GPU alone, CPU load 1.3–1.9. The held object is pressed with 5 N applied at once, so bump and W cubes can lodge (S2-11): their rows reflect that state. Cell: ms per physics step; M world-steps/s; memory [MB]; reported / active contacts per world; final depth [mm].

| Pad | Object | Worlds | OFF | ON |
|---|---|---|---|---|
| C | sphere | 128 | 0.197; 0.65; 71; 2/1; 0.60 | 0.201; 0.64; 71; 2/1; 0.60 |
| C | sphere | 4096 | 0.534; 7.67; 2275; 2/1; 0.60 | 0.510; 8.03; 2275; 2/1; 0.60 |
| C | cube | 128 | 0.271; 0.47; 77; 2/1; 0.60 | 0.319; 0.40; 107; 5/4; 0.33 |
| C | cube | 4096 | 0.609; 6.73; 2470; 2/1; 0.60 | 0.694; 5.90; 3415; 5/4; 0.33 |
| F | sphere | 128 | 0.211; 0.61; 71; 2/1; 0.60 | 0.206; 0.62; 71; 2/1; 0.60 |
| F | sphere | 4096 | 0.515; 7.96; 2275; 2/1; 0.60 | 0.514; 7.96; 2275; 2/1; 0.60 |
| F | cube | 128 | 0.239; 0.54; 77; 2/1; 0.60 | 0.266; 0.48; 92; 5/4; 0.29 |
| F | cube | 4096 | 0.569; 7.20; 2470; 2/1; 0.60 | 0.645; 6.35; 2932; 5/4; 0.29 |
| W | sphere | 128 | 0.250; 0.51; 73; 27/4; 0.81 | 0.239; 0.54; 73; 27/4; 0.81 |
| W | sphere | 4096 | 0.848; 4.83; 2337; 27/4; 0.81 | 0.852; 4.81; 2337; 27/4; 0.81 |
| W | cube | 128 | 0.328; 0.39; 80; 27/6; 0.33 | 0.566; 0.23; 83; 47/28; 4.01 |
| W | cube | 4096 | 1.884; 2.17; 2532; 27/6; 0.33 | 4.658; 0.88; 2652; 47/28; 4.01 |
| flat | sphere | 128 | 0.176; 0.73; 17; 2/1; 0.60 | 0.175; 0.73; 17; 2/1; 0.60 |
| flat | sphere | 4096 | 0.512; 7.99; 552; 2/1; 0.60 | 0.512; 7.99; 552; 2/1; 0.60 |
| flat | cube | 128 | 0.221; 0.58; 48; 5/4; 0.29 | 0.220; 0.58; 48; 5/4; 0.29 |
| flat | cube | 4096 | 0.572; 7.16; 1530; 5/4; 0.29 | 0.574; 7.13; 1530; 5/4; 0.29 |
| bump | sphere | 128 | 0.184; 0.70; 21; 52/2; 0.64 | 0.181; 0.71; 21; 52/2; 0.64 |
| bump | sphere | 4096 | 0.649; 6.32; 675; 52/2; 0.64 | 0.665; 6.16; 675; 52/2; 0.64 |
| bump | cube | 128 | 0.255; 0.50; 52; 55/16; 2.78 | 0.255; 0.50; 52; 55/16; 2.78 |
| bump | cube | 4096 | 1.497; 2.74; 1653; 55/16; 2.78 | 1.492; 2.75; 1653; 55/16; 2.78 |

## S2-17. Prescribed-velocity sliding in plain MuJoCo 4.1, CPU and MuJoCo-Warp (2026-12-11)

`mjcf_slide.py`; data `study2_mjcf_slide_mj41.json` (flat box, CPU and Warp), `study2_mjcf_slide_pads_mj41.json` (F and C hulls from `pad_mesh`, CPU). One MJCF, no Newton conversion. The object rides on two slide joints: x driven by a velocity actuator (kv 3000; the speed command ramped 0 → 8 mm/s over 60 steps, since a step in the command launches the object through the elliptic friction cone), z free; no y or rotation. Normal load F as an external force (ramped over 60 steps), 60 settle steps. Training contact model (solref 0.012 / 1, solimp (0.95, 0.99, 0.001, 0.5, 2), condim 4 with torsional 0.003 m, friction pad 1.3 / object 0.5, elliptic, impratio 1000, Newton solver 100 iterations, dt 1/240 s) with margin 0 and gap 0 (in plain MJCF, the training gap of 10 mm with margin 0 activates contacts only beyond 10 mm of penetration, and margin 10 mm makes objects float; Newton handles its gap differently). Expected friction reaction: 1.3 × (F + 0.294 N weight). Metrics after the speed ramp.

| Engine | Pad | Object | MultiCCD | F [N] | travel [mm] | depth [mm] | height range [mm] | active contacts (min–max) | active-count changes /s | reaction mean ± std [N] (expected) |
|---|---|---|---|---|---|---|---|---|---|---|
| cpu | flat | cube | OFF | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| cpu | flat | cube | OFF | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| cpu | flat | cube | OFF | 5 | 17.2 | 0.207 | 2.873 | 4–4 | 0.0 | 6.04 ± 1.68 (6.88) |
| cpu | flat | cube | ON | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| cpu | flat | cube | ON | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| cpu | flat | cube | ON | 5 | 17.2 | 0.207 | 2.873 | 4–4 | 0.0 | 6.04 ± 1.68 (6.88) |
| cpu | flat | sphere | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | flat | sphere | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | flat | sphere | OFF | 5 | 17.3 | 0.577 | 3.376 | 0–1 | 0.7 | 5.93 ± 1.83 (6.88) |
| cpu | flat | sphere | ON | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | flat | sphere | ON | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | flat | sphere | ON | 5 | 17.3 | 0.577 | 3.376 | 0–1 | 0.7 | 5.93 ± 1.83 (6.88) |
| warp | flat | cube | OFF | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| warp | flat | cube | OFF | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| warp | flat | cube | OFF | 5 | 17.2 | 0.207 | 2.873 | 4–4 | 0.0 | 6.04 ± 1.68 (6.88) |
| warp | flat | cube | ON | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| warp | flat | cube | ON | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| warp | flat | cube | ON | 5 | 17.2 | 0.207 | 2.873 | 4–4 | 0.0 | 6.04 ± 1.68 (6.88) |
| warp | flat | sphere | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| warp | flat | sphere | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| warp | flat | sphere | OFF | 5 | 17.3 | 0.577 | 3.376 | 0–1 | 0.7 | 5.93 ± 1.83 (6.88) |
| warp | flat | sphere | ON | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| warp | flat | sphere | ON | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| warp | flat | sphere | ON | 5 | 17.3 | 0.577 | 3.376 | 0–1 | 0.7 | 5.93 ± 1.83 (6.88) |
| cpu | F | cube | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | F | cube | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | F | cube | ON | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| cpu | F | cube | ON | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| cpu | F | sphere | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | F | sphere | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | F | sphere | ON | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | F | sphere | ON | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | C | cube | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | C | cube | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | C | cube | ON | 1 | 22.1 | 0.185 | 0.858 | 0–4 | 13.9 | 0.94 ± 0.53 (1.68) |
| cpu | C | cube | ON | 2 | 21.4 | 0.246 | 1.539 | 0–4 | 8.3 | 1.63 ± 0.92 (2.98) |
| cpu | C | sphere | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | C | sphere | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | C | sphere | ON | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | C | sphere | ON | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | flat | cube | OFF | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| cpu | flat | cube | OFF | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| cpu | flat | cube | ON | 1 | 22.1 | 0.181 | 0.851 | 0–4 | 9.7 | 0.93 ± 0.52 (1.68) |
| cpu | flat | cube | ON | 2 | 21.4 | 0.248 | 1.528 | 0–4 | 5.9 | 1.60 ± 0.92 (2.98) |
| cpu | flat | sphere | OFF | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | flat | sphere | OFF | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |
| cpu | flat | sphere | ON | 1 | 21.4 | 0.102 | 0.777 | 1–1 | 0.0 | 1.67 ± 0.08 (1.68) |
| cpu | flat | sphere | ON | 2 | 20.1 | 0.290 | 0.270 | 1–1 | 0.0 | 2.98 ± 0.03 (2.98) |

Ablations on the flat box and cube (CPU, OFF): impratio 10, condim 3 and a pyramidal cone leave the hopping (height range 0.85–1.57 mm, 5–11 contact changes /s, reaction 0.86–1.60 N against 1.68–2.98 N); dt 1/480 s halves the height range and doubles the changes; impratio 1 removes it at 2 N (0.18 mm, 0 changes, 2.82 N) but not at 1 N.



## S2-18. Task cylinder rolling and sliding, native CPU MuJoCo 4.1, multi-CCD OFF and ON (S2-A, 2026-12-11)

Script `sim/study2/roll_slide.py` (environment `sim/`, MuJoCo 4.1.0; scene from `sim/scenes` and the pad SSoT `design/core/contact_surface`, commit 5001395 + this change). Data `report/SiT/data/study2_roll_slide_mj41.json`.

- Pads: C, F, W, bump and the flat box (control), 40 x 19 x 4 mm coupon, narrow backing; collision shapes from the SSoT catalog.
- Object: the finger walk's cylinder, R 15 mm, 70 mm long, 30 g, axis along y (across the pad).
- Fixture: x driven by a velocity actuator (kv 3000, implicitfast), z free; `roll`: hinge about y free; `slide`: no rotation. Normal load F (gravity included) held by an external force.
- Sequence: 0.5 s settle at rest, 0.25 s speed ramp, traverse x -12 to +12 mm at 20 mm/s (288 steps measured).
- Contact model: training (`sim/scenes/physics.py` TRAINING: solref 0.012 s / 1, solimp (0.95, 0.99, 0.001, 0.5, 2), condim 4, torsional 0.003 m, pad mu 1.3 vs object 0.5 (max taken), elliptic cone, impratio 1000, Newton solver, 100 iterations, tolerance 1e-6, dt 1/240 s, margin 0, gap 0).
- Metrics: penetration = the cylinder's lowest point below the pad's top (crest tops for W and bump); normal force = sum of contact forces on the cylinder in world z; active = normal force > 1e-4 N; support lost = steps with total normal contact force < 0.1 F; drive force / F = |actuator force| mean / F; slip = 1 - omega R / v.

| Pad | Mode | Multi-CCD | F (N) | Active contacts (mean) | Penetration mean / range (mm) | Normal force mean ± std (N) | Support lost (fraction / episodes / longest ms) | Active-contact changes /s | Drive force / F | Slip (roll) |
|---|---|---|---|---|---|---|---|---|---|---|
| C | roll | OFF | 1 | 1.0 | 0.166 / 0.004 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.020 |
| C | roll | OFF | 2 | 1.0 | 0.295 / 0.003 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.025 |
| C | roll | ON | 1 | 2.0 | 0.092 / 0.017 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.01 | -0.020 |
| C | roll | ON | 2 | 2.0 | 0.172 / 0.016 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.01 | -0.024 |
| C | slide | OFF | 1 | 0.9 | 0.295 / 0.626 | 1.00 ± 0.29 | 0.06 / 17 / 4 | 28 | 0.78 | – |
| C | slide | OFF | 2 | 1.0 | 0.421 / 1.274 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 14 | 0.75 | – |
| C | slide | ON | 1 | 1.9 | 0.235 / 0.649 | 1.00 ± 0.29 | 0.06 / 17 / 4 | 28 | 0.78 | – |
| C | slide | ON | 2 | 1.9 | 0.356 / 1.273 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 15 | 0.72 | – |
| F | roll | OFF | 1 | 1.0 | 0.166 / 0.006 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.020 |
| F | roll | OFF | 2 | 1.0 | 0.295 / 0.005 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.025 |
| F | roll | ON | 1 | 2.0 | 0.086 / 0.000 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.018 |
| F | roll | ON | 2 | 2.0 | 0.165 / 0.000 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.020 |
| F | slide | OFF | 1 | 0.9 | 0.295 / 0.626 | 1.00 ± 0.29 | 0.06 / 17 / 4 | 28 | 0.78 | – |
| F | slide | OFF | 2 | 1.0 | 0.421 / 1.273 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 14 | 0.75 | – |
| F | slide | ON | 1 | 1.9 | 0.228 / 0.647 | 1.00 ± 0.29 | 0.06 / 17 / 4 | 28 | 0.78 | – |
| F | slide | ON | 2 | 1.9 | 0.350 / 1.267 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 15 | 0.72 | – |
| W | roll | OFF | 1 | 2.7 | 0.113 / 0.131 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 13 | 0.07 | -0.019 |
| W | roll | OFF | 2 | 3.0 | 0.173 / 0.128 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 10 | 0.06 | -0.019 |
| W | roll | ON | 1 | 2.7 | 0.113 / 0.131 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 13 | 0.07 | -0.019 |
| W | roll | ON | 2 | 3.0 | 0.173 / 0.128 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 10 | 0.06 | -0.019 |
| W | slide | OFF | 1 | 2.9 | 0.287 / 0.756 | 1.00 ± 0.30 | 0.06 / 17 / 4 | 33 | 0.75 | – |
| W | slide | OFF | 2 | 3.3 | 0.371 / 1.420 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 25 | 0.77 | – |
| W | slide | ON | 1 | 2.8 | 0.287 / 0.751 | 1.00 ± 0.30 | 0.06 / 17 / 4 | 33 | 0.75 | – |
| W | slide | ON | 2 | 3.2 | 0.378 / 1.419 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 25 | 0.74 | – |
| bump | roll | OFF | 1 | 5.2 | 0.074 / 0.114 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 10 | 0.06 | -0.018 |
| bump | roll | OFF | 2 | 5.5 | 0.107 / 0.105 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 10 | 0.06 | -0.018 |
| bump | roll | ON | 1 | 5.2 | 0.074 / 0.114 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 10 | 0.06 | -0.018 |
| bump | roll | ON | 2 | 5.5 | 0.107 / 0.105 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 10 | 0.06 | -0.018 |
| bump | slide | OFF | 1 | 5.6 | 0.263 / 0.729 | 1.00 ± 0.30 | 0.06 / 17 / 4 | 33 | 0.75 | – |
| bump | slide | OFF | 2 | 6.1 | 0.363 / 1.477 | 2.00 ± 0.48 | 0.03 / 10 / 4 | 27 | 0.69 | – |
| bump | slide | ON | 1 | 5.6 | 0.263 / 0.729 | 1.00 ± 0.30 | 0.06 / 17 / 4 | 33 | 0.75 | – |
| bump | slide | ON | 2 | 6.1 | 0.363 / 1.476 | 2.00 ± 0.48 | 0.03 / 10 / 4 | 27 | 0.69 | – |
| flat | roll | OFF | 1 | 1.0 | 0.165 / 0.001 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.020 |
| flat | roll | OFF | 2 | 1.0 | 0.295 / 0.002 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.025 |
| flat | roll | ON | 1 | 2.0 | 0.086 / 0.000 | 1.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.018 |
| flat | roll | ON | 2 | 2.0 | 0.165 / 0.000 | 2.00 ± 0.00 | 0.00 / 0 / 0 | 0 | 0.00 | -0.020 |
| flat | slide | OFF | 1 | 0.9 | 0.295 / 0.626 | 1.00 ± 0.29 | 0.06 / 17 / 4 | 28 | 0.78 | – |
| flat | slide | OFF | 2 | 1.0 | 0.421 / 1.274 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 14 | 0.75 | – |
| flat | slide | ON | 1 | 1.9 | 0.228 / 0.647 | 1.00 ± 0.29 | 0.06 / 17 / 4 | 28 | 0.78 | – |
| flat | slide | ON | 2 | 1.9 | 0.350 / 1.267 | 2.00 ± 0.45 | 0.03 / 9 / 4 | 15 | 0.72 | – |

## S2-19. Sliding support loss against speed, contact count and object (2026-12-11)

Scripts `sim/study2/slide_speed.py` (data `report/SiT/data/study2_slide_speed_mj41.json`) and `sim/study2/slide_ablation.py` (printed only). Setup as S2-18, `slide` mode; the 10 mm cube (30 g) as a second object. Entries: fraction of traverse steps with support lost; active contacts at 20 mm/s.

| Pad | Object | Multi-CCD | F (N) | Active contacts | lost @ 3 | 5 | 8 | 12 | 20 | 30 mm/s |
|---|---|---|---|---|---|---|---|---|---|---|
| flat | cylinder R15 | OFF | 1 | 0.9 | 0.00 | 0.00 | 0.03 | 0.04 | 0.06 | 0.07 |
| flat | cylinder R15 | OFF | 2 | 1.0 | 0.00 | 0.00 | 0.00 | 0.02 | 0.03 | 0.04 |
| flat | cylinder R15 | ON | 1 | 1.9 | 0.00 | 0.02 | 0.03 | 0.04 | 0.06 | 0.08 |
| flat | cylinder R15 | ON | 2 | 1.9 | 0.00 | 0.00 | 0.01 | 0.02 | 0.03 | 0.05 |
| flat | cube 10 mm | OFF | 1 | 3.8 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.08 |
| flat | cube 10 mm | OFF | 2 | 3.9 | 0.00 | 0.01 | 0.01 | 0.02 | 0.03 | 0.06 |
| flat | cube 10 mm | ON | 1 | 3.8 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.08 |
| flat | cube 10 mm | ON | 2 | 3.9 | 0.00 | 0.01 | 0.01 | 0.02 | 0.03 | 0.06 |
| C | cylinder R15 | OFF | 1 | 0.9 | 0.00 | 0.00 | 0.03 | 0.04 | 0.06 | 0.07 |
| C | cylinder R15 | OFF | 2 | 1.0 | 0.00 | 0.00 | 0.00 | 0.02 | 0.03 | 0.04 |
| C | cylinder R15 | ON | 1 | 1.9 | 0.00 | 0.02 | 0.03 | 0.04 | 0.06 | 0.08 |
| C | cylinder R15 | ON | 2 | 1.9 | 0.00 | 0.00 | 0.01 | 0.02 | 0.03 | 0.05 |
| C | cube 10 mm | OFF | 1 | 0.9 | 0.00 | 0.00 | 0.00 | 0.04 | 0.06 | 0.07 |
| C | cube 10 mm | OFF | 2 | 1.0 | 0.00 | 0.00 | 0.00 | 0.00 | 0.03 | 0.05 |
| C | cube 10 mm | ON | 1 | 3.7 | 0.00 | 0.02 | 0.03 | 0.04 | 0.06 | 0.08 |
| C | cube 10 mm | ON | 2 | 3.9 | 0.00 | 0.00 | 0.01 | 0.02 | 0.03 | 0.05 |
| W | cylinder R15 | OFF | 1 | 2.9 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.11 |
| W | cylinder R15 | OFF | 2 | 3.3 | 0.00 | 0.01 | 0.01 | 0.02 | 0.03 | 0.05 |
| W | cylinder R15 | ON | 1 | 2.8 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.11 |
| W | cylinder R15 | ON | 2 | 3.2 | 0.00 | 0.01 | 0.01 | 0.02 | 0.03 | 0.05 |
| W | cube 10 mm | OFF | 1 | 4.2 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.09 |
| W | cube 10 mm | OFF | 2 | 4.4 | 0.00 | 0.01 | 0.01 | 0.02 | 0.03 | 0.05 |
| W | cube 10 mm | ON | 1 | 4.2 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.10 |
| W | cube 10 mm | ON | 2 | 25.1 | 0.00 | 0.01 | 0.01 | 0.02 | 0.06 | 0.04 |
| bump | cylinder R15 | OFF | 1 | 5.6 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.10 |
| bump | cylinder R15 | OFF | 2 | 6.1 | 0.01 | 0.01 | 0.02 | 0.02 | 0.03 | 0.05 |
| bump | cylinder R15 | ON | 1 | 5.6 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.10 |
| bump | cylinder R15 | ON | 2 | 6.1 | 0.01 | 0.01 | 0.02 | 0.02 | 0.03 | 0.05 |
| bump | cube 10 mm | OFF | 1 | 8.4 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.09 |
| bump | cube 10 mm | OFF | 2 | 15.0 | 0.00 | 0.01 | 0.01 | 0.02 | 0.00 | 0.05 |
| bump | cube 10 mm | ON | 1 | 8.4 | 0.01 | 0.02 | 0.03 | 0.04 | 0.06 | 0.09 |
| bump | cube 10 mm | ON | 2 | 15.0 | 0.00 | 0.01 | 0.01 | 0.02 | 0.00 | 0.05 |

One-variable ablation, flat box, cylinder, OFF, F 1 N, 20 mm/s unless named (support lost fraction; height range mm; drive force / F): reference 0.06, 0.63, 0.78; 2 mm/s 0.00, 0.10, 1.30; 5 mm/s 0.00, 0.34, 1.29; 50 mm/s 0.14, 4.77, 0.86; pad mu 0.3 (object 0.5 governs) 0.07, 0.68, 0.39; pad mu 0.6 0.07, 0.68, 0.45; impratio 1 0.06, 2.23, 0.83; impratio 10 0.06, 0.93, 0.80; impratio 100 0.06, 0.63, 0.78; pyramidal cone 0.07, 1.24, 0.74; condim 3 0.06, 0.63, 0.78; dt 1/1000 s 0.06, 0.31, 0.98; solref 0.004 s 0.08, 0.50, 0.77; 10 mm cube (3.8 contacts) 0.06, 0.77, 0.76.

S2-17's runs slid at 8 mm/s; this table's 8 mm/s column is the matched comparison.

## S2-20. Static calibration and generalization, native CPU MuJoCo 4.1, multi-CCD OFF and ON (S2-B, 2026-12-11)

Script `sim/study2/calibrate_native.py`. Data `report/SiT/data/study2_calibration_native_mj41.json`.

- Held indenter: x, y, z slides, no rotation; x, y guided by 300 N/m and 3 N s/m. Objects: sphere R10, cylinder R5 x 16 mm across and along, 10 mm cube, 10 mm bar 70 mm long (across), 30 g, start 0.3 mm above the pad's top. Loads F = 2, 5, 20 N added to gravity, 90 steps each, depth = mean of the last 30 from the pad's top.
- Reference: Newton 1.9 hydroelastic depths, `report/SiT/data/study2_calibration_mjw41.json` (`hydro`; GPU run-to-run spread up to 0.047 mm, measured 2026-12-11 on the flat box).
- Calibration: solref time constant scaled (depth ~ tc^2) for 5 iterations until the sphere at 5 N matches the reference, then frozen. Held-out: the four other objects at all loads. RMS over objects x loads.

| Pad | Multi-CCD | solref timeconst calibrated (ms) | RMS vs Newton hydro, nominal (mm) | calibrated, all (mm) | calibrated, held-out objects (mm) |
|---|---|---|---|---|---|
| C | OFF | 8.22 | 0.369 | 0.209 | 0.232 |
| C | ON | 8.22 | 0.231 | 0.135 | 0.148 |
| F | OFF | 5.60 | 0.478 | 0.304 | 0.338 |
| F | ON | 5.60 | 0.259 | 0.123 | 0.133 |
| W | OFF | 13.22 | 0.155 | 0.130 | 0.142 |
| W | ON | 13.22 | 0.155 | 0.709 | 0.793 |
| bump | OFF | 13.85 | 0.205 | 0.177 | 0.198 |
| bump | ON | 13.85 | 0.205 | 0.178 | 0.198 |
| flat | OFF | 5.79 | 0.357 | 0.203 | 0.224 |
| flat | ON | 5.79 | 0.274 | 0.139 | 0.152 |

Per-object W, ON, calibrated (tc 13.22 ms): the cube sinks 1.603 / 1.595 / 1.588 mm at 2 / 5 / 20 N (19 contacts), the bar 1.558 / 1.551 / 1.545 mm (29 contacts); reference 0.38 / 0.45 / 0.71 and 0.33 / 0.40 / 0.55 mm. The same objects at OFF: 0.21 / 0.33 / 0.62 and 0.14 / 0.24 / 0.50 mm.

## S2-21. Flat-faced objects lodging in W's crest array (2026-12-11)

Script `sim/study2/w_lodging.py`. Data `report/SiT/data/study2_w_lodging_mj41.json`. The S2-20 press on W (cube, bar), scanning the solref time constant, multi-CCD and the start gap above the crest tops. W's relief is 0.8 mm: a depth above 0.8 mm puts the object's face below the crests' base level.

| Object | Multi-CCD | Start gap (mm) | depth at 20 N for timeconst 8 / 10 / 12 / 12.5 / 13 / 13.2 / 14 / 16 ms |
|---|---|---|---|
| cube | OFF | 0 | 0.41 / 0.49 / 0.57 / 0.59 / 0.61 / 0.61 / 0.64 / 0.71 |
| cube | OFF | 0.3 | 0.40 / 0.49 / 0.57 / 0.59 / 0.61 / 0.61 / 0.64 / 0.71 |
| cube | OFF | 1 | 0.41 / 0.48 / 0.57 / 0.59 / 0.61 / 0.61 / 0.64 / 0.71 |
| cube | ON | 0 | 0.41 / 0.49 / 0.58 / 1.49 / 1.61 / 1.66 / 1.84 / 2.29 |
| cube | ON | 0.3 | 0.40 / 0.49 / 0.57 / 0.59 / 1.55 / 1.58 / 1.72 / 2.06 |
| cube | ON | 1 | 0.41 / 0.48 / 0.57 / 0.59 / 0.61 / 0.61 / 0.64 / 0.71 |
| bar | OFF | 0 | 0.30 / 0.37 / 0.45 / 0.47 / 0.49 / 0.49 / 0.52 / 0.59 |
| bar | OFF | 0.3 | 0.30 / 0.37 / 0.45 / 0.47 / 0.49 / 0.49 / 0.53 / 0.59 |
| bar | OFF | 1 | 0.30 / 0.37 / 0.45 / 0.47 / 0.49 / 0.49 / 0.52 / 0.58 |
| bar | ON | 0 | 0.30 / 0.37 / 0.45 / 0.47 / 1.39 / 1.44 / 1.62 / 2.06 |
| bar | ON | 0.3 | 0.30 / 0.37 / 0.45 / 0.47 / 0.49 / 1.54 / 1.71 / 2.06 |
| bar | ON | 1 | 0.30 / 0.37 / 0.45 / 0.47 / 0.49 / 0.49 / 0.52 / 0.58 |

## S2-22. Full-hand runtime configuration of the Study 3 pilot hands (S2-F, 2026-12-11)

Scripts `sim/isaaclab/scripts/stay_in_touch/run_s2f.sh` (`dump_mjw_model.py`, `hand_buffer.py`; Isaac Lab environment, Newton 1.6.1, MuJoCo-Warp 3.12). Data `report/SiT/data/study2_s2f_*.json`. Hands on V1E's base (continuous pad, flat bridges): V1EC (C: half-ellipse across the width, ellipse = pad thickness), V1EFR (F: ellipse 1.5 x thickness, truncated), V1W (sine wave). Multi-CCD from `CODE_MULTICCD` (`contact_model.py`, default 0 = the historical training setting). Buffer check: scripted walk, 64 envs, 300 control steps.

| Hand | Multi-CCD | disableflags (read back) | ngeom / pad geoms | Pad hull vertices | sim dt / decimation / substeps | Contacts reported per env, median / max | Active per env, median / p99 / max | Buffer per world | Overflow |
|---|---|---|---|---|---|---|---|---|---|
| V1EC | OFF | 524288 | 52 / 22 | 8, 64 | 1/120 s / 4 / 2 | 77 / 84 | 3 / 6 / 7 | 256 | 0 |
| V1EC | ON | 0 | 52 / 22 | 8, 64 | 1/120 s / 4 / 2 | 77 / 84 | 3 / 6 / 8 | 256 | 0 |
| V1EFR | OFF | 524288 | 52 / 22 | 8, 36 | 1/120 s / 4 / 2 | 77 / 84 | 3 / 6 / 6 | 256 | 0 |
| V1EFR | ON | 0 | 52 / 22 | 8, 36 | 1/120 s / 4 / 2 | 77 / 84 | 3 / 6 / 8 | 256 | 0 |
| V1W | OFF | 524288 | 235 / 205 | 8 (22 bases), 29 (183 crests) | 1/120 s / 4 / 2 | 410 / 410 | 7 / 12 / 12 | 600 | 0 |
| V1W | ON | 0 | 235 / 205 | 8 (22 bases), 29 (183 crests) | 1/120 s / 4 / 2 | 410 / 410 | 7 / 12 / 12 | 1558 | 0 |

Pad geoms: solref (0.012, 1), solimp (0.95, 0.99, 0.001, 0.5, 2), friction (1.3, 0.003, 1e-4), condim 4, margin 0, gap 0.01 m; opt: impratio 1000, elliptic cone, 100 iterations (read back from the converted model). The CPU model's opt.timestep (0.002) is not the step Newton integrates with (sim dt / substeps = 1/240 s).

## S2-23. Tilted task cylinder and sudden loads, native CPU MuJoCo 4.1, multi-CCD OFF and ON (S2-D, 2026-12-11)

Script `sim/study2/tilt_transient.py`. Data `report/SiT/data/study2_tilt_transient_mj41.json`. Native re-run of S2-5 (tilted cylinder) and S2-9 (transient) conditions: narrow backing, held indenter (x, y, z slides, no rotation; x, y guided by 300 N/m, 3 N s/m), training contact model, dt 1/240 s.

- Tilted: cylinder R 15 x 70 mm, 30 g, tilted 24 deg about the pad's length axis, lowest rim 2 mm inside the lateral edge, started 0.5 mm above; F 5 then 20 N, 120 steps each (stops at the first fall-through). Sink: centre drop from the start (mean of the last 30 steps); fell through: drop > 20 mm.
- Step: 5 N at once on an object resting 0.3 mm above the pad. Approach: start 2 mm above at -0.3 m/s under 5 N. 240 steps; final = mean of the last 60. Lodged: final > 1 mm.

| Pad | Multi-CCD | Tilted 5 N: status / sink mm / active | Tilted 20 N | Step ball: peak / final mm | Approach ball | Step cube: peak / final / active / backing frac | Approach cube |
|---|---|---|---|---|---|---|---|
| C | OFF | held / 3.46 / 1 | held / 3.60 / 1 | 3.40 / 0.60 | 3.38 / 0.60 | 3.40 / 0.60 / 1 / 0.00 | 3.38 / 0.60 / 1 / 0.00 |
| C | ON | held / 3.46 / 1 | held / 3.60 / 1 | 3.40 / 0.60 | 3.38 / 0.60 | 3.36 / 0.30 / 4 / 0.00 | 3.34 / 0.30 / 4 / 0.00 |
| F | OFF | fell through | – | 3.40 / 0.60 | 3.38 / 0.60 | 3.40 / 0.60 / 1 / 0.00 | 3.38 / 0.60 / 1 / 0.00 |
| F | ON | fell through | – | 3.40 / 0.60 | 3.38 / 0.60 | 3.36 / 0.29 / 4 / 0.00 | 3.34 / 0.29 / 4 / 0.00 |
| W | OFF | held / 0.99 / 2 | held / 1.31 / 3 | 3.27 / 0.80 | 3.31 / 0.80 | 3.81 / 0.32 / 6 / 0.00 | 3.93 / 0.34 / 6 / 0.00 |
| W | ON | fell through | – | 3.27 / 0.80 | 3.31 / 0.80 | 4.08 / 3.97 / 25 / 0.46 | 4.19 / 3.99 / 29 / 0.60 |
| bump | OFF | held / 1.08 / 3 | held / 1.33 / 3 | 3.13 / 0.64 | 3.25 / 0.64 | 3.95 / 2.90 / 16 / 0.00 | 3.81 / 2.88 / 16 / 0.00 |
| bump | ON | held / 1.08 / 3 | held / 1.33 / 3 | 3.13 / 0.64 | 3.25 / 0.64 | 3.95 / 2.90 / 16 / 0.00 | 3.81 / 2.88 / 16 / 0.00 |
| flat | OFF | fell through | – | 3.40 / 0.60 | 3.38 / 0.60 | 3.36 / 0.29 / 4 / 0.00 | 3.34 / 0.29 / 4 / 0.00 |
| flat | ON | fell through | – | 3.40 / 0.60 | 3.38 / 0.60 | 3.36 / 0.29 / 4 / 0.00 | 3.34 / 0.29 / 4 / 0.00 |

Earlier Newton scene (S2-5, OFF): W and bump held, C sank 3.9 mm, F and the flat box fell through at 20 N; here F and the flat box fall through already at 5 N.

## S2-24. Sliding hop against the drive (2026-12-11)

Script `sim/study2/slide_drive.py`. Data `report/SiT/data/study2_slide_drive_mj41.json`. The S2-18 slide (cylinder R15, 30 g, 1 N, multi-CCD off) with the object's x driven by S2-18's velocity actuator or by position actuators along the same ramped path.

| Pad | Drive | Speed command (mm/s) | Support lost | Height range (mm) | Drive force / F | Object speed mean ± std (mm/s) |
|---|---|---|---|---|---|---|
| flat | velocity kv3000 | 5 | 0.00 | 0.339 | 1.29 | 4.6 ± 0.0 |
| flat | velocity kv3000 | 20 | 0.06 | 0.626 | 0.78 | 19.7 ± 0.2 |
| flat | position kp2000 kv60 | 5 | 0.02 | 0.673 | 0.53 | 5.1 ± 5.8 |
| flat | position kp2000 kv60 | 20 | 0.06 | 0.591 | 0.76 | 20.0 ± 7.4 |
| flat | position kp200 kv6 | 5 | 0.00 | 0.154 | 1.16 | 3.7 ± 2.2 |
| flat | position kp200 kv6 | 20 | 0.05 | 0.901 | 1.15 | 17.0 ± 27.4 |
| flat | position kp50 kv1 | 5 | 0.00 | 0.000 | 0.63 | 0.0 ± 0.0 |
| flat | position kp50 kv1 | 20 | 0.00 | 0.062 | 0.73 | 0.1 ± 0.4 |
| C | velocity kv3000 | 5 | 0.00 | 0.339 | 1.29 | 4.6 ± 0.0 |
| C | velocity kv3000 | 20 | 0.06 | 0.626 | 0.78 | 19.7 ± 0.2 |
| C | position kp2000 kv60 | 5 | 0.02 | 0.675 | 0.53 | 5.1 ± 5.8 |
| C | position kp2000 kv60 | 20 | 0.06 | 0.588 | 0.76 | 20.0 ± 7.4 |
| C | position kp200 kv6 | 5 | 0.00 | 0.154 | 1.16 | 3.8 ± 2.2 |
| C | position kp200 kv6 | 20 | 0.05 | 0.694 | 1.15 | 16.4 ± 27.1 |
| C | position kp50 kv1 | 5 | 0.00 | 0.000 | 0.63 | 0.0 ± 0.0 |
| C | position kp50 kv1 | 20 | 0.00 | 0.064 | 0.73 | 0.1 ± 0.4 |

## S2-25. Opposing contacts, native CPU MuJoCo 4.1, multi-CCD OFF and ON (S2-C, 2026-12-11)

Script `sim/study2/opposing.py`. Data `report/SiT/data/study2_opposing_native_mj41.json`.

- Scene: the coupon with a second identical pad face down on a 50 g body (x: position actuator kp 2000, kv 60 along a path ramped to 10 mm/s over 0.1 s; z: loaded, its weight compensated); narrow backings; the object free, 30 g, started 0.3 mm above the lower pad, the top pad 1 mm above it.
- Phases: close (squeeze ramped 0 -> F over 0.3 s), hold 0.5 s, shear (0.1 s ramp + 0.6 s at 10 mm/s), release (squeeze to 0 over 0.1 s, then the top lifted by 1 N for 0.3 s). F = 2, 5 N. Training contact model, dt 1/240 s.
- Per phase: spin = max object angular speed (rad/s); tilt = max rotation from the hold's start (deg); penetration = deepest object contact (mm), lower / upper pad; backing = share of steps with a force-carrying contact on either backing; travel ratio = object x travel / top x travel during shear (rolling between the pads: 0.5); launch = peak upward object speed during release (m/s); ejected: |x| > 25 mm, |y| > 15 mm or 5 mm below the lower pad's top.
- A first version drove the top's x with a velocity actuator (kv 3000): the held object was launched at the start of the shear (ball centre 77 mm/s while the top moved at 10 mm/s; scaling with kv). Replaced by the position actuator (travel ratio 0.50–0.52 for the ball, as rolling requires).

| Pad | Object | Multi-CCD | F (N) | Hold: spin / tilt / pen lower, upper / backing | Shear: ratio / spin / tilt / pen max / backing | Release: launch | Ejected |
|---|---|---|---|---|---|---|---|
| C | ball | OFF | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 0.54 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| C | ball | OFF | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 0.55 / 19.3 / 0.69 / 0.00 | 0.01 | False |
| C | ball | ON | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 0.54 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| C | ball | ON | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 0.55 / 19.3 / 0.69 / 0.00 | 0.01 | False |
| C | cylinder | OFF | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 1.12 / 39.1 / 0.49 / 0.00 | 0.00 | False |
| C | cylinder | OFF | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 1.16 / 39.9 / 0.69 / 0.00 | 0.01 | False |
| C | cylinder | ON | 2 | 0.00 / 0.0 / 0.27, 0.34 / 0.00 | 0.52 / 1.09 / 36.8 / 0.34 / 0.00 | 0.00 | False |
| C | cylinder | ON | 5 | 0.00 / 0.0 / 0.45, 0.54 / 0.00 | 0.52 / 1.11 / 37.9 / 0.54 / 0.00 | 0.01 | False |
| C | cube | OFF | 2 | 52.13 / 10.4 / 4.77, 4.79 / 0.17 | 0.41 / 49.11 / 7.6 / 4.91 / 0.17 | 0.06 | False |
| C | cube | OFF | 5 | 63.60 / 14.6 / 5.39, 5.55 / 0.53 | 0.34 / 76.36 / 16.5 / 5.49 / 0.52 | 0.08 | False |
| C | cube | ON | 2 | 0.00 / 0.0 / 0.15, 0.20 / 0.00 | 0.52 / 1.61 / 30.1 / 0.35 / 0.00 | 0.01 | False |
| C | cube | ON | 5 | 0.00 / 0.0 / 0.30, 0.39 / 0.00 | 0.54 / 2.37 / 28.2 / 0.55 / 0.00 | 0.02 | False |
| F | ball | OFF | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 0.54 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| F | ball | OFF | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 0.55 / 19.3 / 0.69 / 0.00 | 0.01 | False |
| F | ball | ON | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 0.54 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| F | ball | ON | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 0.55 / 19.3 / 0.69 / 0.00 | 0.01 | False |
| F | cylinder | OFF | 2 | 60.59 / 7.7 / 8.16, 2.58 / 0.00 | 0.52 / 1.66 / 38.7 / 0.50 / 0.00 | 0.02 | False |
| F | cylinder | OFF | 5 | 0.01 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 1.14 / 39.6 / 0.69 / 0.00 | 0.01 | False |
| F | cylinder | ON | 2 | 0.00 / 0.0 / 0.26, 0.34 / 0.00 | 0.52 / 1.09 / 38.5 / 0.34 / 0.00 | 0.00 | False |
| F | cylinder | ON | 5 | 0.00 / 0.0 / 0.45, 0.54 / 0.00 | 0.52 / 1.11 / 39.3 / 0.54 / 0.00 | 0.01 | False |
| F | cube | OFF | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 70.98 / 23.0 / 5.86 / 0.29 | 0.07 | False |
| F | cube | OFF | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.88 / 105.52 / 31.2 / 7.02 / 0.78 | 0.09 | False |
| F | cube | ON | 2 | 0.00 / 0.0 / 0.14, 0.19 / 0.00 | 0.53 / 1.59 / 30.3 / 0.34 / 0.00 | 0.01 | False |
| F | cube | ON | 5 | 0.00 / 0.0 / 0.29, 0.39 / 0.00 | 0.53 / 2.49 / 27.7 / 0.63 / 0.00 | 0.01 | False |
| W | ball | OFF | 2 | 0.51 / 0.2 / 0.28, 0.33 / 0.00 | 0.52 / 0.61 / 18.7 / 0.50 / 0.00 | 0.01 | False |
| W | ball | OFF | 5 | 1.12 / 0.3 / 0.54, 0.61 / 0.00 | 0.52 / 0.99 / 15.9 / 0.69 / 0.00 | 0.01 | False |
| W | ball | ON | 2 | 0.51 / 0.2 / 0.28, 0.33 / 0.00 | 0.52 / 0.61 / 18.7 / 0.50 / 0.00 | 0.01 | False |
| W | ball | ON | 5 | 1.12 / 0.3 / 0.54, 0.61 / 0.00 | 0.52 / 0.99 / 15.9 / 0.69 / 0.00 | 0.01 | False |
| W | cylinder | OFF | 2 | 0.98 / 0.7 / 0.20, 0.25 / 0.00 | 0.51 / 1.17 / 37.5 / 0.28 / 0.00 | 0.00 | False |
| W | cylinder | OFF | 5 | 0.91 / 0.9 / 0.38, 0.48 / 0.00 | 0.53 / 2.11 / 42.3 / 0.58 / 0.00 | 0.00 | False |
| W | cylinder | ON | 2 | 0.81 / 0.7 / 0.24, 0.28 / 0.00 | 0.54 / 2.04 / 42.2 / 0.32 / 0.00 | 0.00 | False |
| W | cylinder | ON | 5 | 0.76 / 0.1 / 0.29, 0.34 / 0.00 | 0.52 / 1.52 / 39.3 / 0.49 / 0.00 | 0.01 | False |
| W | cube | OFF | 2 | 0.94 / 0.8 / 0.22, 0.28 / 0.00 | 0.53 / 1.41 / 29.4 / 0.45 / 0.00 | 0.04 | False |
| W | cube | OFF | 5 | 1.51 / 1.7 / 0.35, 0.45 / 0.00 | 0.53 / 1.43 / 24.8 / 0.65 / 0.00 | 0.03 | False |
| W | cube | ON | 2 | 0.94 / 0.8 / 0.22, 0.28 / 0.00 | 0.53 / 1.45 / 29.3 / 0.45 / 0.00 | 0.03 | False |
| W | cube | ON | 5 | 1.51 / 1.7 / 0.35, 0.45 / 0.00 | 0.53 / 1.63 / 25.0 / 0.64 / 0.00 | 0.03 | False |
| bump | ball | OFF | 2 | 0.00 / 0.0 / 0.24, 0.32 / 0.00 | 0.52 / 0.70 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| bump | ball | OFF | 5 | 0.00 / 0.0 / 0.44, 0.53 / 0.00 | 0.52 / 0.80 / 19.4 / 0.69 / 0.00 | 0.01 | False |
| bump | ball | ON | 2 | 0.00 / 0.0 / 0.24, 0.32 / 0.00 | 0.52 / 0.70 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| bump | ball | ON | 5 | 0.00 / 0.0 / 0.44, 0.53 / 0.00 | 0.52 / 0.80 / 19.4 / 0.69 / 0.00 | 0.01 | False |
| bump | cylinder | OFF | 2 | 0.94 / 0.5 / 0.17, 0.17 / 0.00 | 0.52 / 1.79 / 38.3 / 0.18 / 0.00 | 0.01 | False |
| bump | cylinder | OFF | 5 | 1.25 / 1.3 / 0.29, 0.38 / 0.00 | 0.51 / 2.11 / 41.0 / 0.41 / 0.00 | 0.01 | False |
| bump | cylinder | ON | 2 | 0.94 / 0.5 / 0.17, 0.17 / 0.00 | 0.52 / 1.79 / 38.3 / 0.18 / 0.00 | 0.01 | False |
| bump | cylinder | ON | 5 | 0.81 / 0.8 / 0.28, 0.32 / 0.00 | 0.52 / 1.95 / 39.8 / 0.45 / 0.00 | 0.01 | False |
| bump | cube | OFF | 2 | 0.00 / 0.0 / 0.10, 0.13 / 0.00 | 0.54 / 1.50 / 31.1 / 0.36 / 0.00 | 0.01 | False |
| bump | cube | OFF | 5 | 0.00 / 0.0 / 0.21, 0.29 / 0.00 | 0.54 / 1.75 / 30.7 / 0.48 / 0.00 | 0.03 | False |
| bump | cube | ON | 2 | 0.00 / 0.0 / 0.10, 0.13 / 0.00 | 0.54 / 1.50 / 31.1 / 0.36 / 0.00 | 0.01 | False |
| bump | cube | ON | 5 | 0.00 / 0.0 / 0.21, 0.29 / 0.00 | 0.54 / 1.75 / 30.7 / 0.48 / 0.00 | 0.03 | False |
| flat | ball | OFF | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 0.54 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| flat | ball | OFF | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 0.55 / 19.3 / 0.69 / 0.00 | 0.01 | False |
| flat | ball | ON | 2 | 0.00 / 0.0 / 0.42, 0.49 / 0.00 | 0.52 / 0.54 / 19.1 / 0.49 / 0.00 | 0.00 | False |
| flat | ball | ON | 5 | 0.00 / 0.0 / 0.60, 0.69 / 0.00 | 0.52 / 0.55 / 19.3 / 0.69 / 0.00 | 0.01 | False |
| flat | cylinder | OFF | 2 | 61.69 / 4.3 / 8.33, 3.66 / 0.79 | 0.29 / 49.05 / 50.4 / 6.54 / 1.00 | 0.01 | False |
| flat | cylinder | OFF | 5 | 0.01 / 0.0 / 0.59, 0.69 / 0.00 | 0.53 / 4.04 / 38.3 / 0.69 / 0.00 | 0.01 | False |
| flat | cylinder | ON | 2 | 0.00 / 0.0 / 0.26, 0.34 / 0.00 | 0.52 / 1.09 / 38.5 / 0.34 / 0.00 | 0.00 | False |
| flat | cylinder | ON | 5 | 0.00 / 0.0 / 0.45, 0.54 / 0.00 | 0.52 / 1.11 / 39.3 / 0.54 / 0.00 | 0.01 | False |
| flat | cube | OFF | 2 | 0.00 / 0.0 / 0.14, 0.19 / 0.00 | 0.52 / 1.54 / 30.1 / 0.35 / 0.00 | 0.01 | False |
| flat | cube | OFF | 5 | 0.00 / 0.0 / 0.29, 0.39 / 0.00 | 0.53 / 2.37 / 27.9 / 0.56 / 0.00 | 0.01 | False |
| flat | cube | ON | 2 | 0.00 / 0.0 / 0.14, 0.19 / 0.00 | 0.52 / 1.54 / 30.1 / 0.35 / 0.00 | 0.01 | False |
| flat | cube | ON | 5 | 0.00 / 0.0 / 0.29, 0.39 / 0.00 | 0.53 / 2.37 / 27.9 / 0.56 / 0.00 | 0.01 | False |

## S2-26. Independent hydroelastic reference: Drake 1.58 static indentation (S2-E, 2026-12-11)

Scripts `sim/study2/drake_static.py`, `sim/scenes/drake_pad.py` (environment `sim/`, Drake 1.58). Data `report/SiT/data/study2_drake_static.json`.

- Pad: the SSoT's collision shapes, each a compliant hydroelastic geometry (as Newton's one SDF per shape), resolution hint 0.5 mm; modulus E = k x the shape's inscribed depth with k = 1e9 Pa/m (Newton's pad `kh`); box: smallest half extent, sphere: radius, hull: Chebyshev radius. Object: rigid hydroelastic, 30 g, on three prismatic joints (no rotation), x and y on 300 N/m springs with 3 N s/m damping; backing rigid hydroelastic; pad mu 1.3, object 0.5.
- Load: gravity plus F = 2, 5, 20 N on the z joint, 0.4 s each; SAP, time step 1 ms; depth = mean of the last 0.1 s from the pad's top (crest tops for W and bump). Objects as S2-20.

| Pad | Object | Drake depth at 2 / 5 / 20 N (mm) | Newton hydroelastic (S2-20 reference) |
|---|---|---|---|
| C | sphere | 0.288 / 0.442 / 0.839 | 0.237 / 0.429 / 0.826 |
| C | cylinder_across | 0.261 / 0.400 / 0.769 | 0.274 / 0.406 / 0.781 |
| C | cylinder_along | 0.130 / 0.200 / 0.457 | 0.120 / 0.184 / 0.415 |
| C | cube | 0.105 / 0.161 / 0.387 | 0.094 / 0.154 / 0.361 |
| C | bar | 0.105 / 0.161 / 0.387 | 0.109 / 0.183 / 0.401 |
| F | sphere | 0.249 / 0.380 / 0.718 | 0.182 / 0.353 / 0.754 |
| F | cylinder_across | 0.127 / 0.191 / 0.444 | 0.118 / 0.205 / 0.491 |
| F | cylinder_along | 0.118 / 0.174 / 0.396 | 0.108 / 0.170 / 0.396 |
| F | cube | 0.055 / 0.083 / 0.299 | 0.024 / 0.055 / 0.195 |
| F | bar | 0.054 / 0.082 / 0.276 | 0.022 / 0.051 / 0.177 |
| W | sphere | 0.857 / 1.024 / 1.389 | 0.627 / 0.858 / 1.061 |
| W | cylinder_across | 0.601 / 0.792 / 1.035 | 0.638 / 0.657 / 0.767 |
| W | cylinder_along | 0.498 / 0.809 / 1.096 | 0.488 / 0.625 / 0.945 |
| W | cube | 0.380 / 0.594 / 0.901 | 0.384 / 0.446 / 0.709 |
| W | bar | 0.305 / 0.457 / 0.826 | 0.328 / 0.402 / 0.545 |
| bump | sphere | 0.704 / 0.966 / 1.307 | 0.591 / 0.685 / 0.951 |
| bump | cylinder_across | 0.563 / 0.712 / 0.984 | 0.418 / 0.445 / 0.525 |
| bump | cylinder_along | 0.375 / 0.613 / 1.016 | 0.379 / 0.491 / 0.868 |
| bump | cube | 0.292 / 0.471 / 0.864 | 0.517 / 0.496 / 0.569 |
| bump | bar | 0.228 / 0.355 / 0.749 | 0.357 / 0.368 / 0.505 |
| flat | sphere | 0.244 / 0.372 / 0.703 | 0.189 / 0.358 / 0.754 |
| flat | cylinder_across | 0.116 / 0.169 / 0.385 | 0.108 / 0.170 / 0.397 |
| flat | cylinder_along | 0.116 / 0.169 / 0.384 | 0.108 / 0.170 / 0.397 |
| flat | cube | 0.049 / 0.068 / 0.226 | 0.024 / 0.055 / 0.195 |
| flat | bar | 0.043 / 0.054 / 0.174 | 0.017 / 0.038 / 0.128 |

RMS over objects x loads (mm): Drake vs Newton hydroelastic; native CPU MuJoCo point contact (S2-20) vs Drake.

| Pad | Drake vs Newton | P OFF nominal | P OFF calibrated | P ON nominal | P ON calibrated |
|---|---|---|---|---|---|
| C | 0.022 | 0.361 | 0.203 | 0.218 | 0.123 |
| F | 0.047 | 0.450 | 0.274 | 0.235 | 0.095 |
| W | 0.178 | 0.272 | 0.234 | 0.272 | 0.669 |
| bump | 0.227 | 0.297 | 0.249 | 0.297 | 0.249 |
| flat | 0.027 | 0.351 | 0.196 | 0.265 | 0.127 |

## S2-27. Sliding at the walk policy's operating points (Study 3 -> Study 2, 2026-12-11)

Script `sim/study2/slide_operating.py`. Data `report/SiT/data/study2_slide_operating_mj41.json`. Operating points from S3-1 (V1EC, multi-CCD off): touching steps with slip 5-20 / 20-100 / > 100 mm/s are 16.8 / 8.6 / 2.4% of touching steps, at normal force p10 / p50 / p90 0.12 / 0.30 / 3.32, 0.13 / 0.31 / 3.47 and 0.08 / 0.29 / 5.89 N, with 3 / 3 / 2 pad contacts (median). The S2-18 slide (cylinder R15 70 mm 30 g, velocity drive, x from -12 to +12 mm) at F = 0.3 (weight only), 1, 3.5 N and 10, 30, 100 mm/s. Entries: share of traverse steps with support lost (total normal contact force < 0.1 F); drive force / F.

| Pad | Multi-CCD | F (N) | Lost at 10 / 30 / 100 mm/s | Drive / F at 10 / 30 / 100 mm/s |
|---|---|---|---|---|
| C | OFF | 0.3 | 0.10 / 0.29 / 0.77 | 0.84 / 0.88 / 0.61 |
| C | OFF | 1 | 0.03 / 0.07 / 0.49 | 0.75 / 0.83 / 0.61 |
| C | OFF | 3.5 | 0.00 / 0.03 / 0.09 | 1.19 / 0.70 / 0.72 |
| C | ON | 0.3 | 0.09 / 0.34 / 0.77 | 0.83 / 0.83 / 0.60 |
| C | ON | 1 | 0.03 / 0.08 / 0.49 | 0.74 / 0.80 / 0.62 |
| C | ON | 3.5 | 0.00 / 0.04 / 0.12 | 1.19 / 0.69 / 0.75 |
| F | OFF | 0.3 | 0.10 / 0.29 / 0.77 | 0.84 / 0.88 / 0.61 |
| F | OFF | 1 | 0.03 / 0.07 / 0.49 | 0.75 / 0.83 / 0.61 |
| F | OFF | 3.5 | 0.00 / 0.03 / 0.09 | 1.19 / 0.70 / 0.72 |
| F | ON | 0.3 | 0.09 / 0.34 / 0.77 | 0.81 / 0.84 / 0.61 |
| F | ON | 1 | 0.03 / 0.08 / 0.49 | 0.74 / 0.80 / 0.62 |
| F | ON | 3.5 | 0.00 / 0.03 / 0.12 | 1.22 / 0.73 / 0.75 |
| W | OFF | 0.3 | 0.10 / 0.28 / 0.67 | 0.84 / 0.93 / 1.17 |
| W | OFF | 1 | 0.03 / 0.11 / 0.32 | 0.73 / 0.81 / 0.93 |
| W | OFF | 3.5 | 0.01 / 0.03 / 0.11 | 0.69 / 0.79 / 0.96 |
| W | ON | 0.3 | 0.10 / 0.29 / 0.67 | 0.84 / 0.93 / 1.18 |
| W | ON | 1 | 0.03 / 0.11 / 0.25 | 0.73 / 0.80 / 0.91 |
| W | ON | 3.5 | 0.01 / 0.03 / 0.18 | 0.69 / 0.79 / 0.80 |
| bump | OFF | 0.3 | 0.09 / 0.28 / 0.70 | 0.81 / 0.93 / 1.06 |
| bump | OFF | 1 | 0.03 / 0.10 / 0.65 | 0.70 / 0.78 / 0.26 |
| bump | OFF | 3.5 | 0.01 / 0.03 / 0.16 | 0.70 / 0.75 / 0.70 |
| bump | ON | 0.3 | 0.09 / 0.28 / 0.70 | 0.81 / 0.93 / 1.06 |
| bump | ON | 1 | 0.03 / 0.10 / 0.67 | 0.70 / 0.78 / 0.26 |
| bump | ON | 3.5 | 0.01 / 0.03 / 0.16 | 0.70 / 0.75 / 0.70 |

## S2-28. Sliding contact loss against the time step and in Drake (2026-12-11)

Scripts `sim/study2/slide_timestep.py` (data `report/SiT/data/study2_slide_timestep_mj41.json`) and `sim/study2/drake_slide.py` (data `report/SiT/data/study2_drake_slide.json`). Same slide as S2-27 (cylinder R15 70 mm 30 g, rotation locked, x driven at v, z free under F).

MuJoCo 4.1 (native CPU, C, multi-CCD off), support lost against dt:

| F (N) | v (mm/s) | dt 1/240 s | 1/480 | 1/960 | 1/1920 |
|---|---|---|---|---|---|
| 0.3 | 30 | 0.29 | 0.28 | 0.33 | 0.34 |
| 0.3 | 100 | 0.77 | 0.73 | 0.71 | 0.68 |
| 1 | 30 | 0.07 | 0.08 | 0.09 | 0.10 |
| 1 | 100 | 0.49 | 0.37 | 0.39 | 0.35 |

Drake 1.58, SAP (the x joint a PD velocity servo, d = 3000 N s/m, SAP-implicit; point contact: pad stiffness 1e5 N/m, object 1e8; hydroelastic: k = 1e9 Pa/m per shape, rigid object). At rest before the slide the normal force equals F at every step (checked for C, point and hydroelastic, 0.3 N, dt 1 ms); while sliding it arrives in pulses (e.g. C point 0.3 N 30 mm/s dt 1 ms: 1.5, 0, 0, 0, 0, 0, 1.8, 0.3, 0, ... N, mean 0.299 N). Drake 1.58 has no TAMSI (only SAP, Lagged, Similar).

| Pad | Contact | F (N) | v (mm/s) | dt | Support lost | Height range (mm) |
|---|---|---|---|---|---|---|
| C | hydro | 0.3 | 100 | 1.00 ms | 0.85 | 0.939 |
| C | hydro | 0.3 | 100 | 4.17 ms | 0.79 | 1.288 |
| C | hydro | 0.3 | 30 | 1.00 ms | 0.00 | 0.000 |
| C | hydro | 0.3 | 30 | 4.17 ms | 0.50 | 0.104 |
| C | hydro | 1 | 100 | 1.00 ms | 0.68 | 0.783 |
| C | hydro | 1 | 100 | 4.17 ms | 0.49 | 1.072 |
| C | hydro | 1 | 30 | 1.00 ms | 0.00 | 0.011 |
| C | hydro | 1 | 30 | 4.17 ms | 0.15 | 0.598 |
| C | point | 0.3 | 100 | 1.00 ms | 0.80 | 1.452 |
| C | point | 0.3 | 100 | 4.17 ms | 0.61 | 1.974 |
| C | point | 0.3 | 30 | 1.00 ms | 0.72 | 0.061 |
| C | point | 0.3 | 30 | 4.17 ms | 0.50 | 0.113 |
| C | point | 1 | 100 | 1.00 ms | 0.60 | 1.502 |
| C | point | 1 | 100 | 4.17 ms | 0.40 | 1.703 |
| C | point | 1 | 30 | 1.00 ms | 0.48 | 0.067 |
| C | point | 1 | 30 | 4.17 ms | 0.15 | 0.566 |
| flat | hydro | 0.3 | 100 | 1.00 ms | 0.93 | 0.856 |
| flat | hydro | 0.3 | 100 | 4.17 ms | 0.82 | 1.365 |
| flat | hydro | 0.3 | 30 | 1.00 ms | 0.80 | 0.057 |
| flat | hydro | 0.3 | 30 | 4.17 ms | 0.40 | 0.338 |
| flat | hydro | 1 | 100 | 1.00 ms | 0.78 | 0.823 |
| flat | hydro | 1 | 100 | 4.17 ms | 0.47 | 1.046 |
| flat | hydro | 1 | 30 | 1.00 ms | 0.46 | 0.068 |
| flat | hydro | 1 | 30 | 4.17 ms | 0.20 | 0.539 |
| flat | point | 0.3 | 100 | 1.00 ms | 0.80 | 1.401 |
| flat | point | 0.3 | 100 | 4.17 ms | 0.61 | 1.919 |
| flat | point | 0.3 | 30 | 1.00 ms | 0.72 | 0.061 |
| flat | point | 0.3 | 30 | 4.17 ms | 0.50 | 0.113 |
| flat | point | 1 | 100 | 1.00 ms | 0.60 | 1.443 |
| flat | point | 1 | 100 | 4.17 ms | 0.40 | 1.637 |
| flat | point | 1 | 30 | 1.00 ms | 0.48 | 0.067 |
| flat | point | 1 | 30 | 4.17 ms | 0.15 | 0.566 |

## S2-29. Restoring moment against tilt: point representations and a Drake hydroelastic reference (co-design Experiment 2, 2026-12-11)

Scripts `sim/study2/restoring_moment.py` (MuJoCo 4.1 native CPU; data `report/SiT/data/study2_restoring_moment_mj41.json`) and `sim/study2/drake_restoring.py` (Drake 1.58; data `report/SiT/data/study2_drake_restoring.json`); CoP errors `report/SiT/data/study2_restoring_cop_rms.json`.

- Block 16 x 16 x 8 mm, 30 g, tilted theta about the pad's length axis (x), pose fixed except its height; normal load F = 2, 5 N (gravity included). MuJoCo: training contact model, dt 1/240 s, 180 steps, mean of the last 30. Drake: pad shapes compliant hydroelastic (k 1e9 Pa/m per shape, resolution hint 0.5 / 1 / 2 mm), block rigid hydroelastic, SAP 1 ms, 0.3 s, mean of the last 0.05 s.
- CoP y: line of action of the vertical load across the pad (block half-width 8 mm; the tilt lowers the -y edge). MuJoCo: sum(f_z,i y_i)/Fz over the block's contacts; Drake: Mx about the pad's top centre line / Fz. Settled: |Fz/F - 1| < 0.05; unsettled points are excluded from the error.
- Drake's resolution hint changes nothing for boxes and convex hulls (C, F, flat, W results identical at 0.5, 1, 2 mm); it changes sphere meshes (bump).

CoP y (mm) at F = 2 N, tilt 0 / 0.25 / 0.5 / 1 / 2 / 4 / 8 deg (n/s: not settled):

| Representation | CoP y |
|---|---|
| C, Drake hydroelastic (res 0.5 mm) | 0.00 / -0.12 / -0.21 / -0.35 / -0.82 / -1.63 / -3.21 |
| F, Drake hydroelastic (res 0.5 mm) | 0.00 / -2.93 / -4.06 / -5.00 / -5.53 / -6.14 / -6.45 |
| flat, Drake hydroelastic (res 0.5 mm) | -0.01 / -3.56 / -4.51 / -5.56 / -6.41 / -6.86 / -6.84 |
| W, Drake hydroelastic (res 0.5 mm) | 0.00 / -0.99 / -2.08 / -3.80 / -5.21 / -5.86 / -6.30 |
| bump, Drake hydroelastic (res 0.5 mm) | -0.00 / -1.08 / -2.14 / -3.87 / -5.24 / -5.85 / -5.68 |
| C, MuJoCo point, multi-CCD OFF | 0.00 / 0.00 / 0.00 / 0.00 / -0.87 / -1.73 / -2.57 |
| C, MuJoCo point, multi-CCD ON | 0.41 / -0.41 / -0.42 / -0.43 / -0.46 / -1.32 / -3.01 |
| F, MuJoCo point, multi-CCD OFF | 0.00 / -7.02 / -7.02 / -7.02 / -7.01 / -7.01 / -6.99 |
| F, MuJoCo point, multi-CCD ON | 0.00 / -1.80 / -3.61 / -7.02 / -7.01 / -7.00 / -7.00 |
| flat, MuJoCo point, multi-CCD OFF | 0.00 / -2.32 / -4.65 / -7.92 / -7.84 / -7.66 / -7.29 |
| split4, MuJoCo point, multi-CCD OFF | 0.00 / -4.37 / -7.96 / -7.92 / -7.84 / -7.67 / n/s |
| W, MuJoCo point, multi-CCD OFF | 0.00 / -2.46 / -4.38 / -5.82 / -6.76 / -7.59 / n/s |
| W, MuJoCo point, multi-CCD ON | 0.00 / -2.46 / -4.38 / -5.82 / -6.76 / -7.59 / n/s |
| bump, MuJoCo point, multi-CCD OFF | 0.00 / -4.68 / -6.12 / -6.98 / -7.71 / n/s / n/s |
| bump, MuJoCo point, multi-CCD ON | 0.00 / -4.68 / -6.12 / -6.98 / -7.71 / n/s / n/s |

RMS CoP error against the same morphology's Drake reference (res 0.5 mm), tilts 0.25–4 deg, F 2 and 5 N (10 points; split4 against the flat box's reference):

| Representation | CoP RMS (mm) | Not settled |
|---|---|---|
| C, point, multi-CCD OFF | 0.22 | 0/10 |
| C, point, multi-CCD ON | 0.30 | 0/10 |
| F, point, multi-CCD OFF | 3.19 | 0/10 |
| F, point, multi-CCD ON | 1.25 | 0/10 |
| flat, point, multi-CCD OFF | 1.46 | 0/10 |
| split4, point, multi-CCD OFF | 2.15 | 0/10 |
| W, point, multi-CCD OFF | 1.75 | 0/10 |
| W, point, multi-CCD ON | 4.27 | 3/10 |
| bump, point, multi-CCD OFF | 3.03 | 2/10 |
| bump, point, multi-CCD ON | 3.03 | 2/10 |

Drake bump against its own resolution (CoP RMS vs 0.5 mm; wall time per simulated second, single process): 1 mm 0.04 mm, 2.8 vs 8.3 s/s; 2 mm 0.34 mm, 0.9 s/s. Other pads: C 0.4, F 0.2, flat 0.2, W 1.0–1.2 s/s at every hint.

## S2-30. R2 — contact wrench of a held block against tilt, both axes, calibrated and nominal (2026-12-11)

Scripts `sim/study2/tilt_wrench.py` (MuJoCo 4.1 native CPU; data `report/SiT/data/study2_tilt_wrench_mj41.json`, force-bearing contacts of the last step for calibrated 5 N runs included) and `sim/study2/drake_restoring.py --symmetric` (Drake 1.58 hydroelastic reference; `report/SiT/data/study2_drake_tilt_wrench.json`). Summary `report/SiT/data/study2_tilt_wrench_summary.json`; figure `report/SiT/figures/study2/fig2_tilt_wrench.png` (`sim/study2/fig_tilt_wrench.py`). Supersedes S2-29's MuJoCo pass (one axis, positive tilts, nominal stiffness).

- Block 16 x 16 x 8 mm, 30 g, solid inertia; pose held, free in height (`z_only`); tilt theta about x (across the width) or y (along the length): 0, +-0.25, +-0.5, +-1, +-2, +-4 deg; F = 2, 5 N incl. gravity. MuJoCo: training contact model with the S2-20 calibrated time constant per pad and multi-CCD setting (C OFF/ON 8.22, F 5.60, flat and split4 5.79, W 13.22, bump 13.85 ms) and nominal 12 ms; 240 steps, statistics over the last 60. Drake: as S2-29 (k 1e9 Pa/m per shape; resolution 0.5 mm, bump 1 mm), both axes.
- Wrench on the block about its centre: M_dist (contact forces at their points) and M_tors (contact torques, condim 4) kept apart; M_tors about the tilt axes is 0.00 N mm in every run. CoP: vertical-force weighted position across the tilt axis (Drake: moment about the pad's top line / Fz). The moment about the block's centre also carries the lateral forces' lever (feature normals are inclined): for W and bump in Drake it changes sign at small tilt, so the CoP is the compared quantity; k_cop = -Fz dCoP/dtheta at 0 (central difference over +-0.25 deg) is the small-tilt rotational stiffness about the support point.
- Valid (MuJoCo): |Fz/F - 1| < 0.05 and Fz std < 0.05 F, |CoP| <= 8 mm (inside the block), and for W and bump an indentation within the 0.8 mm relief (else lodged). Invalid points are counted, not used. Every Drake point settled.

| Pad | Multi-CCD | Axis | F (N) | Valid / 11 | k_cop point (N mm/deg) | k_cop Drake | CoP RMS vs Drake (mm) | Moment at 0 deg (N mm) |
|---|---|---|---|---|---|---|---|---|
| C | OFF | x | 2 | 11 | -0.0 | 1.0 | 0.19 | 0.00 |
| C | OFF | x | 5 | 11 | -0.0 | 1.6 | 0.23 | 0.00 |
| C | OFF | y | 2 | 11 | 63.8 | 14.5 | 4.14 | 11.43 |
| C | OFF | y | 5 | 11 | 159.6 | 19.4 | 4.68 | 0.00 |
| C | ON | x | 2 | 11 | 3.1 | 1.0 | 0.26 | 0.91 |
| C | ON | x | 5 | 11 | 8.4 | 1.6 | 0.33 | 2.45 |
| C | ON | y | 2 | 11 | 36.2 | 14.5 | 2.93 | 0.00 |
| C | ON | y | 5 | 11 | 39.8 | 19.4 | 2.69 | 0.00 |
| F | OFF | x | 2 | 11 | 56.2 | 23.5 | 2.43 | 0.00 |
| F | OFF | x | 5 | 11 | 140.4 | 27.6 | 3.56 | 0.00 |
| F | OFF | y | 2 | 11 | 63.8 | 31.9 | 2.35 | 0.00 |
| F | OFF | y | 5 | 11 | 159.6 | 34.3 | 3.85 | 0.00 |
| F | ON | x | 2 | 11 | 28.0 | 23.5 | 1.71 | 0.00 |
| F | ON | x | 5 | 11 | 30.9 | 27.6 | 1.57 | 0.00 |
| F | ON | y | 2 | 11 | 36.2 | 31.9 | 1.64 | 0.00 |
| F | ON | y | 5 | 11 | 39.8 | 34.3 | 1.92 | 0.00 |
| flat | OFF | x | 2 | 11 | 36.2 | 28.5 | 1.96 | 0.00 |
| flat | OFF | x | 5 | 11 | 39.8 | 35.1 | 2.18 | 0.00 |
| flat | OFF | y | 2 | 11 | 36.2 | 37.3 | 1.34 | 0.00 |
| flat | OFF | y | 5 | 11 | 39.8 | 54.4 | 1.64 | 0.00 |
| split4 | OFF | x | 2 | 11 | 63.8 | 28.5 | 2.69 | 0.00 |
| split4 | OFF | x | 5 | 11 | 73.2 | 35.1 | 2.95 | 0.00 |
| split4 | OFF | y | 2 | 11 | 33.2 | 37.3 | 0.91 | -0.00 |
| split4 | OFF | y | 5 | 11 | 36.6 | 54.4 | 1.06 | -0.00 |
| W | OFF | x | 2 | 11 | 16.3 | 7.9 | 1.49 | -0.00 |
| W | OFF | x | 5 | 11 | 18.0 | 7.1 | 1.36 | -0.00 |
| W | OFF | y | 2 | 11 | 11.2 | 6.4 | 0.74 | -0.80 |
| W | OFF | y | 5 | 11 | 12.4 | 6.1 | 0.51 | -2.00 |
| W | ON | x | 2 | 11 | 16.3 | 7.9 | 1.49 | -0.00 |
| W | ON | x | 5 | 0 | – | 7.1 | – | – |
| W | ON | y | 2 | 11 | 11.2 | 6.4 | 0.74 | -0.80 |
| W | ON | y | 5 | 0 | – | 6.1 | – | – |
| bump | OFF | x | 2 | 9 | 32.2 | 8.7 | 2.71 | -0.00 |
| bump | OFF | x | 5 | 0 | – | 11.5 | – | – |
| bump | OFF | y | 2 | 11 | 20.3 | 7.2 | 1.41 | 0.00 |
| bump | OFF | y | 5 | 4 | – | 8.5 | 1.02 | – |

Nominal-stiffness rows are in the summary file (`|nominal|` keys). Invalid points (calibrated): W ON at 5 N all 22 (both axes), bump at 5 N 18 of 22 and at 2 N 2 of 22 (x, +-4 deg), all by lodging (indentation past the relief, CoP outside the block).

## S2-31. R1 — the contacts the solver receives per object and pad (2026-12-11)

Script `sim/study2/contact_geometry.py` (native CPU MuJoCo 4.1, S2-20's held-indenter press, each pad's calibrated time constant). Data `report/SiT/data/study2_contact_geometry_mj41.json` (staged load: 2 N for 90 steps, then 5 N for 90) and `..._sudden5N_mj41.json` (5 N from the first step). Figure `report/SiT/figures/study2/fig1_contact_geometry.png` (`sim/study2/fig_contact_geometry.py`). Recorded at the last step: every contact on the object with position, normal, force, collider, distance; active = normal force > 1e-4 N.

| Pad | Multi-CCD | Object | Active contacts | Depth (mm), staged | Colliders touched | Depth (mm), sudden 5 N | Active, sudden |
|---|---|---|---|---|---|---|---|
| C | OFF | sphere | 1 | 0.442 | pad_0 | 0.442 | 1 |
| C | OFF | cylinder_across | 1 | 0.442 | pad_0 | 0.442 | 1 |
| C | OFF | cube | 1 | 0.442 | pad_0 | 0.442 | 1 |
| C | ON | sphere | 1 | 0.442 | pad_0 | 0.442 | 1 |
| C | ON | cylinder_across | 2 | 0.294 | pad_0 | 0.294 | 2 |
| C | ON | cube | 4 | 0.167 | pad_0 | 0.167 | 4 |
| F | OFF | sphere | 1 | 0.442 | pad_0 | 0.442 | 1 |
| F | OFF | cylinder_across | 1 | 0.442 | pad_0 | 0.442 | 1 |
| F | OFF | cube | 1 | 0.442 | pad_0 | 0.442 | 1 |
| F | ON | sphere | 1 | 0.442 | pad_0 | 0.442 | 1 |
| F | ON | cylinder_across | 2 | 0.285 | pad_0 | 0.285 | 2 |
| F | ON | cube | 4 | 0.159 | pad_0 | 0.159 | 4 |
| flat | OFF | sphere | 1 | 0.442 | pad_0 | 0.442 | 1 |
| flat | OFF | cylinder_across | 1 | 0.442 | pad_0 | 0.442 | 1 |
| flat | OFF | cube | 4 | 0.159 | pad_0 | 0.159 | 4 |
| W | OFF | sphere | 4 | 0.849 | pad_0, pad_12, pad_14, pad_15 | 0.834 | 4 |
| W | OFF | cylinder_across | 5 | 0.545 | pad_11, pad_12, pad_13, pad_14, pad_15 | 4.376 | 12 |
| W | OFF | cube | 6 | 0.328 | pad_10, pad_12, pad_14, pad_15, pad_17, pad_9 | 0.393 | 6 |
| bump | OFF | sphere | 2 | 0.679 | pad_23, pad_28 | 0.697 | 2 |
| bump | OFF | cylinder_across | 10 | 0.460 | pad_21, pad_22, pad_23, pad_24, pad_25, pad_26 ... | 4.584 | 22 |
| bump | OFF | cube | 6 | 0.268 | pad_22, pad_23, pad_24, pad_27, pad_28, pad_29 | 4.559 | 20 |

With 5 N applied from the first step, the cylinder sinks through W and bump to the backing (4.38, 4.58 mm) and the cube through bump (4.56 mm); staged, every object settles within 0.27–0.85 mm. On W the ball's staged depth (0.85 mm) exceeds the 0.8 mm relief: it rests on the base between crests (collider pad_0).

## S2-32. One feature pressed by a rigid plate: Newton and Drake hydroelastic against the ideal field (B5, 2026-12-11)

Script `sim/study2/hydro_single_feature.py`. Data `report/SiT/data/study2_hydro_single_feature.json` (sphere rows transcribed from the printed output of a run that timed out before writing; crest rows written by the run). One bump sphere (R 1.5 mm) or one W crest hull from the SSoT, compliant with k = 1e9 Pa/m (Drake: E = k x inscribed depth); a rigid 10 x 10 x 2 mm plate pressed by F per feature. Ideal: p = k x distance to the feature's surface, integrated over the plate's cut (crest: the exposed 0.8 mm; its hull reaches 0.8 mm into the base). Newton: GPU, one world, dt 1/960 s, 1,200 steps; Drake: SAP 1 ms, 0.4 s.

| Feature | Model | Depth (mm) at 0.02 / 0.05 / 0.1 / 0.2 / 0.5 N |
|---|---|---|
| sphere | ideal | 0.066 / 0.106 / 0.151 / 0.217 / 0.355 |
| sphere | drake res0.5 | 0.070 / 0.107 / 0.149 / 0.209 / 0.334 |
| sphere | drake res0.25 | 0.063 / 0.099 / 0.141 / 0.201 / 0.327 |
| sphere | newton res64 band6 | 0.067 / 0.107 / 0.152 / 0.218 / 0.357 |
| sphere | newton res64 band1 | 0.067 / 0.107 / 0.152 / 0.219 / 0.357 |
| sphere | newton res128 band1 | 0.067 / 0.106 / 0.152 / 0.218 / 0.357 |
| sphere | newton res32 band1 | 0.069 / 0.109 / 0.154 / 0.221 / 0.360 |
| crest | ideal | 0.101 / 0.137 / 0.172 / 0.217 / 0.307 |
| crest | drake res0.5 | 0.103 / 0.140 / 0.176 / 0.223 / 0.319 |
| crest | drake res0.25 | 0.103 / 0.140 / 0.176 / 0.223 / 0.319 |
| crest | newton res64 band6 | 0.033 / 0.063 / 0.078 / 0.105 / 0.159 |
| crest | newton res64 band1 | 0.101 / 0.137 / 0.173 / 0.219 / 0.309 |
| crest | newton res128 band1 | 0.101 / 0.137 / 0.173 / 0.218 / 0.308 |
| crest | newton res32 band1 | 0.048 / 0.062 / 0.082 / 0.110 / 0.165 |

Study 2's Newton scenes used resolution 64 with a +-6 mm band for single hulls and 32 with +-3 mm for W's crest hulls (`scenes/newton_pad.py` SDF).

## S2-33. Calibration against Drake, and the tilt wrench at the Drake-calibrated stiffness (2026-12-11)

Scripts `sim/study2/calibrate_native.py --drake` (data `report/SiT/data/study2_calibration_native_drake_mj41.json`: S2-20's protocol with Drake's S2-26 depths as the reference) and `sim/study2/tilt_wrench.py --drake-cal` (data `report/SiT/data/study2_tilt_wrench_drakecal_mj41.json`, summary `..._drakecal_summary.json`). Reason: S2-32 shows Newton's W reference is too stiff and Drake's matches the ideal field.

| Pad | Multi-CCD | tc vs Newton ref (ms) | tc vs Drake ref (ms) | Held-out RMS vs Drake, nominal / calibrated (mm) |
|---|---|---|---|---|
| C | OFF | 8.22 | 8.47 | 0.398 / 0.231 |
| C | ON | 8.22 | 8.47 | 0.233 / 0.136 |
| F | OFF | 5.60 | 6.63 | 0.491 / 0.305 |
| F | ON | 5.60 | 6.63 | 0.239 / 0.104 |
| W | OFF | 13.22 | 17.97 | 0.279 / 0.112 |
| W | ON | 13.22 | 17.97 | 0.279 / 1.297 |
| bump | OFF | 13.85 | 22.45 | 0.288 / 1.486 |
| bump | ON | 13.85 | 22.45 | 0.288 / 1.481 |
| flat | OFF | 5.79 | 6.31 | 0.375 / 0.218 |
| flat | ON | 5.79 | 6.31 | 0.273 / 0.140 |

Tilt wrench at the Drake-calibrated time constant (same protocol as S2-30):

| Pad | Multi-CCD | Axis | F (N) | Valid / 11 | k_cop point / Drake (N mm/deg) | CoP RMS (mm) |
|---|---|---|---|---|---|---|
| C | OFF | x | 2 | 11 | -0.0 / 1.0 | 0.19 |
| C | OFF | x | 5 | 11 | -0.0 / 1.6 | 0.23 |
| C | OFF | y | 2 | 11 | 63.8 / 14.5 | 4.14 |
| C | OFF | y | 5 | 11 | 159.6 / 19.4 | 4.68 |
| C | ON | x | 2 | 11 | 3.1 / 1.0 | 0.27 |
| C | ON | x | 5 | 11 | 8.4 / 1.6 | 0.33 |
| C | ON | y | 2 | 11 | 35.1 / 14.5 | 2.91 |
| C | ON | y | 5 | 11 | 38.8 / 19.4 | 2.64 |
| F | OFF | x | 2 | 11 | 56.2 / 23.5 | 2.43 |
| F | OFF | x | 5 | 11 | 140.4 / 27.6 | 3.56 |
| F | OFF | y | 2 | 11 | 63.8 / 31.9 | 2.35 |
| F | OFF | y | 5 | 11 | 159.6 / 34.3 | 3.85 |
| F | ON | x | 2 | 11 | 28.0 / 23.5 | 1.71 |
| F | ON | x | 5 | 11 | 30.9 / 27.6 | 1.57 |
| F | ON | y | 2 | 11 | 36.2 / 31.9 | 1.64 |
| F | ON | y | 5 | 11 | 39.8 / 34.3 | 1.92 |
| flat | OFF | x | 2 | 11 | 36.2 / 28.5 | 1.96 |
| flat | OFF | x | 5 | 11 | 39.8 / 35.1 | 2.18 |
| flat | OFF | y | 2 | 11 | 36.2 / 37.3 | 1.34 |
| flat | OFF | y | 5 | 11 | 39.8 / 54.4 | 1.64 |
| split4 | OFF | x | 2 | 11 | 63.8 / 28.5 | 2.69 |
| split4 | OFF | x | 5 | 11 | 73.2 / 35.1 | 2.95 |
| split4 | OFF | y | 2 | 11 | 33.2 / 37.3 | 0.91 |
| split4 | OFF | y | 5 | 11 | 36.6 / 54.4 | 1.06 |
| W | OFF | x | 2 | 11 | 9.3 / 7.9 | 0.59 |
| W | OFF | x | 5 | 0 | – / 7.1 | – |
| W | OFF | y | 2 | 11 | 6.4 / 6.4 | 0.19 |
| W | OFF | y | 5 | 0 | – / 6.1 | – |
| W | ON | x | 2 | 11 | 9.3 / 7.9 | 0.59 |
| W | ON | x | 5 | 0 | – / 7.1 | – |
| W | ON | y | 2 | 11 | 6.4 / 6.4 | 0.19 |
| W | ON | y | 5 | 0 | – / 6.1 | – |
| bump | OFF | x | 2 | 9 | 12.8 / 8.7 | 1.02 |
| bump | OFF | x | 5 | 0 | – / 11.5 | – |
| bump | OFF | y | 2 | 11 | 8.0 / 7.2 | 0.10 |
| bump | OFF | y | 5 | 0 | – / 8.5 | – |

## S2-34. R3 — contact wrench while the task cylinder rolls: point (Drake-calibrated) vs Drake hydroelastic (2026-12-11)

Script `sim/study2/roll_wrench.py`. Data `report/SiT/data/study2_roll_wrench.json`. Cylinder R 15 x 70 mm, 30 g, across the pad; x driven at 20 mm/s (ramped), z free under F (incl. gravity), rotation about its axis free; x -12 to +12 mm. Point: native MuJoCo 4.1, velocity actuator kv 3000, each pad's Drake-calibrated time constant (S2-33), dt 1/240 s. Hydroelastic: Drake 1.58 SAP 1 ms, pad shapes compliant (k 1e9 Pa/m per shape; resolution 0.5 mm, bump 1 mm), PD velocity servo (d 3000), revolute axis. Per step after the ramp: Fz, Fx (on the cylinder; negative = resisting the motion), CoP x offset from the axis (vertical-force weighted; Drake: moment about the axis line / Fz, the lateral lever ignored), force-bearing contacts (Drake: hydroelastic contact surfaces).

| Model | Pad | Multi-CCD | F (N) | Fz std / F | largest Fz step / F | Fx mean ± std (N) | CoP offset mean ± std (mm) | largest CoP step (mm) | Active | Changes /s | Support lost |
|---|---|---|---|---|---|---|---|---|---|---|---|
| hydro | C | – | 1 | 0.000 | 0.000 | -0.056 ± 0.001 | +0.81 ± 0.02 | 0.01 | 1.0 | 0 | 0.00 |
| hydro | C | – | 2 | 0.000 | 0.000 | -0.135 ± 0.003 | +0.98 ± 0.03 | 0.01 | 1.0 | 0 | 0.00 |
| hydro | F | – | 1 | 0.000 | 0.001 | -0.028 ± 0.004 | +0.40 ± 0.06 | 0.03 | 1.0 | 0 | 0.00 |
| hydro | F | – | 2 | 0.000 | 0.000 | -0.078 ± 0.005 | +0.56 ± 0.04 | 0.02 | 1.0 | 0 | 0.00 |
| hydro | W | – | 1 | 0.001 | 0.005 | -0.061 ± 0.054 | +0.88 ± 0.79 | 0.33 | 3.6 | 10 | 0.00 |
| hydro | W | – | 2 | 0.000 | 0.002 | -0.155 ± 0.101 | +1.11 ± 0.74 | 0.19 | 4.1 | 10 | 0.00 |
| hydro | bump | – | 1 | 0.002 | 0.007 | -0.049 ± 0.064 | +0.71 ± 0.95 | 0.53 | 6.6 | 10 | 0.00 |
| hydro | bump | – | 2 | 0.001 | 0.003 | -0.130 ± 0.123 | +0.93 ± 0.90 | 0.31 | 7.4 | 10 | 0.00 |
| hydro | flat | – | 1 | 0.000 | 0.002 | -0.024 ± 0.004 | +0.33 ± 0.06 | 0.04 | 1.0 | 0 | 0.00 |
| hydro | flat | – | 2 | 0.000 | 0.001 | -0.067 ± 0.006 | +0.48 ± 0.04 | 0.02 | 1.0 | 0 | 0.00 |
| point | C | OFF | 1 | 0.000 | 0.001 | +0.002 ± 0.024 | -0.00 ± 0.03 | 0.12 | 1.0 | 0 | 0.00 |
| point | C | OFF | 2 | 0.000 | 0.001 | +0.002 ± 0.025 | -0.00 ± 0.03 | 0.12 | 1.0 | 0 | 0.00 |
| point | C | ON | 1 | 0.000 | 0.002 | -0.002 ± 0.024 | +0.00 ± 0.00 | 0.00 | 2.0 | 0 | 0.00 |
| point | C | ON | 2 | 0.000 | 0.001 | -0.006 ± 0.024 | +0.00 ± 0.00 | 0.00 | 2.0 | 0 | 0.00 |
| point | F | OFF | 1 | 0.000 | 0.001 | +0.002 ± 0.024 | -0.01 ± 0.03 | 0.12 | 1.0 | 0 | 0.00 |
| point | F | OFF | 2 | 0.000 | 0.001 | +0.002 ± 0.025 | -0.01 ± 0.03 | 0.12 | 1.0 | 0 | 0.00 |
| point | F | ON | 1 | 0.000 | 0.000 | +0.002 ± 0.024 | -0.00 ± 0.00 | 0.00 | 2.0 | 0 | 0.00 |
| point | F | ON | 2 | 0.000 | 0.000 | +0.002 ± 0.024 | -0.00 ± 0.00 | 0.00 | 2.0 | 0 | 0.00 |
| point | W | OFF | 1 | 0.003 | 0.009 | -0.019 ± 0.078 | +0.34 ± 0.97 | 1.09 | 2.9 | 10 | 0.00 |
| point | W | OFF | 2 | 0.004 | 0.033 | -0.052 ± 0.113 | +0.42 ± 0.73 | 0.74 | 3.5 | 10 | 0.00 |
| point | bump | OFF | 1 | 0.002 | 0.009 | -0.011 ± 0.076 | +0.23 ± 0.91 | 1.00 | 5.6 | 10 | 0.00 |
| point | bump | OFF | 2 | 0.019 | 0.089 | -0.054 ± 0.097 | +0.43 ± 0.72 | 1.60 | 6.6 | 12 | 0.00 |
| point | flat | OFF | 1 | 0.000 | 0.001 | +0.002 ± 0.024 | -0.00 ± 0.01 | 0.05 | 1.0 | 0 | 0.00 |
| point | flat | OFF | 2 | 0.000 | 0.000 | +0.002 ± 0.024 | -0.00 ± 0.01 | 0.06 | 1.0 | 0 | 0.00 |

Hydroelastic contact surfaces count as one active entry per surface. Drake's hydroelastic dissipation was left at its default; the rolling resistance it shows is not checked against a physical measurement.

## S2-35. The lodging in S2-33 was the sudden load: W's load range, and the tilt wrench with the load ramped (2026-12-11)

Scripts `sim/study2/w_load_range.py` (data `report/SiT/data/study2_w_load_range_mj41.json`) and `sim/study2/tilt_wrench.py --drake-cal --ramp` (data `report/SiT/data/study2_tilt_wrench_drakecal_ramp_mj41.json`, summary `..._ramp_summary.json`). S2-30 and S2-33 applied the load from the first step; S2-31 shows a load applied at once sinks objects through W and bump.

W, multi-CCD off, staged loads 1–10 N (90 steps each), lodged if depth > 0.85 mm; held-out RMS against Drake (S2-20 protocol):

| tc (ms) | Held-out RMS vs Drake (mm) | Largest load without lodging, block / cube / bar, centred and offset (N) |
|---|---|---|
| 12 | 0.279 | block16 centred 10, block16 offset 10, cube10 centred 10, cube10 offset 10, bar10 centred 10, bar10 offset 10 |
| 13 | 0.251 | block16 centred 10, block16 offset 10, cube10 centred 10, cube10 offset 10, bar10 centred 10, bar10 offset 10 |
| 14 | 0.220 | block16 centred 10, block16 offset 10, cube10 centred 10, cube10 offset 10, bar10 centred 10, bar10 offset 10 |
| 15 | 0.194 | block16 centred 10, block16 offset 10, cube10 centred 10, cube10 offset 10, bar10 centred 10, bar10 offset 10 |
| 16 | 0.165 | block16 centred 10, block16 offset 10, cube10 centred 10, cube10 offset 10, bar10 centred 10, bar10 offset 10 |
| 17.97 | 0.112 | block16 centred 10, block16 offset 10, cube10 centred 10, cube10 offset 10, bar10 centred 10, bar10 offset 10 |

Tilt wrench, Drake-calibrated time constants, load ramped over 0.5 s (360 steps, last 60):

| Pad | Multi-CCD | Axis | F (N) | Valid / 11 | k_cop point / Drake (N mm/deg) | CoP RMS (mm) |
|---|---|---|---|---|---|---|
| C | OFF | x | 2 | 11 | -0.0 / 1.0 | 0.19 |
| C | OFF | x | 5 | 11 | -0.0 / 1.6 | 0.23 |
| C | OFF | y | 2 | 11 | 63.8 / 14.5 | 4.14 |
| C | OFF | y | 5 | 11 | 159.6 / 19.4 | 4.68 |
| C | ON | x | 2 | 11 | 3.1 / 1.0 | 0.27 |
| C | ON | x | 5 | 11 | 8.4 / 1.6 | 0.33 |
| C | ON | y | 2 | 11 | 35.1 / 14.5 | 2.91 |
| C | ON | y | 5 | 11 | 38.8 / 19.4 | 2.64 |
| F | OFF | x | 2 | 11 | 56.2 / 23.5 | 2.43 |
| F | OFF | x | 5 | 11 | 140.4 / 27.6 | 3.56 |
| F | OFF | y | 2 | 11 | 63.8 / 31.9 | 2.35 |
| F | OFF | y | 5 | 11 | 159.6 / 34.3 | 3.85 |
| F | ON | x | 2 | 11 | 28.0 / 23.5 | 1.71 |
| F | ON | x | 5 | 11 | 30.9 / 27.6 | 1.57 |
| F | ON | y | 2 | 11 | 36.2 / 31.9 | 1.64 |
| F | ON | y | 5 | 11 | 39.8 / 34.3 | 1.92 |
| flat | OFF | x | 2 | 11 | 36.2 / 28.5 | 1.96 |
| flat | OFF | x | 5 | 11 | 39.8 / 35.1 | 2.18 |
| flat | OFF | y | 2 | 11 | 36.2 / 37.3 | 1.34 |
| flat | OFF | y | 5 | 11 | 39.8 / 54.4 | 1.64 |
| split4 | OFF | x | 2 | 11 | 63.8 / 28.5 | 2.69 |
| split4 | OFF | x | 5 | 11 | 73.2 / 35.1 | 2.95 |
| split4 | OFF | y | 2 | 11 | 33.2 / 37.3 | 0.91 |
| split4 | OFF | y | 5 | 11 | 36.6 / 54.4 | 1.06 |
| W | OFF | x | 2 | 11 | 9.3 / 7.9 | 0.59 |
| W | OFF | x | 5 | 11 | 12.3 / 7.1 | 0.89 |
| W | OFF | y | 2 | 11 | 6.4 / 6.4 | 0.19 |
| W | OFF | y | 5 | 11 | 8.5 / 6.1 | 0.20 |
| W | ON | x | 2 | 11 | 9.3 / 7.9 | 0.59 |
| W | ON | x | 5 | 11 | 12.3 / 7.1 | 0.89 |
| W | ON | y | 2 | 11 | 6.4 / 6.4 | 0.19 |
| W | ON | y | 5 | 11 | 8.5 / 6.1 | 0.20 |
| bump | OFF | x | 2 | 11 | 12.8 / 8.7 | 1.11 |
| bump | OFF | x | 5 | 11 | 15.4 / 11.5 | 0.93 |
| bump | OFF | y | 2 | 11 | 8.0 / 7.2 | 0.10 |
| bump | OFF | y | 5 | 11 | 9.8 / 8.5 | 0.14 |

## S2-36. One set of wrench measurands for MuJoCo and Drake (P0, 2026-12-11)

Script `sim/study2/tilt_measurands.py` (measurands from `design/core/contact_mechanics/wrench.py`). Data `report/SiT/data/study2_tilt_measurands.json`, summary `..._summary.json`. Conventions frozen from here on: reference point o = (0, 0, 0), the pad's top under the block's nominal centre; reference plane z = 0; F = sum f_i, M_o = sum (p_i - o) x f_i + tau_i; primary CoP = vertical-force-weighted (sum f_z,i p_i / sum f_z,i; Drake: pressure at each contact-surface face centroid x face area x face normal); secondary = line of action of (F, M_o) at z = 0; secant stiffness over +-0.25 deg reported with whether MuJoCo's force-bearing contact set is the same at -0.25, 0, +0.25 deg (if not: finite-angle effective stiffness, not infinitesimal).
Setup as S2-35 (MuJoCo: Drake-calibrated time constants, load ramped; Drake: S2-29/S2-30 settings). S2-29 to S2-35 compared MuJoCo's vertical CoP with Drake's line of action; the two differ by 0.3–1 mm in Drake (friction and inclined surface normals) and by < 0.05 mm in MuJoCo.

| Pad | Multi-CCD | Axis | F (N) | Valid / 10 | Vertical-CoP RMS vs Drake (mm) | Line-of-action RMS (mm) | Secant k MuJoCo / Drake (N mm/deg) | MuJoCo active set unchanged over +-0.25 deg |
|---|---|---|---|---|---|---|---|---|
| C | OFF | x | 2 | 10 | 0.23 | 0.20 | 0.0 / 1.0 | False |
| C | OFF | x | 5 | 10 | 0.24 | 0.24 | 0.0 / 1.6 | False |
| C | OFF | y | 2 | 10 | 3.80 | 3.95 | 63.8 / 14.5 | False |
| C | OFF | y | 5 | 10 | 4.79 | 4.91 | 159.6 / 19.4 | False |
| F | OFF | x | 2 | 10 | 2.33 | 2.55 | 56.2 / 23.5 | False |
| F | OFF | x | 5 | 10 | 3.81 | 3.73 | 140.4 / 27.6 | False |
| F | OFF | y | 2 | 10 | 2.34 | 2.47 | 63.8 / 31.9 | False |
| F | OFF | y | 5 | 10 | 4.21 | 4.04 | 159.6 / 34.3 | False |
| F | ON | x | 2 | 10 | 1.68 | 1.80 | 28.0 / 23.5 | True |
| F | ON | x | 5 | 10 | 1.59 | 1.65 | 30.9 / 27.6 | True |
| F | ON | y | 2 | 10 | 1.63 | 1.72 | 36.2 / 31.9 | True |
| F | ON | y | 5 | 10 | 1.98 | 2.01 | 39.8 / 34.3 | True |
| flat | OFF | x | 2 | 10 | 1.77 | 2.06 | 36.2 / 28.5 | True |
| flat | OFF | x | 5 | 10 | 1.98 | 2.29 | 39.8 / 35.1 | True |
| flat | OFF | y | 2 | 10 | 1.39 | 1.41 | 36.2 / 37.3 | True |
| flat | OFF | y | 5 | 10 | 1.74 | 1.72 | 39.8 / 54.4 | True |
| W | OFF | x | 2 | 10 | 0.30 | 0.63 | 9.3 / 7.9 | False |
| W | OFF | x | 5 | 10 | 0.53 | 0.94 | 12.3 / 7.1 | False |
| W | OFF | y | 2 | 10 | 0.52 | 0.19 | 6.4 / 6.4 | True |
| W | OFF | y | 5 | 10 | 0.53 | 0.21 | 8.5 / 6.1 | False |
| bump | OFF | x | 2 | 10 | 0.96 | 1.19 | 12.8 / 8.7 | False |
| bump | OFF | x | 5 | 10 | 0.75 | 1.00 | 15.4 / 11.5 | False |
| bump | OFF | y | 2 | 10 | 0.24 | 0.11 | 8.0 / 7.2 | True |
| bump | OFF | y | 5 | 10 | 0.47 | 0.15 | 9.8 / 8.5 | True |
