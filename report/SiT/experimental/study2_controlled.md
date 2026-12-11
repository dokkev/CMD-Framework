# SiT Study 2 — controlled contact experiments (raw records)

Raw data and setup for [SiT Study 2](../study2/study2.md); readings are in the study report. Data in `report/SiT/data/`, scripts in `sim/newton19/`.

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
