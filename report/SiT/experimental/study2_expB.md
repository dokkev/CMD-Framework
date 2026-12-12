# SiT Study 2 — Experiment B: candidates through the MuJoCo pipeline (experimental record)

2026-12-11. Candidates from Experiment A added to the SSoT catalog (`bump_s6`: staggered bumps, pitch 6 mm, 21 spheres; `bump_c6`: bumps on a curved base (3.2 mm half-ellipse), pitch 6 mm; `bump_p8`: grid, pitch 8 mm, 16 spheres; all R 1.5 mm, relief 0.8 mm), passing the envelope / intended-face and cross-engine tests. Native CPU MuJoCo 4.1, multi-CCD off unless named; Drake 1.58 hydroelastic on each candidate's own shapes as its reference (resolution 1 mm for spheres).

## B2 — normal calibration against each pad's own Drake reference

Scripts `sim/study2/drake_static.py` (references, `report/SiT/data/study2_drake_static.json`) and `sim/study2/calibrate_native.py --drake` (`report/SiT/data/study2_calibration_native_drake_mj41.json`): ball at 5 N, one solref time constant per pad and multi-CCD setting, frozen; held-out: the other four objects at 2 / 5 / 20 N.

| Pad | Multi-CCD | Calibrated tc (ms) | Held-out RMS, nominal / calibrated (mm) |
|---|---|---|---|
| F | ON | 6.63 | 0.239 / 0.104 |
| flat | ON | 6.31 | 0.273 / 0.140 |
| W | OFF | 17.97 | 0.279 / 0.112 |
| bump | OFF | 22.45 | 0.288 / 1.486 |
| bump_s6 | OFF | 17.59 | 0.324 / 0.157 |
| bump_c6 | OFF | 25.24 | 0.361 / 0.312 |
| bump_c6 | ON | 25.24 | 0.362 / 0.212 |
| bump_p8 | OFF | 24.54 | 0.356 / 1.317 |

Drake depths of the candidates reach the relief at 5–20 N (e.g. bump_s6 cube 0.81 mm at 5 N, bump_p8 cube 0.84 mm): with fewer bumps each carries more load and the object approaches the base.

## B3 — tilt wrench against each pad's own Drake reference (S2-36 measurands)

Script `sim/study2/tilt_measurands.py --pads=bump_s6,bump_c6,bump_p8` (appended to `report/SiT/data/study2_tilt_measurands.json`); summary `report/SiT/data/study2_expB_tilt_summary.json`. Drake-calibrated time constants, load ramped; valid: |Fz/F - 1| < 0.05, |CoP| <= 8 mm, indentation <= relief + 0.05 mm for structured pads. Drake CoP travel = mean |CoP| at +-4 deg.

| Pad | Multi-CCD | Axis | F (N) | Valid / 10 | Vertical-CoP RMS vs Drake (mm) | Drake CoP travel at 4 deg (mm) |
|---|---|---|---|---|---|---|
| F | OFF | x | 2 | 10 | 2.33 | 6.2 |
| F | OFF | x | 5 | 10 | 3.81 | 5.7 |
| F | OFF | y | 2 | 10 | 2.34 | 6.9 |
| F | OFF | y | 5 | 10 | 4.21 | 6.3 |
| F | ON | x | 2 | 10 | 1.68 | 6.2 |
| F | ON | x | 5 | 10 | 1.59 | 5.7 |
| F | ON | y | 2 | 10 | 1.63 | 6.9 |
| F | ON | y | 5 | 10 | 1.98 | 6.3 |
| flat | OFF | x | 2 | 10 | 1.77 | 6.9 |
| flat | OFF | x | 5 | 10 | 1.98 | 6.1 |
| flat | OFF | y | 2 | 10 | 1.39 | 6.9 |
| flat | OFF | y | 5 | 10 | 1.74 | 6.4 |
| W | OFF | x | 2 | 10 | 0.30 | 6.3 |
| W | OFF | x | 5 | 10 | 0.53 | 5.5 |
| W | OFF | y | 2 | 10 | 0.52 | 6.0 |
| W | OFF | y | 5 | 10 | 0.53 | 5.3 |
| bump | OFF | x | 2 | 10 | 0.96 | 5.9 |
| bump | OFF | x | 5 | 10 | 0.75 | 5.3 |
| bump | OFF | y | 2 | 10 | 0.24 | 6.1 |
| bump | OFF | y | 5 | 10 | 0.47 | 5.4 |
| bump_s6 | OFF | x | 2 | 10 | 0.16 | 6.1 |
| bump_s6 | OFF | x | 5 | 10 | 0.13 | 5.6 |
| bump_s6 | OFF | y | 2 | 10 | 0.15 | 5.7 |
| bump_s6 | OFF | y | 5 | 10 | 0.14 | 4.9 |
| bump_c6 | OFF | x | 2 | 8 | 0.00 | 0.2 |
| bump_c6 | OFF | x | 5 | 6 | 0.09 | 1.3 |
| bump_c6 | OFF | y | 2 | 10 | 0.20 | 5.3 |
| bump_c6 | OFF | y | 5 | 6 | 0.51 | 5.1 |
| bump_p8 | OFF | x | 2 | 10 | 1.33 | 5.9 |
| bump_p8 | OFF | x | 5 | 10 | 1.79 | 5.3 |
| bump_p8 | OFF | y | 2 | 10 | 1.33 | 5.9 |
| bump_p8 | OFF | y | 5 | 10 | 1.79 | 5.3 |

## B5 — reliability screen (opposing contacts, tilted rim, sudden and approach loads)

Scripts `sim/study2/opposing.py` and `sim/study2/tilt_transient.py` with `--pads=W,bump,bump_s6,bump_c6,bump_p8`, at the training time constant (12 ms, `nominal`) and at each pad's Drake-calibrated one (`drakecal`). Data `report/SiT/data/study2_expB_opposing_{nominal,drakecal}.json`, `study2_expB_tilt_transient_{nominal,drakecal}.json`. Multi-CCD off. Opposing: worst over ball/cylinder/cube x 2/5 N, hold and shear phases. Tilted rim: status / sink at 5 then 20 N. Sudden (step) and approach (0.3 m/s) 5 N: final depth (mm), lodged if > 1 mm, fell through if > 10 mm.

| Stiffness | Pad | Opposing: max spin (rad/s), max pen (mm), backing frac, ejected | Tilted rim | Step ball / step cube / approach ball / approach cube |
|---|---|---|---|---|
| nominal | W | 2.1, 0.69, 0.00, 0 | 5 N held 1.0 mm, 20 N held 1.3 mm | 0.80 (ok) / 0.32 (ok) / 0.80 (ok) / 0.34 (ok) |
| nominal | bump | 2.4, 0.69, 0.00, 0 | 5 N held 1.1 mm, 20 N held 1.3 mm | 0.64 (ok) / 2.88 (lodged) / 0.64 (ok) / 2.88 (lodged) |
| nominal | bump_s6 | 1.6, 0.69, 0.00, 0 | 5 N held 2.0 mm, 20 N held 2.4 mm | 0.88 (ok) / 0.45 (ok) / 0.87 (ok) / 0.44 (ok) |
| nominal | bump_c6 | 1.5, 0.70, 0.00, 0 | 5 N held 3.5 mm, 20 N held 3.7 mm | 0.60 (ok) / 0.61 (ok) / 0.60 (ok) / 0.61 (ok) |
| nominal | bump_p8 | 1.5, 0.69, 0.00, 0 | 5 N held 2.2 mm, 20 N held 2.4 mm | 0.60 (ok) / 0.60 (ok) / 0.60 (ok) / 0.60 (ok) |
| drakecal | W | 2.3, 0.91, 0.00, 0 | 5 N fell_through | 0.95 (ok) / 0.49 (ok) / 0.95 (ok) / 0.49 (ok) |
| drakecal | bump | 2.9, 1.03, 0.00, 0 | 5 N fell_through | 6.87 (lodged) / 7.77 (lodged) / 8.56 (lodged) / 9.37 (lodged) |
| drakecal | bump_s6 | 2.0, 0.89, 0.00, 0 | 5 N fell_through | 1.01 (lodged) / 0.61 (ok) / 1.01 (lodged) / 0.60 (ok) |
| drakecal | bump_c6 | 2.4, 1.44, 0.00, 0 | 5 N fell_through | 1.07 (lodged) / 1.68 (lodged) / 10.98 (fell_through) / 1.93 (lodged) |
| drakecal | bump_p8 | 2.8, 1.38, 0.00, 0 | 5 N fell_through | 1.02 (lodged) / 0.96 (ok) / 1.02 (lodged) / 9.56 (lodged) |

## B4 — rolling the task cylinder over bump_s6 (wrench continuity)

Script `sim/study2/roll_wrench.py --pads=bump_s6` (appended to `report/SiT/data/study2_roll_wrench.json`; protocol S2-34): point at the Drake-calibrated tau (17.6 ms) and Drake hydroelastic on bump_s6. A one-off rerun at the training tau 12 ms for bump_s6 and W (printed, from the same function):

| Model | Pad | F (N) | Fz std / F | largest Fz step / F | CoP offset mean ± std (mm) | largest CoP step (mm) | Active |
|---|---|---|---|---|---|---|---|
| hydro  | bump_s6 | 1 | 0.001 | 0.002 | +1.20 ± 0.57 | 0.14 | 3.2 |
| hydro  | bump_s6 | 2 | 0.000 | 0.001 | +1.39 ± 0.51 | 0.11 | 3.7 |
| point (Drake-cal) | bump_s6 | 1 | 0.007 | 0.024 | +0.48 ± 0.45 | 1.00 | 2.5 |
| point (Drake-cal) | bump_s6 | 2 | 0.069 | 1.515 | +0.45 ± 0.46 | 1.00 | 3.1 |
| hydro  | W | 1 | 0.001 | 0.005 | +0.88 ± 0.79 | 0.33 | 3.6 |
| hydro  | W | 2 | 0.000 | 0.002 | +1.11 ± 0.74 | 0.19 | 4.1 |
| point (Drake-cal) | W | 1 | 0.003 | 0.009 | +0.34 ± 0.97 | 1.09 | 2.9 |
| point (Drake-cal) | W | 2 | 0.004 | 0.033 | +0.42 ± 0.73 | 0.74 | 3.5 |
| point (12 ms) | bump_s6 | 1 | 0.004 | 0.019 | +0.32 ± 0.57 | 0.81 | 2.0 |
| point (12 ms) | bump_s6 | 2 | 0.001 | 0.007 | +0.37 ± 0.41 | 0.62 | 2.6 |
| point (12 ms) | W | 1 | 0.003 | 0.025 | +0.18 ± 1.08 | 1.68 | 2.7 |
| point (12 ms) | W | 2 | 0.001 | 0.007 | +0.23 ± 0.93 | 0.77 | 3.0 |

## B1 / central figure — generated contacts and wrench at one common setting

Script `sim/study2/central_figure.py`; data `report/SiT/data/study2_central_figure.json`; figure `report/SiT/figures/study2/fig3_central_morphology_contacts_wrench.png`. Training contact model (tau 12 ms), block at 5 N ramped, tilt about x; contacts recorded at +1 deg; CoP vs Drake on the same pad. CoP RMS over +-4 deg: F (1 contact) 3.64 mm, F + multi-CCD 1.08 mm, W 1.02 mm, bump_s6 0.59 mm; force-bearing contacts at +1 deg: 1, 4, 8, 8 (bump_s6: one per sphere under the block, on the spheres' apexes).
