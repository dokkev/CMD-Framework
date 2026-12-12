# SiT Study 2 — Experiment A: morphology–representation screen (experimental record)

2026-12-11. Script `design/scripts/stay_in_touch/study2_expA_screen.py`, figure script `study2_expA_figure.py`; data `report/SiT/data/study2_analysis/expA_screen.json`; figure `report/SiT/figures/study2/figB_expA_screen.png`. Geometry from the SSoT (`design/core/contact_surface`; new options `arrangement` grid/staggered and `base_ellipse_mm` curved base, tests in `design/tests/test_contact_surface.py`).

**Method (static, analytical).** Reference: Winkler foundation on each pad's own face (k_a 1e9 Pa/m). Morphology-constrained sparse representation: one equal-stiffness unilateral spring per collision shape as a point-contact pipeline with multi-CCD off makes it against a flat face (sphere: closest point of the tilted face rectangle, rim contact beyond its edge; hull: deepest vertex within the footprint; box base: corners of the overlap; single smooth hull: its deepest face point, or with '+mccd' the penetrating region's four diagonal extremes); stiffness fitted once (block at the first position, 0 deg, 5 N: same approach as the reference) and frozen. Indenters: 16 x 16 mm block, 10 mm cube; positions: phases (0,0), (1/2,0), (0,1/2), (1/2,1/2), (1/4,1/4) of the pitch, plus one near-edge position (indenter side at the pad side); F 2, 5 N; tilt +-0.25..4 deg about x and y. Measurand: vertical-force CoP across the tilt axis (S2-36 convention). Utility: the reference's own CoP travel at 4 deg. lambda = pitch / the reference's active extent across the tilt axis at 0 deg. Two model corrections during the run (recorded): single smooth hulls first had no vertex under the footprint (all conditions failed) -> deepest face point; spheres were first dropped when their contact point left the footprint by a fraction of a mm (made pitch 4 look worse, 2.31 mm) -> sphere-rectangle distance.

| Pad | Shapes | Block16 CoP RMS mean / worst / near-edge (mm) | Active | lambda | Ref CoP travel 4 deg (mm) | Cube10 mean / worst (mm) |
|---|---|---|---|---|---|---|
| bump_p4_R1.5_e0.8_grid_base3.2 | 46 | 0.44 / 0.60 / 0.28 | 11.0 | 0.46 | 3.75 | 0.37 / 0.71 |
| bump_p6_R1.5_e0.8_grid_base3.2 | 22 | 0.46 / 0.52 / 0.42 | 4.0 | 3.04 | 3.23 | 0.43 / 0.55 |
| bump_p6_R1.5_e0.8_staggered | 21 | 0.51 / 0.62 / 0.51 | 7.7 | 0.54 | 4.91 | 0.44 / 0.83 |
| bump_p6_R1.5_e0.8_grid | 22 | 0.65 / 0.76 / 0.66 | 8.0 | 0.54 | 4.83 | 0.45 / 0.57 |
| bump_p3_R1.5_e0.8_grid | 66 | 0.68 / 0.77 / 0.64 | 23.0 | 0.23 | 5.95 | 0.30 / 0.88 |
| bump_p8_R1.5_e0.8_grid | 16 | 0.74 / 1.01 / 0.79 | 6.8 | 0.65 | 5.27 | 0.65 / 0.74 |
| bump_p4_R2.5_e0.8_grid | 28 | 0.74 / 0.97 / 0.50 | 12.0 | 0.42 | 5.08 | 0.57 / 0.88 |
| bump_p4_R1.5_e0.8_staggered | 44 | 0.80 / 1.06 / 0.99 | 17.4 | 0.28 | 6.00 | 0.39 / 0.73 |
| W | 26 | 0.81 / 1.09 / 1.11 | 8.9 | 0.27 | 5.91 | 0.58 / 0.70 |
| bump_p4_R1_e0.8_grid | 46 | 0.88 / 1.23 / 0.79 | 17.5 | 0.28 | 5.58 | 0.44 / 0.86 |
| bump_p2_R1.5_e0.8_grid | 172 | 0.89 / 1.26 / 0.90 | 55.4 | 0.13 | 6.77 | 0.39 / 0.50 |
| bump_p4_R1.5_e0.8_grid | 46 | 0.94 / 1.38 / 0.89 | 17.5 | 0.28 | 5.97 | 0.47 / 0.87 |
| bump_p4_R1.5_e1.2_grid | 46 | 0.95 / 1.41 / 0.90 | 17.4 | 0.28 | 5.97 | 0.47 / 0.87 |
| bump_p4_R1.5_e0.4_grid | 46 | 0.97 / 1.37 / 0.95 | 18.4 | 0.28 | 6.48 | 0.53 / 0.94 |
| F+mccd | 1 | 2.07 / 2.16 / 2.24 | 4.0 | 0.29 | 6.63 | 1.97 / 1.97 |
| flat | 1 | 2.08 / 2.09 / 2.08 | 2.0 | 0.26 | 7.13 | 2.04 / 2.04 |
| F | 1 | 2.12 / 2.16 / 2.14 | 1.0 | 0.29 | 6.63 | 2.48 / 2.48 |
| C+mccd | 1 | 2.18 / 2.45 / 1.51 | 4.0 | 1.28 | 4.17 | 2.02 / 2.05 |
| C | 1 | 2.79 / 2.79 / 2.79 | 1.0 | 1.28 | 4.17 | 2.28 / 2.28 |

**Candidates for Experiment B** (no more than three, complementary):

| Candidate | Deficiency addressed | Parameter changed | Why the analysis predicts it | Remaining limitation | B must verify |
|---|---|---|---|---|---|
| staggered bumps, pitch 6 (21 spheres) | current bump's feature count (46) and its position sensitivity (worst 1.38 mm) | pitch 4 -> 6, staggered rows | fewer, offset support points keep the CoP error low at every phase (0.51 / 0.62 mm) with most of the utility (4.9 mm) | lambda is not a predictor; analysis assumes equal per-sphere stiffness | generated contacts, calibrated wrench, lodging and impact |
| bumps on a curved base, pitch 6 (22 shapes, 4 active) | positional robustness | flat base -> C-like curved base (apexes on a 3.2 mm half-ellipse) | contact migration on the curve plus load sharing between features: lowest error and spread (0.46 / 0.52 mm) | utility drops: the support travels 3.2 mm instead of ~5–6 mm (less rotational support, as C) | whether the trade is acceptable for the walk task; rim and squeeze reliability |
| bump grid, pitch 8 (16 spheres) | the fewest collision shapes | pitch 4 -> 8 | still 0.74 / 1.01 mm with a third of the shapes | coarser coverage for small objects (cube 0.65 mm) | small-object and edge behaviour |

Observed relationships: pitch alone does not order the error (p2 0.89, p3 0.68, p4 0.94, p6 0.65, p8 0.74 mm: commensurability of the indenter with the feature grid matters, pitch 4 puts the 16 mm block's edges on bump rows); lambda does not collapse the data; relief 0.4–1.2 mm has no effect; larger radius helps slightly (R 2.5: 0.74 mm); among structured pads the error rises with the support travel they allow (figure, right panel).
