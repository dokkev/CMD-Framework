# SiT Study 3 — spatial arrangement of contact features (experimental record)

Started 2026-12-11 (night), after Study 2 E/F/G. Question: can the spatial distribution of physical contact features
improve representation fidelity and robustness without increasing computational cost?

## What Study 2 already says about arrangement (inputs, not results of this study)

- S6's centre-position advantage does not hold over positions (E4): with a bump row under the object's edge, MuJoCo
  loads the half-covered row (CoP 5.2 vs Drake 2.0 mm at 1 deg). Edge-row coincidence is a candidate mechanism.
- Against the FEA, S6 at the training stiffness is worse than at the FEA-calibrated one, and the calibrated
  stiffness is unreliable (F5): arrangement results must be read at the training stiffness first.
- Under the assumed soft silicone, S6's bumps bottom out at 5 N (R10 sphere 1.6 mm > relief 0.8 mm).

## Hypotheses (stated before the runs)

- H3.1 More features do not monotonically improve representation (Experiment A: pitch alone did not order the error).
- H3.2 Arrangement relative to the object's edges matters more than count: arrangements in which no full row is
  parallel to a straight object edge (rotated lattice, jitter, quasi-uniform) reduce the worst-position error.
- H3.3 A suitable arrangement keeps the error with the same 20 features (no cost increase).
- H3.4 Arrangements tuned to one object generalize poorly to another footprint (block 16 vs cube 10).

## Candidates (`core/contact_surface/arrangements.py`, catalog `s3_*`; 20 bumps, R 1.5, relief 0.8, flat base)

grid (7 x 3 less the centre), staggered (= S6), rotated (square lattice at 20 deg), jitter (grid +-1.5 mm, seed 0),
halton (quasi-uniform), edge (boundary-weighted). All pass the SSoT envelope and face tests.

## Evaluation ladder

1. MuJoCo (training stiffness) vs Drake hydroelastic of the same arrangement, at the E4 positions, block and cube.
2. FEA for the most informative candidates only.
3. Full hand only if an arrangement changes a conclusion.

## Results 1 — arrangement x position (MuJoCo, training stiffness, against Drake of the same arrangement)

`sim/study2/tilt_measurands.py` at (0, 0), (0, 2), (11, 1.5) with the 16 mm block (2 and 5 N, both axes, +-0.25..4
deg); S6 from Study 2 E4 (5 positions); analysis `sim/study2/expS3_analysis.py` -> `data/study3/summary.json`.
Descriptors: bumps under the block, edge-coincident bumps (centre within 0.75 mm of a block edge line), largest
unsupported gap under the block.

| Arrangement | Position | CoP RMS vs Drake [mm] (valid) | Bumps under block | Edge-coincident bumps | Largest unsupported gap [mm] |
|---|---|---|---|---|---|
| bump_s6 | (0,0) | 0.78 (44/44) | 8 | 0 | 3.6 |
| bump_s6 | (0,2) | 1.57 (44/44) | 8 | 3 | 4.6 |
| bump_s6 | (1.5,1) | 1.09 (44/44) | 9 | 3 | 4.2 |
| bump_s6 | (11,1.5) | 1.22 (44/44) | 9 | 4 | 4.6 |
| bump_s6 | (3,0) | 0.68 (44/44) | 7 | 0 | 3.6 |
| s3_edge | (0,0) | 1.33 (44/44) | 8 | 2 | 4.5 |
| s3_edge | (0,2) | 0.68 (44/44) | 7 | 0 | 4.8 |
| s3_edge | (11,1.5) | 1.06 (44/44) | 7 | 2 | 5.2 |
| s3_grid | (0,0) | 0.79 (44/44) | 8 | 0 | 6.0 |
| s3_grid | (0,2) | 1.56 (44/44) | 8 | 3 | 6.0 |
| s3_grid | (11,1.5) | 1.00 (44/44) | 9 | 3 | 4.6 |
| s3_halton | (0,0) | 1.06 (44/44) | 7 | 2 | 4.7 |
| s3_halton | (0,2) | 0.97 (44/44) | 6 | 1 | 5.9 |
| s3_halton | (11,1.5) | 0.88 (44/44) | 7 | 1 | 5.6 |
| s3_jitter | (0,0) | 0.79 (44/44) | 9 | 0 | 4.4 |
| s3_jitter | (0,2) | 0.79 (44/44) | 9 | 1 | 4.9 |
| s3_jitter | (11,1.5) | 0.98 (44/44) | 8 | 1 | 4.6 |
| s3_rotated | (0,0) | 1.05 (44/44) | 8 | 2 | 4.9 |
| s3_rotated | (0,2) | 1.16 (44/44) | 7 | 3 | 6.2 |
| s3_rotated | (11,1.5) | 1.19 (44/44) | 8 | 3 | 5.8 |

Across all 20 arrangement-position cases the CoP error follows the number of edge-coincident bumps (Pearson r = 0.81),
not the number of bumps under the block (r = 0.12) or the largest gap (r = 0.29). Mean / worst over the three common
positions: jitter 0.85 / 0.98, Halton 0.97 / 1.06, edge-weighted 1.03 / 1.33, grid 1.12 / 1.56, rotated 1.13 / 1.19,
S6 1.19 / 1.57 mm.

## Results 2 — reliability per arrangement (training stiffness; `sim/study2/expS3_reliability.py`)

| Arrangement | Tilted rim 5 / 20 N (sink mm) | 5 N step final ball / cube [mm] | Squeeze spin [rad/s] / penetration [mm] |
|---|---|---|---|
| bump_s6 (staggered; Study 2 C1) | held 2.04 / held 2.38 | 0.88 / 0.45 | 1.6 / 0.69 |
| s3_grid | held 2.04 / held 2.38 | 1.40 / 1.28 | 6.2 / 0.55 |
| s3_rotated | held 2.11 / held 2.45 | 0.96 / 3.51 | 1.7 / 0.66 |
| s3_jitter | held 2.22 / held 2.54 | 0.62 / 1.59 | 2.4 / 0.63 |
| s3_edge | held 2.10 / fell_through | 0.87 / 0.45 | 1.5 / 0.69 |
| s3_halton | held 1.73 / held 2.08 | 0.88 / 0.25 | 1.5 / 0.66 |

The arrangement that was designed against edge coincidence (rotated lattice) lodges a stepped cube (3.5 mm); the
boundary-weighted one loses the rim at 20 N; Halton is the most reliable of the set (rim sink 1.73 mm, cube 0.25 mm).

## Results 3 — screening by edge coincidence over random positions (design/scripts/stay_in_touch/study3_edge_screen.py)

Over 300 uniformly random object positions (block 16 mm, cube 10 mm), the mean number of edge-coincident bumps is
nearly the same for every arrangement at the same density (block: 1.8-2.9; cube 1.5-1.8): it is set by feature density
times the area of the band along the edges, not by the arrangement. Irregular arrangements change which positions are
bad, not how many: the jitter that was best at the three tested positions has a worse 95th percentile (5) than S6 (4).
No jittered arrangement (seeds 0-199, amplitude 1.5 and 2 mm) kept the largest gap <= 5.2 mm with spacing >= 4 mm.
Implication: the three-position ranking may be position luck; a random-position comparison is running.

## Results 4 — random feasible positions (correction to Results 1 and to Study 2 E4)

Eight positions drawn uniformly where the 16 mm block stays on the pad (x in +-12, y in +-1.5 mm; seed 7), 5 N, tilts
0, +-0.25, +-1, +-4 deg about both axes, MuJoCo (12 ms) vs Drake of the same arrangement (`data/study3/random/`):

| Arrangement | Mean CoP RMS [mm] | Worst [mm] |
|---|---|---|
| S6 (staggered) | 0.78 | 1.05 |
| Halton | 0.85 | 1.10 |
| jitter | 0.95 | 1.38 |

Correction: the 19 mm pad lets the 16 mm block move only +-1.5 mm across the width. The "cell centre" (0, 2) of Study 2
E4 and of Results 1 overhangs the pad by 0.5 mm and is the position that put S6's y = -6 row under the block's edge.
Within the feasible range S6's rows (y = 0, +-6) stay 2-3.5 mm inside the block's edges (y0 +- 8) and the staggered
columns avoid the x edges, so S6 is the most position-robust of the three for this block. The design rule that
survives: the error follows edge-coincident features (r = 0.81), so an arrangement should keep feature rows away from
the edges of the objects at the positions they can actually take — a task-dependent choice (object sizes and pad
width), not a universal arrangement. Open: the 10 mm cube, whose feasible range (y in +-4.5 mm) does reach S6's rows.

## Results 5 — 10 mm cube at random feasible positions (`data/study3/random_cube/`)

Eight positions (x in +-14, y in +-4.5 mm; seed 11), 5 N, tilts 0, +-0.25, +-1, +-4 deg, both axes; MuJoCo (12 ms) vs
Drake of the same arrangement; in brackets the edge-coincident bumps (centre within 0.75 mm of a cube edge line):

| Arrangement | Mean CoP RMS [mm] | Worst [mm] |
|---|---|---|
| S6 (staggered) | 0.63 | 0.82 |
| Halton | 0.72 | 0.88 |
| jitter | 0.72 | 1.04 |
| grid (centre bump removed) | 0.91 | 2.16 |

For the cube the error barely follows edge coincidence (r = 0.28); the worst case is the grid's missing centre bump
under the cube at (0, 1.1), where the cube rests on bumps near its own edges. The descriptor that governs the error
changes with the object's size: edge coincidence for the 16 mm block, a support gap under the 10 mm cube.

## Study 3 conclusions so far (exploratory)

- Supported: feature count alone does not set the error (H3.1); with the same 20 bumps, arrangement changes the error
  (H3.3) through where features sit relative to the object's edges and footprint (H3.2, refined).
- Contradicted: irregular arrangements (jitter, Halton, rotated lattice) did not beat the staggered S6 at feasible
  positions of either object; their apparent advantage at three hand-picked positions came from a position that
  overhung the pad. At fixed density, the expected edge coincidence over random positions is the same for every
  arrangement; irregularity only moves the bad positions.
- Supported (H3.4): what matters depends on the objects and their feasible positions (block: edge rows; cube:
  support gaps) — arrangement is a task-dependent design choice.
- Reliability couples to arrangement: the rotated lattice lodges a stepped cube (3.5 mm), the boundary-weighted one
  loses the rim at 20 N, the grid's missing centre spins a squeezed object (6.2 rad/s).
- Not done: FEA of arrangements, full-hand use of any new arrangement (no arrangement changed a conclusion).
