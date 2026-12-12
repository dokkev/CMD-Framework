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
