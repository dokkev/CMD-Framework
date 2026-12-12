# SiT Study 2 — Experiment F: nonlinear FEA reference (experimental record)

2026-12-11 (night). The FEA is a numerical reference under stated assumptions (material, friction, boundary
conditions), not physical ground truth; nothing here is tuned to MuJoCo or hydroelastic.

## Solver choice

No general FEA package is installed in the `sim` env (no FEniCS, scikit-fem, gmsh). Drake 1.58's FEM (Neo-Hookean
available, deformable-rigid contact under SAP) is dynamic: one coarse flat-pad press with a 16 mm block took > 9 min
for 400 time steps without a verified static state, too slow for tilt sweeps. A static solver was written instead
(`sim/study2/fea_core.py`, ~300 lines, numpy/scipy):

- **Solid**: the SSoT heightfield (`core.contact_surface.face_height`): mounting face z = -4 mm, top = the intended
  face of C, F, flat, W (continuous wave), S6 (spherical caps on the base); structured grid, spacing h under and around
  the object (+-11 x +-9.5 mm for the block), 2 mm outside; nz layers graded toward the top; Kuhn six-tetrahedron split
  (conforming); C's and F's faces reach the mounting plane at the width edges and keep a 0.2 mm rim there (1% of the
  face area). Not the collision decomposition: W and S6 are one connected solid each.
- **Material**: compressible Neo-Hookean (Bonet & Wood), W = mu/2 (I1 - 3) - mu ln J + lambda/2 (ln J)^2,
  mu = E / 2(1 + nu), lambda = E nu / (1 + nu)(1 - 2 nu); linear tetrahedra. E0 = 0.294 MPa (the LUMO-like silicone
  assumed in `sim/drake/two_pad_fem.py`: an engineering assumption, not a measurement), nu = 0.45 nominal
  (G = 0.101 MPa, K = 0.98 MPa).
- **Boundary**: mounting face bonded (nodes fixed). Object rigid (signed distance of box / sphere / cylinder), fixed
  orientation, x, y held, translating in z under a constant downward force F (an unknown of the same Newton system:
  Pi = W_el + W_pen - F delta). Frictionless penalty contact on the top-face nodes, traction = kappa x penetration,
  kappa = 100 E / mm.
- **Solve**: Newton with an energy line search and a step limit (0.1 mm for the object, 0.3 mm per node); linear
  systems by preconditioned CG with a reused sparse LU factor (refactored when CG fails). Load ramped in 4 steps;
  a tilt sweep warm-starts from the previous angle (frictionless elastic equilibrium is path-independent).
- **Measurands**: as S2-36 — nodal contact forces on the object, total force and moment about o = (0, 0, 0),
  vertical-force-weighted CoP, line of action at z = 0, indentation = low_z - z_centre, contact area (tributary area
  of nodes in contact).

## F0 — verification

**Material** (`fea_verify.py`, `study2_fea/f0_verify.json`): energy gradient and Hessian against central finite
differences on a distorted mesh: relative errors 1.5e-10 and 4.1e-11. Uniaxial stress at a material point: small-strain
E = 293,972 Pa (assumed 294,000), nu = 0.44997 (0.45); at nu = 0.49: 293,971 Pa, 0.48996. Secant modulus at -5 / -20 /
+20 % strain: 0.309 / 0.367 / 0.250 MPa (the Neo-Hookean stiffening in compression). Whole solver: a nu = 0 block
(10 x 10 x 10 mm) compressed 1 % by a frictionless plate: 0.0996 mm (small strain 0.1).

**Contact** (sphere R 10 mm on a bonded block, F = 0.2 N, Hertz half-space indentation 0.255 mm, contact radius
1.60 mm; `f0_verify.json`, `f0_hertz_diagnostics.json`):

| Variant | Indentation / Hertz | Contact radius / Hertz |
|---|---|---|
| 30 x 30 x 15 mm, h 0.5, nu 0.45 | 0.895 | 1.045 |
| same, h 0.3 | 0.897 | 0.983 |
| same, h 0.3, kappa x10 (max penetration 1.35 -> 0.14 um) | 0.894 | 0.966 |
| nz 24 instead of 12 | 0.907 | 1.045 |
| fine region +-6 mm, coarse 1 mm | 0.905 | 1.045 |
| F = 0.05 N (a/R = 0.10) | 0.909 | 1.011 |
| nu = 0.3 | 0.903 | 1.029 |
| nu = 0.49 | 0.809 | 0.861 |
| 50 x 50 x 25 mm | 0.907 | 0.952 |
| 100 x 100 x 60 mm, coarse 4 mm, nz 20 | 0.921 | 1.015 |

Reading: the contact radius agrees with Hertz within 1.5–5 %; the indentation is 8–10 % smaller (stiffer) and does not
change with mesh refinement, load, penalty stiffness or nu in 0.3–0.45, and grows slowly toward Hertz with the domain
size (a bonded base at depth H removes the half-space's displacement below it: on-axis Boussinesq estimate 8.6 % at
H = 15 mm, 2.2 % at 60 mm). The remaining ~6 % at the largest domain is unexplained (candidate: the coarse far-field
elements). nu = 0.49 locks (a further 10 % stiffer and a smaller contact radius): nu = 0.45 stays nominal and 0.49 is
not used without a mixed formulation. Consequence: FEA normal compliance carries a ~10 % uncertainty; the
representation differences compared against it are larger (Experiment E: indentation differences of 2–5x).

**Mesh convergence** (block 16 mm, 5 N, tilts 0, +-1, +-4 deg about x and y; h = 1.0 / 0.5 / 0.35 mm with nz 4 / 6 / 8;
`study2_fea/f0_convergence.json`; h = 0.35 for F (x) and for W and S6 (x; 0, 1, 4 deg)):

| Pad | Axis | Tilt [deg] | Indentation h 1 / 0.5 / 0.35 [mm] | Moment [N mm] | CoP [mm] | Contact area [mm2] |
|---|---|---|---|---|---|---|
| F | x | -1 | 0.263 / 0.259 / 0.258 | 11.59 / 12.59 / 12.21 | 2.316 / 2.515 / 2.439 | 211 / 218 / 220 |
| F | x | -4 | 0.537 / 0.522 / 0.540 | 24.38 / 25.49 / 25.41 | 4.865 / 5.077 / 5.102 | 124 / 110 / 120 |
| F | x | 0 | 0.126 / 0.122 / 0.120 | -0.32 / -0.26 / -0.42 | -0.064 / -0.052 / -0.084 | 211 / 226 / 232 |
| F | x | 1 | 0.261 / 0.257 / 0.257 | -12.37 / -13.19 / -12.85 | -2.471 / -2.635 / -2.568 | 211 / 218 / 221 |
| F | x | 4 | 0.524 / 0.510 / 0.521 | -25.10 / -26.17 / -25.75 | -5.005 / -5.211 / -5.131 | 124 / 102 / 111 |
| F | y | -1 | 0.262 / 0.258 / – | 13.59 / 14.71 / – | -2.714 / -2.939 / – | 211 / 217 / – |
| F | y | -4 | 0.512 / 0.531 / – | 26.85 / 26.16 / – | -5.346 / -5.238 / – | 100 / 110 / – |
| F | y | 0 | 0.126 / 0.122 / – | 0.04 / 0.03 / – | -0.007 / -0.006 / – | 211 / 226 / – |
| F | y | 1 | 0.263 / 0.259 / – | -13.36 / -14.55 / – | 2.668 / 2.908 / – | 211 / 217 / – |
| F | y | 4 | 0.518 / 0.535 / – | -26.18 / -25.97 / – | 5.213 / 5.196 / – | 101 / 110 / – |
| W | x | -1 | 0.712 / 0.740 / – | 2.98 / 4.92 / – | 0.600 / 0.987 / – | 64 / 56 / – |
| W | x | -4 | 1.046 / 1.041 / – | 18.47 / 20.65 / – | 3.677 / 4.119 / – | 73 / 72 / – |
| W | x | 0 | 0.541 / 0.595 / 0.604 | -0.11 / -0.14 / -0.37 | -0.022 / -0.027 / -0.075 | 58 / 53 / 58 |
| W | x | 1 | 0.673 / 0.726 / 0.745 | -7.79 / -6.35 / -5.43 | -1.548 / -1.259 / -1.082 | 62 / 55 / 60 |
| W | x | 4 | 1.040 / 1.037 / 1.049 | -18.84 / -20.95 / -21.02 | -3.752 / -4.174 / -4.216 | 68 / 68 / 72 |
| W | y | -1 | 0.684 / 0.729 / – | 5.79 / 4.72 / – | -1.147 / -0.933 / – | 60 / 57 / – |
| W | y | -4 | 0.972 / 1.017 / – | 21.59 / 20.79 / – | -4.267 / -4.194 / – | 59 / 66 / – |
| W | y | 0 | 0.541 / 0.595 / – | -1.14 / -0.88 / – | 0.228 / 0.175 / – | 58 / 53 / – |
| W | y | 1 | 0.672 / 0.725 / – | -7.23 / -6.30 / – | 1.436 / 1.250 / – | 59 / 56 / – |
| W | y | 4 | 0.979 / 1.016 / – | -21.26 / -20.98 / – | 4.202 / 4.232 / – | 61 / 68 / – |
| bump_s6 | x | -1 | 0.869 / 0.889 / – | 7.30 / 7.10 / – | 1.447 / 1.407 / – | 57 / 79 / – |
| bump_s6 | x | -4 | 1.133 / 1.136 / – | 22.74 / 23.26 / – | 4.549 / 4.641 / – | 76 / 76 / – |
| bump_s6 | x | 0 | 0.743 / 0.784 / 0.784 | -0.30 / -0.17 / -0.04 | -0.060 / -0.035 / -0.009 | 53 / 88 / 79 |
| bump_s6 | x | 1 | 0.867 / 0.889 / 0.892 | -7.69 / -7.27 / -6.74 | -1.524 / -1.441 / -1.345 | 57 / 79 / 85 |
| bump_s6 | x | 4 | 1.120 / 1.131 / 1.143 | -23.84 / -23.64 / -23.02 | -4.762 / -4.714 / -4.619 | 78 / 74 / 77 |
| bump_s6 | y | -1 | 0.862 / 0.883 / – | 6.70 / 6.86 / – | -1.326 / -1.358 / – | 64 / 73 / – |
| bump_s6 | y | -4 | 1.089 / 1.121 / – | 22.20 / 21.11 / – | -4.381 / -4.267 / – | 61 / 71 / – |
| bump_s6 | y | 0 | 0.743 / 0.784 / – | 0.24 / 0.15 / – | -0.048 / -0.029 / – | 53 / 88 / – |
| bump_s6 | y | 1 | 0.862 / 0.883 / – | -6.12 / -6.68 / – | 1.209 / 1.322 / – | 68 / 74 / – |
| bump_s6 | y | 4 | 1.094 / 1.124 / – | -21.58 / -20.86 / – | 4.256 / 4.216 / – | 67 / 71 / – |

Against the proposed targets (normal 2 %, moment 5 %, CoP 0.1 mm between the last two meshes): F passes (CoP <= 0.08 mm,
moment <= 3 %); S6 passes indentation and CoP (0.10 mm) but its moment at 1 deg moves 7 %; W misses at 1 deg (CoP 0.18 mm,
moment 15 %) and passes at 4 deg (0.04 mm). Contact area is not converged (S6: 53 / 88 / 79 mm2) and is not used. The
h = 0.5 reference is used throughout; its uncertainty (0.1-0.2 mm CoP at small tilts on W and S6) is below the
representation differences compared (1-4 mm) but not below differences of a few tenths of a millimetre.

## F5 (preliminary: F and S6) — calibration to the FEA, and the reliability of the calibrated setting

`sim/study2/expF5_calibrate.py` (sphere R10 at 5 N, bisection on log tau, frozen), `study2_fea/f5_calibration.json`;
reliability battery as E5 at the calibrated tau (`study2_expF5_reliability_calfea.json`). Held-out normal points are
those FEA conditions already solved (so far the sphere at 2 and 20 N).

| Config | tau calibrated to FEA [ms] | FEA sphere 5 N depth [mm] | held-out normal RMS vs FEA [mm] (n) | Tilted rim | 5 N step final depth ball / cube [mm] | Squeeze spin [rad/s] / penetration [mm] |
|---|---|---|---|---|---|---|
| F|mccd1 | 23.9 | 1.01 | 1.34 (2) | 5 N fell_through | 1.01 / 1 | 4.5 / 0.95 |
| bump_s6|mccd0 | 45.3 | 1.60 | 0.65 (1) | 5 N fell_through | 17.04 / 61800 | 2.8 / 1.93 |
| F|mccd0 | 23.9 | 1.01 | 1.34 (2) | 5 N fell_through | 1.01 / 1 | 86.7 / 9.54 |
| bump_s6|mccd1 | 45.3 | 1.60 | 0.65 (1) | 5 N fell_through | 17.04 / 61800 | 2.7 / 1.93 |
| bump_s6_mesh16|mccd0 | 45.1 | 1.60 | 0.64 (1) | 5 N fell_through | 16.87 / 61800 | 3.2 / 2.03 |
| bump_s6_mesh16|mccd1 | 45.1 | 1.60 | 0.64 (1) | 5 N fell_through | 16.87 / 61800 | 6.9 / 1.88 |

The FEA-calibrated stiffness is far softer than the training model's (tau 24–45 ms vs 12 ms). Every configuration
calibrated to the FEA lets the tilted rim through; at 45 ms (S6) a 5 N step pushes the ball 17 mm and the cube through
the pad entirely. The static fidelity of this regime (tilt CoP against the FEA: S6 0.39 mm, F + multi-CCD 1.09 mm;
`study2_master_tilt.json`, regime cal_fea) is therefore not an operating setting.

## F6 — one stiffness for both? (time-constant sweep, `sim/study2/expF6_tradeoff.py`, `study2_expF6_tradeoff.json`)

S2-36 block tilt against the FEA (E0; 44 conditions) and the E5 reliability battery at the same tau, MuJoCo 4.1.

| Config | tau [ms] | Ball depth 5 N [mm] | Tilt CoP RMS vs FEA [mm] (valid) | Tilted rim | 5 N step final ball / cube [mm] | Squeeze spin [rad/s] |
|---|---|---|---|---|---|---|
| bump_s6 mccd0 | 12 | 0.82 | 1.91 (44/44) | 5 N held, 20 N held | 0.88 / 0.45 | 1.6 |
| bump_s6 mccd0 | 14 | 0.88 | 1.59 (44/44) | 5 N fell_through | 0.92 / 0.51 | 1.8 |
| bump_s6 mccd0 | 17 | 0.96 | 1.19 (44/44) | 5 N fell_through | 1.00 / 0.58 | 1.9 |
| bump_s6 mccd0 | 21 | 1.06 | 0.84 (44/44) | 5 N fell_through | 1.11 / 0.69 | 2.2 |
| bump_s6 mccd0 | 27 | 1.18 | 0.59 (44/44) | 5 N fell_through | 8.94 / 9.15 | 2.4 |
| bump_s6 mccd0 | 35 | 1.32 | 0.46 (44/44) | 5 N fell_through | 12.28 / 10.01 | 3.0 |
| F mccd1 | 12 | 0.60 | 1.76 (44/44) | 5 N fell_through | 0.60 / 0.29 | 2.5 |
| F mccd1 | 14 | 0.67 | 1.54 (44/44) | 5 N fell_through | 0.67 / 0.36 | 2.7 |
| F mccd1 | 17 | 0.76 | 1.34 (44/44) | 5 N fell_through | 0.76 / 0.45 | 3.7 |
| F mccd1 | 21 | 0.88 | 1.29 (44/44) | 5 N fell_through | 0.88 / 0.54 | 3.4 |
| F mccd1 | 27 | 1.29 | 1.19 (44/44) | 5 N fell_through | 1.29 / 9.16 | 3.5 |
| F mccd1 | 35 | 2.16 | 1.02 (44/44) | 5 N fell_through | 2.16 / 9.27 | 5.5 |

The tilt error against the FEA falls monotonically as the contact softens (S6 1.91 -> 0.46 mm; F + multi-CCD 1.76 ->
1.02 mm); the tilted rim is held only by S6 and only at 12 ms (it falls through from 14 ms); a stepped object falls
through S6 from 27 ms. No tested stiffness gives S6 both the rim and an FEA tilt error below 1.9 mm.

## F3 — continuum effects of structured surfaces (`sim/study2/fea_f3.py`, `study2_fea/f3_structured.json`)

Block 16 mm, tilt about x. S6: a node belongs to a bump if it lies within the bump's base footprint (1.33 mm) of its
centre, else to the base; feature compression = mean apex sink of the loaded bumps minus the base-surface sink under
the block. W: crest / trough split at half the relief.

| Case | Tilt [deg] | Indentation [mm] | Base-surface sink [mm] | Feature compression [mm] | Base share of the load | Loaded features / under block | Untouched neighbour apex motion [mm] | Moment [N mm] |
|---|---|---|---|---|---|---|---|---|
| bump_s6|E1|F5 | 0 | 0.78 | 0.03 | 0.75 | 0.02 | 8/8 | 0.020 | -0.2 |
| bump_s6|E1|F5 | 1 | 0.89 | 0.03 | 0.71 | 0.07 | 8/8 | 0.020 | -7.3 |
| bump_s6|E1|F5 | 4 | 1.11 | 0.04 | 0.78 | 0.27 | 5/8 | 0.019 | -25.1 |
| bump_s6|E0.5|F5 | 0 | 0.89 | 0.10 | 0.78 | 0.36 | 8/8 | 0.021 | -0.0 |
| bump_s6|E0.5|F5 | 1 | 1.02 | 0.10 | 0.78 | 0.37 | 8/8 | 0.022 | -8.1 |
| bump_s6|E0.5|F5 | 4 | 1.30 | 0.10 | 0.90 | 0.46 | 5/8 | 0.036 | -21.5 |
| bump_s6|E2|F5 | 0 | 0.52 | 0.01 | 0.50 | 0.00 | 8/8 | 0.011 | -0.1 |
| bump_s6|E2|F5 | 1 | 0.65 | 0.01 | 0.50 | 0.00 | 8/8 | 0.011 | -6.9 |
| bump_s6|E2|F5 | 4 | 0.92 | 0.01 | 0.61 | 0.07 | 5/8 | 0.011 | -26.4 |
| bump_s6|E4|F5 | 0 | 0.33 | 0.01 | 0.32 | 0.00 | 8/8 | 0.005 | -0.1 |
| bump_s6|E4|F5 | 1 | 0.46 | 0.01 | 0.31 | 0.00 | 8/8 | 0.005 | -11.3 |
| bump_s6|E4|F5 | 4 | 0.71 | 0.01 | 0.58 | 0.00 | 3/8 | 0.005 | -27.9 |
| bump_s6|E1|F2 | 0 | 0.45 | 0.01 | 0.43 | 0.00 | 8/8 | 0.009 | -0.0 |
| bump_s6|E1|F2 | 1 | 0.58 | 0.01 | 0.43 | 0.00 | 8/8 | 0.009 | -3.2 |
| bump_s6|E1|F2 | 4 | 0.86 | 0.01 | 0.55 | 0.02 | 5/8 | 0.009 | -10.5 |
| W|E1|F5 | 0 | 0.59 | – | – | trough 0.01 | – | – | -0.1 |
| W|E1|F5 | 1 | 0.73 | – | – | trough 0.03 | – | – | -6.3 |
| W|E1|F5 | 4 | 1.00 | – | – | trough 0.22 | – | – | -23.7 |
| W|E4|F5 | 0 | 0.27 | – | – | trough 0.00 | – | – | -0.1 |
| W|E4|F5 | 1 | 0.40 | – | – | trough 0.00 | – | – | -12.2 |
| W|E4|F5 | 4 | 0.63 | – | – | trough 0.00 | – | – | -29.7 |

Readings. (1) Deformation is local: an untouched neighbour's apex moves 0.002-0.036 mm while loaded bumps compress
0.3-0.9 mm (coupling ~1-3 %), so the independent-feature (Winkler-like) assumption of Study 0 / Experiment A holds.
(2) The indentation is almost all feature compression (base sink <= 0.1 mm). (3) At E0 and 5 N the bumps compress by
nearly their relief (0.75 of 0.8 mm): the base starts carrying load when tilted (27 % at 4 deg); at 0.5 E0 it carries
36-46 % at every tilt (the bumps are effectively gone); at 2 E0 <= 7 %, at 4 E0 none. (4) S6 keeps its rotational
support: the 4 deg moment (21-28 N mm) is F's (26 N mm). (5) Stiffer material concentrates the support on fewer
bumps at large tilt (4 E0: 3 of 8 loaded at 4 deg).

## F4 — material sensitivity (E = 0.5, 1, 2, 4 E0 = 0.145, 0.29, 0.58, 1.16 MPa; E0 unchanged as nominal)

`f4_material_E*.json` (sphere R10 at 2 / 5 / 20 N; block at 5 N, tilts 0, +-1, +-4 about x and y). Nominal point
contact (training model, unchanged) against each material's FEA on the 10 block conditions:

```
E/E0 | pad | sphere5N depth | block CoP @1deg x | @4deg x | nominal point (P) vs FEA CoP RMS (n)
0.5 | C | 1.51 | -0.39 | -1.50 | 2.60 (10)
0.5 | F | 1.42 | -1.48 | -4.28 | 2.77 (10)
0.5 | W | 1.90 | - | - | -
0.5 | bump_s6 | 1.97 | -1.61 | -4.04 | 1.52 (10)
1.0 | C | 1.09 | -0.38 | -1.52 | 2.10 (10)
1.0 | F | 1.01 | -2.64 | -5.21 | 1.78 (10)
1.0 | W | 1.53 | -1.26 | -4.17 | 2.05 (10)
1.0 | bump_s6 | 1.60 | -1.44 | -4.71 | 1.35 (10)
2.0 | C | 0.77 | -0.40 | -1.54 | 1.60 (10)
2.0 | F | 0.71 | -3.98 | -5.90 | 0.94 (10)
2.0 | W | 1.24 | -1.65 | -4.67 | 1.66 (10)
2.0 | bump_s6 | 1.31 | -1.37 | -5.16 | 1.32 (10)
4.0 | C | - | - | - | -
4.0 | F | 0.50 | -5.02 | -6.40 | 0.74 (10)
4.0 | W | - | - | - | -
4.0 | bump_s6 | 1.10 | - | - | -
```

Reading: the nominal point-contact ranking against the continuum depends on the material. For soft pads (0.5-1 E0)
S6 has the smallest error (1.35-1.52 mm) and F + multi-CCD a larger one (1.78-2.77); for stiffer pads (2-4 E0) the
stiff training contact matches the smooth F best (0.94 -> 0.74 mm) and S6 stays at 1.32. Under the R10 sphere at 5 N,
S6's bumps reach the base at every tested E up to 2 E0 (sphere depth 1.31-1.97 mm > relief 0.8 mm).
