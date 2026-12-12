# SiT overnight research summary (2026-12-11 night → 12-12)

Living briefing, updated after each meaningful result. Records: `experimental/study2_expE.md`, `study2_expF.md`,
`study2_expG.md` (hydroelastic tuning), and Studies 3–5 records as they start. Order (per the instructions): finish
Study 2 (E, F, G, master tables) → Study 3 (arrangement) → 4A (task reliability) → 4B (adversarial) → 5 (utility).

## A. Executive summary (so far)

1. **Against the continuum (FEA) reference, the ranking depends on the stiffness regime.** With the soft silicone
   assumed (E 0.29 MPa), S6 calibrated to the FEA's sphere indentation follows the FEA's block-tilt CoP within
   0.39 mm (2 N, both axes) — better than Drake hydroelastic at its earlier stiffness (1.17–1.53 mm) and F + multi-CCD
   (1.09 mm). At the training stiffness (12 ms) S6 is worse (2.36 mm): the real bumps compress, the stiff model's
   support saturates early. Reliability at the soft calibrated stiffness is being tested (the earlier soft regime
   failed the tilted rim). Preliminary: F2 at 5 N and C, flat, W still running.
2. **Collider type is a design variable on a fixed surface.** A flat pad as a box gets 4 force-bearing contacts and a
   stable squeeze for free; as one convex mesh it gets 1 contact and spins out of a squeeze (115 rad/s) unless
   multi-CCD is on. S6 as sphere primitives runs 2.3x faster than the same S6 as meshes, with identical mechanics.
3. **A finer mesh is not safer with multi-CCD.** S6's bumps as 32-segment meshes + multi-CCD get 3 contacts each,
   triple their stiffness and unload their neighbours (CoP error doubles). Sphere primitives are immune.
4. **S6 is not position-robust in the collision pipeline.** Its advantage holds where the object's edges fall between
   bump rows; with a row under the edge (cell centre), MuJoCo loads the half-covered row (CoP 5.2 vs 2.0 mm at 1 deg).
   W is more uniform over positions. Arrangement relative to object edges is a Study 3 design variable.
5. **Point contact cannot follow the continuum's load scaling.** One stiffness matches one load: F calibrated at 5 N
   errs by 1.3 mm at 2 and 20 N (linear contact law vs Hertz + Neo-Hookean stiffening). Under the soft silicone, S6's
   bumps bottom out at 5 N (sphere indentation 1.6 mm > relief 0.8 mm).

## B. Study status

| Study | Status |
|---|---|
| 2-E master comparison | E1, E3, E4, E5, E6 (coupon + full hand) done; Newton hydro dynamics for S6 running |
| 2-F FEA reference | own static Neo-Hookean solver (Drake FEM too slow); verified (material exact; Hertz radius within 5 %, indentation 8–10 % stiff); convergence h 1 / 0.5 done, 0.35 running; F1 sphere done for F, S6; F2 2 N done for F, S6; F5 calibration and reliability for F, S6 running |
| 2-G tuned hydroelastic | G1 (Newton, GPU) running in parallel by permission: F, C fit 1,024 worlds (~10 GB, 20–100 k world-steps/s); S6 and W run out of memory at 1,024 (one SDF per feature; SDF 128 exceeds 32-bit array size) -> rerun at 13 / 64 / 256; Newton soft fields (kh <= 1e8) creep without settling, so Newton kh cannot be calibrated to the FEA (blocker, documented); G2 (Drake calibrated to FEA) after the FEA |
| 3, 4A, 4B, 5 | not started |

## Researcher decisions received (2026-12-12 00:00)

- G1 may run on the idle GPU in parallel; FEA-based comparisons wait for the FEA.
- E0 = 0.29 MPa stays nominal; sensitivity at E = 0.145, 0.58, 1.16 MPa (0.5, 2, 4 E0) on representative indentation
  and tilt conditions; check deformation/base contact, fidelity, calibration generalization, reliability, rankings.
- Verify the FEA indentation discrepancy and separate total indentation from feature compression and base contact.

## C. Unexpected findings
See A.2 (mesh resolution × multi-CCD stacks contacts) and A.4 (bump relief vs material compliance).

## G. Computational status
GPU: E6 coupon cost (MuJoCo-Warp). CPU: E4 (4 workers), FEA convergence (2 threads), FEA F2 (2 threads).
