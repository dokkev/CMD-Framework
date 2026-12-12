# SiT Study 2 — promotion candidates for the canonical study2.md (for the researcher's decision)

2026-12-12. Each item: the reader-facing statement, its evidence (record and data), and its limits. Nothing here is
promoted yet; canonical `study2/study2.md` changes only after the researcher confirms.

## Verified (reproducible from stored data; assumptions stated)

1. **Collider type is a design variable on a fixed physical surface.** The same flat pad as a box gets four
   force-bearing contacts and a stable squeeze; as one convex mesh it gets one contact and a squeezed object spins out
   (115 rad/s) unless multi-CCD is on. S6 as sphere primitives equals S6 as 16-segment meshes mechanically and runs
   2.3x faster with 0.6x memory. Evidence: E1/E3/E5/E6 (`study2_expE.md`). Limits: MuJoCo / MuJoCo-Warp 4.1 coupon.
2. **Per-feature contact multiplicity is harmful.** 32-segment meshes with multi-CCD stack three contacts per bump and
   unload its neighbours (CoP error 0.75 -> 1.50 mm vs Drake). Evidence: E3. Limits: one surface.
3. **One contact stiffness does not give both continuum fidelity and dynamic reliability.** Against the FEA, the tilt
   error falls as the contact softens (S6 1.91 -> 0.46 mm, 12 -> 35 ms); the tilted rim is lost from 14 ms; stepped
   objects fall through from 27 ms; stiffer materials (2-4 E0) do not remove the conflict. Evidence: F5, F6
   (`study2_expF.md`); mechanism in Study 4B (edge expulsion). Limits: FEA material assumed (E0 0.29 MPa,
   frictionless); dt 1/240 s.
4. **Against the continuum at the training stiffness, S6 is not better than F + multi-CCD; the ranking depends on the
   material.** Nominal tilt CoP vs FEA (E0): F + multi-CCD 1.55 / 1.94, S6 2.04 / 1.79 mm; S6 best for 0.5-1 E0, F +
   multi-CCD for 2-4 E0. Evidence: master tables Panel B1, F4. Limits: FEA uncertainty 0.1-0.2 mm (W, S6, small tilts).
5. **Structured features act independently and keep rotational support; on soft pads they bottom out.** Neighbour
   coupling ~1-3 %; S6's 4 deg moment equals F's; at E0 and 5 N the bumps compress nearly their full relief and the
   base takes 27-46 % of the load on soft pads. Evidence: F3.
6. **Tuned GPU hydroelastic does not reach S6 point contact's fidelity-reliability-cost; calibrated hydroelastic is
   the most faithful model on the CPU.** Evidence: G0-G4, G2, G-R (`study2_expG.md`, `figures/study2/figG_fidelity_cost.png`).
   Limits: Newton 1.9 only; soft-field calibration blocked; workloads not identical (orders of magnitude only).
7. **A point contact cannot follow the continuum's load scaling; hydroelastic can.** FEA-calibrated point contact
   misses held-out loads by 1-3.6 mm at E0 (0.03-0.4 mm at 2-4 E0); calibrated hydroelastic by 0.05-0.07 mm. Evidence:
   F5, G2.

## Not for promotion (exploratory or corrected)

- "S6 is position-sensitive" (E4): corrected — the worst position overhung the pad; within feasible positions S6 is the
  most position-robust arrangement tested (Study 3).
- Rolling-resistance interpretation of the walk task (Study 5): suggestive, one seed, physical magnitude unknown.
- Hydroelastic rolling resistance as physical evidence: not (solver dissipation under SAP).
