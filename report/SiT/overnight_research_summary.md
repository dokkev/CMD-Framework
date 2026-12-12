# SiT overnight research summary (2026-12-11 night → 12-12)

Living briefing, updated after each meaningful result. Records: `experimental/study2_expE.md`, `study2_expF.md`,
`study2_expG.md` (hydroelastic tuning), and Studies 3–5 records as they start. Order (per the instructions): finish
Study 2 (E, F, G, master tables) → Study 3 (arrangement) → 4A (task reliability) → 4B (adversarial) → 5 (utility).

## A. Executive summary (Study 2 nearly closed, 02:40)

1. **No single contact stiffness gives both continuum fidelity and dynamic reliability.** Softening the point contact
   brings every pad closer to the FEA (S6 tilt CoP 1.91 -> 0.46 mm from 12 to 35 ms), but the tilted rim passes through
   the pad from 14 ms and stepped objects fall through from 27 ms. Stiffer materials (2-4 E0) make the FEA calibration
   generalize across loads (held-out normal 0.03-0.4 mm vs 1-3.6 at E0) but still need soft contacts for S6 (23-35 ms)
   and still lose the rim. The rim pass-through is unexplained (not collider thickness) -> handed to Study 4B (U1).
2. **At the operating (training) stiffness, S6 is not better than the smooth pads against the continuum.** Nominal
   tilt CoP vs FEA (E0): F + multi-CCD 1.55/1.94, S6 2.04/1.79, W 2.69/1.78, C single 0.21/5.37 mm (x/y tilts). The
   ranking flips with material: S6 smallest for soft pads (0.5-1 E0), F + multi-CCD for 2-4 E0 (0.74-0.94 mm). S6
   keeps its rotational support (4 deg moment = F's) and its bumps deform independently (~1-3 % coupling).
3. **Tuned hydroelastic cannot be both cheap and good here; calibrated hydroelastic is the most faithful model.**
   Drake hydroelastic calibrated to the FEA: tilt 0.2-0.8 mm, held-out normal 0.05-0.07 mm (point contact: 1-3.6).
   Newton's GPU hydroelastic: soft fields do not settle (calibration blocked); contact reduction, not SDF resolution
   (16-128), sets its error (C/F 2.1-3.4 mm); without reduction 1.25 mm at ~400x S6 point's cost; smaller buffers
   silently corrupt contacts; S6/W run out of memory at 64-1,024 worlds and their error changes with batch size.
4. **Collider type is a design variable on a fixed physical surface.** Box vs one mesh for the same flat pad: 4 vs 1
   contacts, stable vs spinning squeeze; S6 spheres vs meshes: same mechanics, 2.3x faster, 0.6x memory; 32-segment
   meshes + multi-CCD stack 3 contacts per bump and unload neighbours (error doubles).
5. **Arrangement matters relative to object edges (to Study 3).** S6's worst position puts a bump row under the
   object's edge; part of that sensitivity is physical (FEA CoP 2.2 vs 1.4 mm at 1 deg) and the point contact
   exaggerates it (5.2 mm).

## B. Study status

| Study | Status |
|---|---|
| 2-E master comparison | done (E1-E6, coupon and full hand) |
| 2-F FEA reference | F0 verified (F converged; S6 near target; W not at 1 deg), F1/F2/F3/F5/F6 done; F4 material E = 0.5/2/4 mostly done (E4 C, W running); S6 positions FEA done |
| 2-G tuned hydroelastic | G0 (Newton calibration blocked), G1, G2 (Drake FEA-calibrated), stages 1-4 done; G-R (Drake re-calibration per resolution) queued after the FEA |
| 3, 4A, 4B, 5 | not started |

## Researcher decisions received (2026-12-12 00:00)

- G1 may run on the idle GPU in parallel; FEA-based comparisons wait for the FEA.
- E0 = 0.29 MPa stays nominal; sensitivity at E = 0.145, 0.58, 1.16 MPa (0.5, 2, 4 E0) on representative indentation
  and tilt conditions; check deformation/base contact, fidelity, calibration generalization, reliability, rankings.
- Verify the FEA indentation discrepancy and separate total indentation from feature compression and base contact.

## C. Unexpected findings
See A.2 (mesh resolution × multi-CCD stacks contacts) and A.4 (bump relief vs material compliance).

## D. Best figures and tables

- `report/SiT/study2/master_comparison_tables.md` (generated; Panels A-D and the manuscript summary)
- `report/SiT/figures/study2/figG_fidelity_cost.png` (fidelity vs throughput and memory)
- Records: `experimental/study2_expE.md`, `study2_expF.md`, `study2_expG.md`

## G. Computational status

CPU: last FEA material runs (E4 C, W); then G-R. GPU: idle since 02:20 (Study 2 GPU work done); Study 4A training
waits for the researcher's go or for Study 2 to close.
