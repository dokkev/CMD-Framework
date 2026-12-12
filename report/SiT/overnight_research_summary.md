# SiT overnight research summary (2026-12-11 night → 12-12)

Living briefing, updated after each meaningful result. Records: `experimental/study2_expE.md`, `study2_expF.md`,
`study2_expG.md` (hydroelastic tuning), and Studies 3–5 records as they start. Order (per the instructions): finish
Study 2 (E, F, G, master tables) → Study 3 (arrangement) → 4A (task reliability) → 4B (adversarial) → 5 (utility).

## A. Executive summary (03:05)

1. **No single contact stiffness gives both continuum fidelity and dynamic reliability (Study 2).** Softening the
   point contact brings every pad closer to the FEA (S6 tilt CoP 1.91 -> 0.46 mm, 12 -> 35 ms), but the tilted rim is
   lost from 14 ms. Study 4B diagnosed that failure: it is an *edge expulsion* — once penetration approaches the
   distance to the pad collider's side face, the contact normal flips sideways and the object is pushed out. Every pad
   holds >= 6 mm from the edge at every stiffness; the danger zone widens with compliance (2 -> 4 mm). Two surface
   redesigns did not move it: it is a collider-geometry x compliance property, not a surface-morphology one.
2. **At the training stiffness, S6 is not better than smooth pads against the continuum, and the ranking depends on the
   material.** Nominal vs FEA (E0): F + multi-CCD 1.55/1.94, S6 2.04/1.79, W 2.69/1.78 mm (x/y tilts); S6 best for soft
   pads (0.5-1 E0), F + multi-CCD for 2-4 E0. S6's bumps deform independently (~1-3 % coupling) and keep the rotational
   support (4 deg moment = F's).
3. **Calibrated hydroelastic is the most faithful model; tuned GPU hydroelastic is neither cheap nor better.** Drake
   hydroelastic fitted to the FEA: tilt 0.2-0.8 mm, held-out normal 0.05-0.07 mm (point contact 1-3.6). Newton's GPU
   hydroelastic: soft fields do not settle; reduction (not SDF resolution) sets its error (2.1-3.4 mm); no reduction
   1.25 mm at ~400x S6 point's cost; small buffers silently corrupt contacts; S6/W hydro exhaust memory at 64-1,024
   worlds. Cheap settings lose the rim to the backing or roll noisily.
4. **Collider type is a design variable on a fixed surface; S6's staggered arrangement is the most position-robust of
   six arrangements at feasible positions (Study 3).** Box vs mesh flat: 4 vs 1 contacts, stable vs spinning squeeze;
   S6 spheres vs meshes: same mechanics, 2.3x faster. The positional error follows feature rows under the object's
   edges (block, r = 0.81) or a support gap (cube); irregular arrangements did not help; an earlier "S6 is position
   sensitive" came from a position that overhung the pad (corrected).
5. **Adversarial search found the physics loopholes first (Study 4B).** Four formulations of an external-wrench
   adversary found only artifacts (roll-off, torque spin-up to 670 rad/s, control-rate spring instability) before
   replay-based checking; and a real engine discrepancy surfaced: MuJoCo-Warp 3.12 (the training engine) diverges from
   CPU MuJoCo for a laterally held object that can rotate, while MuJoCo-Warp 4.1 matches CPU (U2).
6. **The S6 hand walks less — and the C hand's walk leans on a representation property (Studies 4A/5).** At matched
   training (4096 envs x 200 iterations, one seed) the S6 hand walks 57 % of the C hand's distance with ~4x drops; a
   scripted walk moves the cylinder 75 mm on C and 1 mm on S6. Adding 0.3 mm of rolling friction (below the
   resistance a distributed contact shows) stops the scripted walk on C too and costs the trained C policy 33 %: the
   smooth pad's point contact rolls the cylinder with no resistance (0.002 N vs 0.03-0.2 N for hydroelastic), and the
   task's success rests partly on that. "S6 walks less" is therefore ambiguous between a worse morphology and a more
   realistic contact; a task-level reality check is the decisive next experiment. S6's audit violations concentrate
   at the pads' end zones (84 % vs 29 %), where Study 4B located the edge expulsion.


## B. Study status

| Study | Status |
|---|---|
| 2-E master comparison | done (E1-E6, coupon and full hand) |
| 2-F FEA reference | F0 verified (F converged; S6 near target; W not at 1 deg), F1/F2/F3/F5/F6 done; F4 material E = 0.5/2/4 mostly done (E4 C, W running); S6 positions FEA done |
| 2-G tuned hydroelastic | G0 (Newton calibration blocked), G1, G2 (Drake FEA-calibrated), stages 1-4 done; G-R (Drake re-calibration per resolution) queued after the FEA |
| 3 Arrange | arrangement x position (MuJoCo vs Drake), random feasible positions (block, cube), reliability per arrangement, edge-coincidence screen; S6 most robust; record `experimental/study3_arrangement.md` |
| 4A Observe | V1S6 OFF trained (4096 x 200), evaluated, audited; V1EC / V1EFR multi-CCD (2048) training; second seeds (V1S6, V1EC) queued; record `experimental/study4a_study5_learning.md` |
| 4B Discover & Redesign | adversary env (4 formulations, artifacts), drop/edge minimal reproductions, U1 cycle (diagnosis confirmed, 2 redesigns negative), U2 engine discrepancy; record `experimental/study4b_adversarial_design.md` |
| 5 Validate | matched learning-curve comparison; scripted-walk and rolling-friction probe (done); counterfactual tau 8/12/20 ms queued after 4A |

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
