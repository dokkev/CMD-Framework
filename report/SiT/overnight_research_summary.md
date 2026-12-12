# SiT overnight research summary (2026-12-11 night → 12-12, final at 07:30)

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
5. **Learning-based search is worth it only with replay — and then it changes conclusions (Study 4B).** An external-
   wrench adversary first found only formulation loopholes (roll-off, torque spin-up, control-rate springs). With a
   physically held object in MuJoCo-Warp 4.1 and every failure replayed on the CPU: single-hull C and F fail at zero
   press (~1,500-1,900 of 2,048 episodes), flat ~470, W ~280, S6 ~230 (needs >= 2.4 N). Random testing says multi-CCD
   fixes C (1,472 -> 275 failures); an independent learning-based search still finds C + multi-CCD failing at almost
   the baseline rate (1,873 -> 1,604). The tilted-rim pass-through was diagnosed as an edge expulsion (normal flips to
   the collider's side face), which two surface redesigns did not move. The training engine MuJoCo-Warp 3.12 diverges
   from CPU MuJoCo for a held, rotatable object (4.1 matches), and GPU pass-throughs at edges never reproduce on CPU.

6. **The S6 hand walks less; about 40 % of that is rolling resistance (Studies 4A/5).** Three seeds each at matched
   training (4096 envs x 200 iterations): C hand 724 mm mean with 1-3 % drops, S6 hand 437 mm with 9-18 % drops; the curves
   separate after iteration ~75. A scripted walk moves the cylinder 75 mm on C and 1 mm on S6, and 0.3 mm of rolling
   friction stops it on C as well: the smooth pad's point contact rolls with no resistance. The C hand *trained* with
   that rolling friction learns on the S6 hand's curve and walks 589 mm: rolling resistance explains ~40 % of the gap
   and most of the slowdown; S6's extra drops have another cause (candidates: features catching the cylinder; S6's
   audit violations concentrate at the pads' end zones, 84 % vs 29 %). Whether real pads have such rolling resistance
   needs material data (Drake's value is solver dissipation, not material).

7. **Coupon fidelity did not carry over to the task.** Multi-CCD hands (which halve C's and F's static wrench error)
   show more walk-audit violations (C3+C4 34 -> 42 % on C, 49 % on F) and walk ~12 % less; the S6 policy is the most
   sensitive to the simulator's contact stiffness (20 ms: -64 % distance vs C -21 %). One seed each.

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

- A finer mesh plus multi-CCD is worse than a coarse mesh (3 contacts per bump, neighbours unloaded).
- Smaller hydroelastic buffers corrupt contact sets silently (CoP outside the object while the load still balances).
- The earlier "S6 is position-sensitive" came from a position that overhung the pad.
- The smooth-pad walk relies on frictionless rolling of a point contact; 0.3 mm of rolling friction stops it.
- Random testing and a learning-based search disagree on whether multi-CCD fixes C.
- MuJoCo-Warp 3.12 (training engine) vs 4.1 vs CPU disagree on a held, rotatable object.

## D. Best figures and tables

- `report/SiT/study2/master_comparison_tables.md` (generated; Panels A-D, manuscript summary)
- `report/SiT/figures/study2/figG_fidelity_cost.png`
- `report/SiT/figures/study4b/fig_search_failures.png` (failures per pad under random and learning-based search; CPU-reproduced share)
- Records: `experimental/study2_expE.md`, `study2_expF.md`, `study2_expG.md`, `study3_arrangement.md`,
  `study4a_study5_learning.md`, `study4b_adversarial_design.md`

## E. Hypothesis assessment (preliminary)

| Hypothesis | Status |
|---|---|
| Primitive-compatible geometry gives computational and numerical advantages independent of morphology | supported (box vs mesh flat; S6 spheres vs meshes 2.3x faster, same mechanics; mesh + multi-CCD artifact) |
| More contact multiplicity improves fidelity | contradicted where multiplicity is per feature (mesh32 + multi-CCD); multi-CCD helps C/F statically but not in the task |
| Static fidelity and dynamic reliability need conflicting parameters | supported (F6: no tested tau gives both; mechanism = edge expulsion) |
| Arrangement determines positional robustness | supported in refined form (edge rows / support gaps relative to the object's feasible positions); irregular arrangements did not help |
| Material stiffness x feature geometry decides whether bumps stay useful | supported (bumps bottom out on soft pads; ranking flips at 2-4 E0) |
| S6 is the best overall design | not supported as stated: best adversarial robustness and position robustness, competitive cost; not better than F + multi-CCD against the continuum at the training stiffness; worse walk learning (one seed) |
| Tuned hydroelastic matches S6 at comparable cost | contradicted for Newton's GPU hydroelastic; calibrated Drake hydroelastic is more faithful but CPU-only |

## F. Recommendations for tomorrow

1. Decide the walk task's dependence on rolling resistance (a hydroelastic or physical rolling check) before reading
   "S6 walks less" as a morphology result.
2. Repeat the Study 4A/5 comparisons with more seeds (second seed running).
3. Use replayed, learning-based search (search41 + replay41) as the reliability test of record; drop the external-
   wrench adversary on MuJoCo-Warp 3.12 (U2) unless the engine is upgraded.
4. Keep FEA as the static reference, but report it with its 0.1-0.2 mm uncertainty (W, S6 at small tilts) and its
   assumed material; do not use it to tune.
5. Probably drop: arrangement optimization beyond S6 (irregular arrangements did not help), Newton hydroelastic
   calibration (blocked), deeper U1 surface redesign (collider geometry, not surface).

## G. Computational status

Done overnight (GPU): E6 coupon and full-hand cost; G1 + sequential G (Newton hydroelastic); Newton S6 dynamics; Study
4B searches (MuJoCo-Warp 4.1); trainings V1S6 m0 (s20, s21), V1EC m0 (s21), V1EC m1 / V1EFR m1 (s20, 2048), V1EC m0 with
rolling friction (s30); counterfactual evaluations. CPU: all FEA (F0-F6, material 0.5-4 E0, positions, F3), G2/G-R, E/F5
batteries, Study 3 sweeps, Study 4B reproductions. Third seed (22) for V1S6 and V1EC done at 07:30; nothing running.
Checkpoints: `sim/isaaclab/logs/rsl_rl/stay_in_touch_s3pilot/`. Blocked: Newton hydroelastic calibration to soft
fields (G0); the external-wrench PPO adversary on MuJoCo-Warp 3.12 (U2).

## H. Decisions for the researcher

- Is the walk task the right utility test, given its dependence on frictionless rolling? (Alternatives: grasp cycle,
  ball rolling, or a task without rolling.)
- Should the training engine move to MuJoCo-Warp 4.x (U2) before further task-level reliability claims?
- Which material range should the paper assume (the ranking flips between 1 and 2 E0)?
- Should the paper present S6 as the design, or the method (search + diagnosis + redesign) with S6 as one outcome?
