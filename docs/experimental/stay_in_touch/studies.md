# Stay in Touch: study structure (draft, 2026-12-09)

Stay in Touch only (IROS, `paper-iros/`). Named "SiT Study N" to keep them apart from Keep in Touch's Studies 0–3
(RSS, `paper-rss/`, `report/study*`), which these do not reuse or change.

**Thesis (paper-iros/north-star.md).** For sim-to-real, the shapes that produce unrealistic contacts should be prevented in
the first place: the contact interface must be continuous, and the CFL makes a continuous interface realizable.

| Study | Question | RQ | Paper | Status |
|---|---|---|---|---|
| SiT 0 | Why does a soft-constraint simulator get contact wrong where the interface is discontinuous? Contact mechanics and the simulator's mathematics. | RQ1 | Sec. "Why the contact model…", Eq. 1 | mostly measured, write-up open |
| SiT 1 | Does a continuous joint surface remove the unrealistic contacts? Three joint surfaces, four simulators, two references. | RQ1–2 | Fig. 3, Sec. "Three joint surfaces" | done (section model) |
| SiT 2 | On the real hand: where does hand O expose rigid structure, what does a continuous cover need, and do policies trained on M0 / M1 / M3 differ? | RQ2, RQ4 | Figs. 4–5, Sec. "Full hand" | training |
| SiT 3 | Does the benefit survive changes of the simulation settings, and what remains for the contact model? | RQ3 | Sec. "Sensitivity", Fig. 4 or supplement | partly run |
| SiT 4 | Can the continuous interface be built and does it run? Fabrication, operation over the range, and the real pad's compression curve. | realizability | Sec. "Hardware" | planned (user, 2026-12-09) |
| SiT 5 | Reach goal: does the continuous interface shrink the gap between simulated and real contact, and transfer better? | sim-to-real | future work if not reached | reach goal (user) |

## SiT Study 0: contact mechanics and the simulator's mathematics

The analytic core: each item is an equation or an argument plus the measurement that confirms it.

| # | Insight | Form | Evidence |
|---|---|---|---|
| 0.1 | Soft-constraint relaxation sets the depth, for pads and rigid parts alike | r = (1−d)/d² · d_max² τ² ζ² Â F; approach peak ≈ v τ | single contacts to 1e-3 mm; audit contacts median ratio 1.00 (§7, H13) |
| 0.2 | A rigid part cannot be both stiff and stable in MuJoCo | τ ≥ 2Δt (refsafe); d → 1 removes the constraint's damping (a1 = (1−d)a0 + d·aref), so the contact rebounds and chatters | tc < 2dt diverges; d 0.9999 NaN in the hand; stiff housing chatters at ±50–100 mm/s (§9, mjw_housing_chatter.py, H21) |
| 0.3 | An implicit convex solver can hold rigid contact (the reference) | SAP's near-rigid regularization caps stiffness by Δt; off: k acts | 0.20 mm at 5 N regardless of k (default) vs 10 µm at 1e6, 0.1 µm at 1e8 (§11–12) |
| 0.4 | Rigid contacts are born deep, direct (off-pad) hits deepest | a new contact sinks for about one time constant before the constraint acts; a momentary loss adds (F/m)Δt²; a handover from a pad is not deeper (refuted) | onset p50 0.45–0.70 mm direct vs 0.11–0.36 handover vs 0.003–0.017 mm reference (§17); loss overshoot 3.3–3.9 vs 3.47 mm (§8, H16) |
| 0.5 | Edges flip the normal | EPA/MTV gives the minimum-translation direction, which jumps at a pad end or a box edge; a cylinder parallel to an edge gets a non-separating normal | joint-zone force-direction errors (§11); Drake cylinder–edge overlap independent of k (§14, H22) |
| 0.6 | Real pads stiffen; the training contact does not | real pad: sink ≈ a F^b with b ≈ 0.5–0.64 (thin bonded layer, bottoming); training: linear beyond the solimp width; they cross at a few newtons | FEM curves (§15); MJWarp 0.59 mm at 5 N vs TPU 0.42, silicone 1.27 |
| 0.7 | Continuity condition | along any object path over the joint the interface must be C0 (no void or rigid at the surface) and its normal near-continuous (G1); off-pad contact needs a C0 break | crease-approach exposure (§13, §14) |
| 0.8 | A fixed axis cannot be continuous cheaply; the CFL can | fixed axis: gap ≥ 2t tan(q/2) (Keep in Touch Eq. 1, cited) or a knuckle at the surface; CFL: pole near the pads, gap closes with q | rev 27.7 mm vs CFL 21.7 → 8.4 mm (prototype), hand O 11.4 → 1.5 mm (§11, §13) |
| 0.9 | A short gap makes a bridge practical | sag δ = F L³ / (192 E I) and the strain of following the CFL's relative pad motion | silicone over 22 mm sags to the bar; TPU 0.4 mm; folded strip halves the strain (§11, design/…/bridge_elastica.py) |

Open: one figure that gathers 0.1/0.2/0.4/0.6.

## SiT Study 1: three joint surfaces (planar section)

- **Designs.**
  - pad-rigid-pad: a revolute knuckle flush with the pads.
  - pad-void-pad: a revolute joint, and the discrete CFL.
  - pad-pad-pad: the CFL with a continuous bridge, and with covered bars.
  - All use run_004's poses and a rigid phalanx under each pad.
- **Simulators.** Drake point and hydroelastic, MJWarp with the training contact model, and Newton's own pipeline.
- **References.**
  - The FEM pad (silicone and TPU).
  - Drake SAP with stiff rigid parts and the near-rigid threshold off. It holds for spheres only (H22).
- **Conditions.**
  - Press: 90 conditions per design.
  - Traverse.
  - Scripted tasks: squeeze, sweep, wrap to 90°, hook at 75°.
  - Objects: sphere, cylinder, edge-down cube, bar.
  - Pads 4 and 2 mm; silicone and TPU allowances.
- **Metrics.**
  - Per object: runs with an off-pad rigid contact, runs with a through-pad contact, events per run, and event depth.
  - Force direction against the FEM pad, on the pad face and over the joint.
- **Result.** Off-pad contact is geometric and removed by continuity plus covered bars, housings and fingertip:
  - squeeze/sweep (§15): 75/46/75 → 21 → 0%;
  - wraps and hooks at 75–90° (§18): 100/75/94 → 56 → 0%.
  - Through-pad remains under the contact model. 4 mm sleeves remove it in squeeze/sweep, but 56% remains in deep wraps.
  - Fixed-axis surfaces are worst over the joint (§11).
- **Open.** The final figure (Fig. 3).

## SiT Study 2: the full hand and learned policies

**The SiT hand is CoDe v1** (the prototype, pivot 8 mm, e = 0; §20): M0 = V1, M3 = V1C. Hand O (Keep in Touch) is the
prior work's hand: its audit motivates the study, and its M0/M1/M3 results below stay as a second hand.

- **2a Exposure.** Hand O's index finger posed from the four-bar table (`hand_section.py`).
  - Rigid exposure appears in extension (11.4 mm gap) and past 90° (the bars).
  - OC = bridge 6 + 6 mm + 2 mm bar sleeves gives ≈ 0 (§13).
- **2b Morphologies on the fixed hand.**
  - M0 = O.
  - M1 = OB: pads extended across the gap, face flush with the domed ends.
  - M3 = OC: M1 plus bar sleeves.
  - M2 (rounded) is already in every hand: the walk's pads are domed.
- **2c Zero-shot.**
  - O's policy walks 516 mm on O and 530 on OB.
  - With sleeves it falls to 362, 292 and −13 mm: the policy relies on the bars (§15, H24).
- **2d RL per morphology (RQ4).**
  - Finger walk on M0 / M1 / M3, using O's seed-20 protocol: 200-iteration segments with a plateau stop.
  - Then the same audit on each.
  - Metrics: walked distance, drops, episodes with off-pad and through-pad contacts, events per episode, and S_valid.
  - Status: OB training, OC queued.
- **2e Ball rolling (user, 2026-12-10).** The walk's reward and protocol with a ball (R 15 mm) between two fingers
  (`CoDe-Finger-Ball-{V1,V1C}`): a ball sinks into gaps more than a cylinder and also meets the fingers' sides
  (CoDe v1's driver links are outboard). Queued after the walk.
- **2f Baoding (user, 2026-12-10, after the Atlas hand).** The whole hand, palm up, turns two balls (R 17.5 mm,
  30 g) about each other on the palm pad (`CoDe-Baoding-{V1,V1S,V1R}`; `tasks/baoding`). The fingers' pads are
  crowned 2 mm across their width only (level along the finger and over the joint); the palm pad stays flat.
  600 iterations each, queued after the walk and ball runs.
- **The hand set (user, 2026-12-10;** `phase1_contact_benchmark.md` §22**).** Three joint surfaces on one hand:

  | Hand | Joint surface | What differs |
  |---|---|---|
  | V1 (M0) | pad-void-pad | CoDe v1 as built: discrete pads on the CFL |
  | V1C / V1S (M3) | pad-pad-pad | pads extended over the joint (V1S: also elastomer on the servo housings) |
  | V1R | pad-rigid-pad | 2R-DD fingers: fixed-axis PIP with its rigid servo housing on the joint, 3.1 mm proud of the coplanar pad faces; pads as the 2R-DD's native design at 4 mm pad height, 120 deg and aligned faces |

  Pad coverage of the two fingers:

  | Finger | Pads l_p + l_d (mm) | L_f (mm) | (l_p + l_d) / L_f | Design C-bar |
  |---|---|---|---|---|
  | CoDe v1 (CFL) | 39.8 + 29.4 | 90.9 | 0.761 | 0.666 |
  | 2R-DD (V1R) | 29.1 + 29.2 | 90.0 | 0.648 | 0.717 |

  The C-bar values come from different rule sets (prototype and study) and are not a mechanism comparison.

  Common to all: no linkage collision; a palm pad with a rectangular void for the thumb; PIP and MCP-flexion servo
  colliders (V1R: the PIP servo housing sits on the joint).

## SiT Study 3: sensitivity (RQ3)

Does the morphology effect survive changes of the simulation, and what does the contact model leave?

| # | Factor | Status |
|---|---|---|
| 3.1 | Pad-only contact that stiffens with depth, calibrated to the FEM pad (solimp width ≈ thickness, dmax 0.9999): through-pad and stability in the section tasks | static calibration matches (log-RMS 0.24–0.27, no chatter); in the tasks no change (§16): pad forces stay below the curves' crossover |
| 3.1b | Flex speed (cycle 1 / 2 / 4 s) | no change in through-pad or off-pad (§16) |
| 3.1c | Through-pad mechanism: a MuJoCo pinch at the crease (pad end + rigid behind), absent in the stiff reference | mechanism open; geometric remedy: 4 mm sleeves remove it in squeeze/sweep, not in 75–90° wraps/hooks (56%); link setback does nothing (§18) |
| 3.2 | Rigid-part stiffness (solimp d, τ): no fix (chatter / NaN) | done (§9, §11) |
| 3.3 | Time step and substeps | audit counterfactual (2× substeps keeps intrusions); section effort sweep (§7 / v3 Fig. 4) |
| 3.4 | Pad thickness 4 vs 2 mm | done: off-pad unchanged, through-pad 46 → 88% |
| 3.5 | Simulator and collision representation (MJWarp convex pieces, Newton mesh, Drake point / hydro) | done for press and traverse (§11) |
| 3.6 | The policy under the calibrated pad contact (retrain or replay M0 / M3) | after Study 2 |

## SiT Study 4: the hardware is realizable and works (user, 2026-12-09)

The prototype finger (run_004, the CFL with its TPU contact bridge) with interchangeable pad sets on the unchanged
linkage. The sets: M0 discrete pads, M1 pads extended across the gap, M3 continuous bridge with covered bars. The
pads have to be made anyway; this study shows that the continuous interface can be built and runs. No transfer claim.

| # | Measurement | Shows |
|---|---|---|
| 4a | Fabrication and operation: M3 on the prototype over the full flexion range (photos, video). No binding, no bridge damage or buckling toward the object over repeated cycles; the added articulation torque at the PIP servo (current or torque) against M0 | the morphology is physically realizable (charter's success definition) |
| 4b | Pad compression vs force with an indenter and load cell (sphere, cylinder, edge) on the pad face, at the pad end and on the bridge | the allowance becomes a measured curve instead of the FEM one (SiT 0.6); the edge vs face difference |

Prerequisites: fabricated pad sets (the TPU bridge exists on run_004), a load-measuring indenter, the servo current
readout.

## SiT Study 5: sim-to-real transfer (reach goal)

| # | Measurement | Validates |
|---|---|---|
| 5a | Press over the joint (1–5 N): does the real object reach rigid structure (witness marks or conductive sensing); sink, slide, force direction | SiT 1, off-pad on hardware |
| 5b | Scripted flex-and-squeeze and sweep with the servo following joint_kin's q(t), object tracked | SiT 1 tasks vs the stiff reference and the training simulator |
| 5c | Finger-walk policies of M0 / M1 / M3 on the matching pad sets: walked distance, drops, gap to simulation | SiT 2, the thesis's sim-to-real motivation |

Success: the training simulator's error to the real outcome is smaller for M3 than for M0, largest where the object
meets the joint, and M3's policy transfers with a smaller loss. If it is not reached, the paper stands on SiT 0–4 and
states transfer as future work.

## Proposed order of the paper

1. Audit (SiT 2's O).
2. SiT 0 (mechanism).
3. SiT 1 (continuity).
4. Why the CFL (SiT 0.8–0.9).
5. SiT 2 (hand and policies).
6. SiT 3 (sensitivity, short).
7. SiT 4 (hardware: built, runs, measured pad curve).
8. SiT 5 if reached; otherwise transfer is future work.
9. Conclusion with the limits.
