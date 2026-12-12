# SiT Study 4B — adversarial failure discovery and redesign (plan and record)

Role in the paper (researcher, 2026-12-12): 0 Understand, 1 Cover, 2 Represent, 3 Arrange, 4A Observe,
**4B Discover & Redesign**, 5 Validate. Study 4B turns Studies 0-3 into a design tool: a learning agent searches for
contact states the designer did not anticipate, mechanics explains them, the morphology is changed, and an
independent agent checks that the weakness is gone. The method does not depend on S6 being the final design.

## Cycle (at least one complete pass overnight)

1. Baseline morphology with the nominal contact model.
2. Adversarial failure discovery (RL; simplified environment first: opposing pads or a learned indenter).
3. Mechanics-based diagnosis (minimal reproduction; Study 0-2 measurands).
4. Morphology redesign (geometry, material, arrangement).
5. Independent adversarial validation: a new adversary, new seeds, trained from scratch on the redesign.
6. Ordinary manipulation validation (task policy and learning).

## Controls

- Adversarial RL vs random actions and scripted search at a matched sample budget: samples to the first failure,
  distinct failure mechanisms, severity, lowest failure-inducing load (an observed bound, not a global minimum).
- A discovery rate under an adversarial objective is not an operational failure rate; finding no failure is not
  proof of absence.

## Unresolved failures handed over from Study 2 (candidates for step 3, diagnosis)

**U1 — tilted-rim pass-through.** The Study 2 tilted-rim test (cylinder R 15 x 70 mm at 24 deg, rim 2 mm inside the
pad edge, 5 N, slides fixture) reports "fell_through" for most configurations softer than ~12 ms, and for flat and F
even at 12 ms. Diagnosis so far (2026-12-12 02:40, `scratchpad rimdiag/rimthick`, MuJoCo 4.1):
- It is not slipping off the edge: the object leaves within the first 20 steps (83 ms), falling > 200 mm while its
  lateral offset is 8-9 mm toward the pad centre.
- It is not collider thickness: a flat box pad of 2, 4, 6 and 8 mm thickness fails identically at 12 and 20 ms (the
  4-8 mm trajectories coincide), so the "penetration exceeds half the collider" hypothesis is rejected.
- It depends on collider type and stiffness: box flat holds at 6.3 ms (sink 0.9 mm), C's hull at 12 ms (3.5 mm), S6's
  spheres at 12 ms (2.0 mm) but not at 14 ms; F + multi-CCD fails from 6.6 to 35 ms and at the 4 E0-calibrated 9.4 ms.
- Static fidelity against the FEA improves monotonically as the contact softens, so U1 is the binding constraint of
  the fidelity-reliability trade-off (Study 2 F6).
Open: which contact (cylinder side vs rim vs backing) carries the load in the first steps, and why trajectories do
not depend on pad thickness.


## Pilot log (2026-12-12, 02:45-03:50) — Discovery attempts and what they found

Environment `sim/study4b/adversary.py` (Isaac Lab env: MuJoCo-Warp 3.12, torch): a 10 mm cube on a pad coupon, a
bounded external wrench as the adversary's action, PPO / random / scripted search at a matched budget. Four
formulations were needed before the discovered "failures" stopped being artifacts of the formulation itself:

| Version | Formulation | What the search found | Diagnosis |
|---|---|---|---|
| v1 | free cube, F <= 10 N per axis, tau <= 0.05 N m | pass-through on every pad within the first iteration, all methods | the cube was pushed off the pad and fell: counted as pass-through |
| v2 | + lateral 300 N/m hold (control-rate), off-pad (centre) excluded | pass-through at ~1.2 N sustained load | 0.02 N m spins the 30 g cube (I = 5e-7 kg m2) to ~670 rad/s in one control step: an unphysical torque, not a pad weakness |
| v3 | + rotational hold at control rate | same | the control-rate spring (omega_n 447 rad/s) is unstable at 60 Hz |
| v4 | hold in the joints (slides + three hinges, stiffness and damping) | the held cube oscillates and sinks with no action on the GPU | see U2 |

Data of v1/v2: `data/study4b/v1_lateral10N/`, `v2_lateral10N_offpad_centre/` (kept as records of the artifacts).
Methodological result: an adversary searching contact failures through an external wrench finds the cheapest
physics loophole first (spin-up, roll-off); the failure definition and the action's physical bounds must be checked by
replaying captured episodes before any discovery-rate comparison. No RL-vs-random-vs-scripted comparison is reported.

**Minimal reproductions (CPU MuJoCo 4.1).** Held edge-down cube pressed 1-20 N (`study4b/edge_threshold.py`): no pad
passes (sink <= 1.0 mm). Drop test (`study4b/drop_test.py`; 30 g cube, face/edge/corner down from 5-100 mm, then 5 N;
X = passed through while over the pad, o = rolled off the pad, . = held):

| Pad | face (5-100 mm) | edge | corner |
|---|---|---|---|
| flat | ..... | ..... | ..... |
| F | ..... | ooooo | ..oX. |
| C | ..... | ooooo | ooooo |
| W | ..... | ..o.. | ....o |
| bump_s6 | ..... | ...oo | ..... |

Genuine pass-through: F, corner-down from 50 mm (1 of 75). The curved pads (C, F) shed edge- and corner-down cubes
over their sides (physically plausible on a convex face); the box flat holds everything.

**U2 — GPU-only instability of a held cube (unresolved).** The v4 scene (cube on slides + three hinges with stiffness
0.01 N m/rad, damping 1e-4) is stable at rest in CPU MuJoCo 3.12 (40 steps: qpos unchanged) but in MuJoCo-Warp 3.12 the
same model oscillates in rotation and sinks with no action (8 control steps: tilt 13-26 mrad, z -1.8 mm and falling).
Candidate causes: integrator treatment of joint stiffness/damping, the reset path, condim 4 / impratio 1000 on
box-box contacts. Open for the next diagnosis step.

**U2 narrowed (04:05).** Same model, same initial offset, 24 physics steps: MuJoCo-Warp 4.1 (sim env) matches CPU
MuJoCo 4.1 (ry 23.7 vs 22.8 mrad, z -0.12 vs -0.13 mm); MuJoCo-Warp 3.12 (Isaac Lab training env) diverges from CPU
MuJoCo 3.12 (z -1.41 vs -0.13 mm). Ablation in 3.12: slide springs + hinges with springs -1.41 / -0.13; slide springs +
free hinges -0.74 / 0.09; slides with springs only -0.22 / -0.22; hinges with springs only -0.22 / -0.22 (GPU / CPU).
The divergence needs a laterally loaded object that can also rotate on the pad (slides + hinges); buffer sizes do
not matter. A free-jointed cube at rest was stable in 3.12 (v1/v2 at zero action). Relevance to the hand (free objects,
actuated finger joints): not shown; the training engine is MuJoCo-Warp 3.12, so this is a check to make on the walk
task's audits before attributing a contact failure to the morphology.
