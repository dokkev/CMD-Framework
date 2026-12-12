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


## Cycle 1 on U1 (tilted-rim pass-through): discover -> diagnose -> redesign -> validate (04:00-04:40)

**Discovery.** Found by the designer's scripted test (Study 2 rim test), not by the adversary (whose formulations
were still dominated by loopholes, see the pilot log).

**Diagnosis** (`study4b/u1_edge_distance.py`; contact trace in the log): at 12 ms on the flat pad the falling rim's
first contact penetrates 2.6 mm; one step later the contact normal flips from the pad top (0, 0, -1) to
(0, -0.91, -0.41): with the rim 2 mm inside the pad edge, the shortest way out of the penetrated box is its side face,
and the object is expelled sideways and falls. Prediction tested: the failure should depend on the distance from the
edge and on the compliance, not on the pad thickness (already shown) — sink [mm] or fell, 5 N, 120 steps:

| Pad | tau [ms] | rim 2 mm from edge | 4 mm | 6 mm | 8 mm |
|---|---|---|---|---|---|
| flat | 12 | **fell** | held 1.0 | held 1.0 | held 1.0 |
| flat | 17 | **fell** | held 1.1 | held 1.1 | held 1.1 |
| flat | 24 | **fell** | **fell** | held 1.4 | held 1.4 |
| bump_s6 | 12 | held 2.0 | held 1.1 | held 1.6 | held 1.8 |
| bump_s6 | 17 | **fell** | held 1.2 | held 1.6 | held 1.9 |
| bump_s6 | 24 | **fell** | **fell** | held 1.7 | held 4.7 |
| F | 12 | **fell** | held 1.0 | held 1.0 | held 1.0 |
| F | 17 | **fell** | **fell** | held 1.1 | held 1.1 |
| F | 24 | **fell** | **fell** | held 1.4 | held 1.4 |
| C | 12 | held 3.5 | held 2.4 | held 1.6 | held 1.2 |
| C | 17 | **fell** | held 3.4 | held 2.0 | held 1.4 |
| C | 24 | **fell** | **fell** | held 2.8 | held 1.8 |
| s6_edgerow | 12 | **fell** | held 1.1 | held 1.6 | held 1.8 |
| s6_edgerow | 17 | **fell** | held 1.2 | held 1.6 | held 1.9 |
| s6_edgerow | 24 | **fell** | held 7.6 | held 1.7 | held 4.4 |
| bump_c6 | 12 | held 3.5 | held 1.8 | held 2.0 | held 2.1 |
| bump_c6 | 17 | **fell** | held 4.1 | held 2.0 | held 2.1 |
| bump_c6 | 24 | **fell** | **fell** | held 2.2 | held 2.5 |

Confirmed: every pad holds 6 mm or more from the edge at every tested stiffness; the failure zone at the edge widens
from 2 to 4 mm as the contact softens from 12-17 to 24 ms. S6 and C hold at 2 mm only at 12 ms.

**Redesign.** (1) S6 plus a bump row along each long edge (`s6_edgerow`, 32 bumps): worse — fails at 2 mm already at
12 ms and fails the battery's rim; edge features bring contact points nearer the side face. (2) S6 on a curved base
(`bump_c6`): the same zone as S6. Neither surface change moved the failure zone.

**Validation.** Done with the scripted edge-distance sweep above (independent adversarial validation not possible yet:
the adversary environment is unresolved, U2).

**Outcome of the cycle (negative for surface redesign, positive for the diagnosis).** The rim pass-through is set by
the contact's penetration depth relative to the distance to the collider's side face, not by the pad's surface
morphology. Design consequence, stated as a hypothesis for the hand: keep contacts at least ~4-6 mm from collision
side faces at the training stiffness (collision geometry wider than the expected contact area, e.g. the link structure
continuing past the pad's edge), or keep the contact stiff near edges; a softer contact model widens the danger zone.


## Search comparison in MuJoCo-Warp 4.1 (`sim/study4b/search41.py`, `replay41.py`; `data/study4b/search41/`)

Held cube (x, y slides 300 N/m; three hinges 0.01 N m/rad) on the pad, MuJoCo-Warp 4.1 (matches CPU for this scene at
rest, U2), training contact model; episode parameters: start position, press 0-10 N with a 0-100 % 1-30 Hz
modulation, lateral +-2 N, tilting torque +-0.003 N m. Failure (cube fully over the pad): penetration > 2 mm or below the
mounting plane. Budget 2048 episodes per run (16 batches of 128). Learning-based search: cross-entropy method (elite
10 %). Every run's first 20 failures replayed on the CPU (MuJoCo 4.1, same program): reproduced = CPU also > 2 mm or
passed through.

| Pad | Method | Seed | First failure (episode) | Failures / 2048 | GPU pass-through | Lowest press among failures [N] | Failures by start distance from the nearest edge [mm]: 0-1 / 1-2 / 2-3 / 3-4 / 4-6 | CPU-reproduced (of 20) |
|---|---|---|---|---|---|---|---|---|
| bump_s6 | cem | 0 | 5 | 912 | 16 | 3.12716 | 15 / 202 / 175 / 355 / 165 | 19/20 |
| bump_s6 | cem | 1 | 4 | 833 | 25 | 2.47567 | 17 / 351 / 252 / 177 / 36 | 20/20 |
| bump_s6 | random | 0 | 13 | 230 | 1 | 2.38568 | 25 / 91 / 52 / 47 / 15 | 16/20 |
| bump_s6 | random | 1 | 11 | 229 | 4 | 2.43368 | 25 / 79 / 69 / 44 / 12 | 19/20 |
| bump_s6 | scripted | 0 | 3 | 115 | 0 | 2.0 | 46 / 0 / 69 / 0 / 0 | 20/20 |
| flat | cem | 0 | 1 | 1172 | 829 | 2.27976 | 43 / 314 / 252 / 397 / 166 | 12/20 |
| flat | cem | 1 | 4 | 1164 | 742 | 1.58633 | 76 / 312 / 247 / 359 / 170 | 13/20 |
| flat | random | 0 | 4 | 460 | 170 | 0.78279 | 50 / 164 / 105 / 105 / 36 | 16/20 |
| flat | random | 1 | 3 | 485 | 172 | 1.29681 | 54 / 168 / 140 / 80 / 43 | 13/20 |
| flat | scripted | 0 | 4 | 46 | 0 | 2.0 | 46 / 0 / 0 / 0 / 0 | 0/20 |
| flat | scripted | 1 | 4 | 46 | 0 | 2.0 | 46 / 0 / 0 / 0 / 0 | 0/20 |

Readings. (1) All three methods find a failure within the first batch (<= 13 episodes): under these bounds the
failures are not hidden. (2) The learning-based search concentrates on failures (CEM 830-1,170 of 2,048 vs random
230-490) and, on the flat pad, on GPU-only ones (60-65 % reproduced on the CPU vs random 65-80 %); the designer's
scripted set found only edge failures (0-1 mm from the edge), none reproduced on the CPU. (3) GPU pass-through is
frequent on the flat box (742-829 per CEM run) and rare on S6 (16-25); S6's failures are deep penetrations that the
CPU reproduces (95-100 %), and they need more press (lowest 2.5-3.1 N vs 1.6-2.3 N on flat). (4) Failures sit within
~6 mm of the pad's long edges (the U1 zone). (5) No pass-through reproduced on the CPU in any replay: the
pass-throughs are a property of the GPU engine at the edge, the deep penetrations of the contact model.


### All pads (search41, seeds 0-1; `data/study4b/search41/`)

| Pad | Method | Seed | Failures / 2048 | GPU pass-through | Lowest press among failures [N] | CPU-reproduced (of 20) |
|---|---|---|---|---|---|---|
| C | cem | 0 | 1865 | 1677 | 0.0 | 19/20 |
| C | random | 0 | 1462 | 845 | 0.11068 | 17/20 |
| F | cem | 0 | 1939 | 1747 | 0.0 | 20/20 |
| F | random | 0 | 1797 | 1104 | 0.15042 | 20/20 |
| W | cem | 0 | 1035 | 22 | 2.54735 | 19/20 |
| W | random | 0 | 283 | 7 | 2.41677 | 19/20 |
| bump_s6 | cem | 0 | 912 | 16 | 3.12716 | 19/20 |
| bump_s6 | cem | 1 | 833 | 25 | 2.47567 | 20/20 |
| bump_s6 | random | 0 | 230 | 1 | 2.38568 | 16/20 |
| bump_s6 | random | 1 | 229 | 4 | 2.43368 | 19/20 |
| bump_s6 | scripted | 0 | 115 | 0 | 2.0 | 20/20 |
| bump_s6 | scripted | 1 | 115 | 0 | 2.0 | 20/20 |
| flat | cem | 0 | 1172 | 829 | 2.27976 | 12/20 |
| flat | cem | 1 | 1164 | 742 | 1.58633 | 13/20 |
| flat | random | 0 | 460 | 170 | 0.78279 | 16/20 |
| flat | random | 1 | 485 | 172 | 1.29681 | 13/20 |
| flat | scripted | 0 | 46 | 0 | 2.0 | 0/20 |
| flat | scripted | 1 | 46 | 0 | 2.0 | 0/20 |

Morphology ranking by failures found under the same random search (2,048 episodes): F ~1,800 and C ~1,460 (single
convex hulls, multi-CCD off: failures at zero press, CPU-reproduced 85-100 %), flat ~470, W ~280, S6 ~230 (failures
need >= 2.4 N). The curved single-hull pads fail because one contact point supports a held cube that can rotate; the
edge of the cube away from the contact sinks into the curved hull where no contact is generated (the single-contact
representation failure of Study 2, now found by search). Under the same bounds, S6 and W are the hardest to fail.

## Cycle 2 — C's single-contact failure: discover -> diagnose -> redesign -> independent validation

**Discovery** (search41, seeds 0-1): C fails under a held cube at zero press (random 1,462 / CEM 1,865 of 2,048;
CPU-reproduced 85-95 %). **Diagnosis:** one contact point (convex hull, multi-CCD off) supports a cube that can rotate;
the cube's far edge sinks into the curved hull where no contact is generated (the single-contact representation
failure of Study 2). **Redesigns:** (a) numerical: the same C with multi-CCD; (b) morphological: S6. **Independent
validation:** new searches from scratch with a new seed (2), 64 worlds per batch (the GPU was shared with training),
same budget (`data/study4b/search41/validate_*_s2.json`):

| Configuration | Random search: failures / 2048 (lowest press N) | Learning-based (CEM): failures / 2048 (lowest press N) | CPU-reproduced (random / CEM, of 20) |
|---|---|---|---|
| C (baseline) | 1,472 (0.06) | 1,873 (0.0) | 16 / 19 |
| C + multi-CCD | 275 (0.84) | 1,604 (0.58) | 17 / 20 |
| S6 | 254 (1.69) | 969 (3.02) | 18 / 17 |

Outcome: judged by random testing, multi-CCD "fixes" C (5x fewer failures); the learning-based search still finds
failures on C + multi-CCD at almost the baseline rate, concentrating on the states multi-CCD does not cover. S6 is the
hardest to fail under both searches and needs the most press. The independent learning-based validation changes the
conclusion that random testing alone would have drawn.

**U1 follow-up — a rigid guard beside the pad** (`study4b/u1_guard.py`, `data/study4b/u1_guard.json`; rim 2 mm from the
edge, 5 N): two 3 mm rigid boxes along the long edges, their tops 0.5 or 1.0 mm below the pad top (the link structure
continuing past the pad). Without a guard flat fails at 12-24 ms and S6 at 17-24 ms; with a 0.5 mm-recessed guard
both hold at every tau (sink 0.5-0.9 mm) but the object touches the rigid guard in 120 of 120 steps; with 1.0 mm both
hold to 17 ms (guard contact 119 of 120) and fail at 24 ms. The guard trades the numerical expulsion for rigid contact
— the load path SiT's pads exist to avoid — so it is a design choice between two failure modes, not a fix.
