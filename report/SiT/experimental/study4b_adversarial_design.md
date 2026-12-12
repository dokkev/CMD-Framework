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
