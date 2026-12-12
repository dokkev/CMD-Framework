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
