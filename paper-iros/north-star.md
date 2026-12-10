# Stay in Touch — North Star

These files follow the manuscript (`../Stay-in-Touch-IROS2027`, commit `7a20668`). How the manuscript is written is in [writing-rules.md](writing-rules.md).
Content that is not in the paper lives in `report/SiT/` (the hypothesis register, the decision log, the research charter, the first penetration specification) and in `docs/experimental/stay_in_touch/` (the experiment write-ups).

This file gives the direction the paper pursues. The mathematics and what each experiment verifies are in [SSoT.md](SSoT.md).

## In one sentence

For sim-to-real, a hand should not present the shapes that produce unrealistic contacts in the first place: its contact interface must be continuous, and the crossed four-bar linkage (CFL) makes a continuous interface realizable.

## The problem

- Reinforcement learning in simulation treats the hand's geometry as a fixed input and closes the reality gap from the simulator side: contact models, time steps, randomization, filtering of episodes with interpenetration.
- The hand's collision geometry is whatever the mechanism leaves exposed: pads on links, the gap a joint needs to flex, and the housings and bars around that gap.
- Task success does not check whether a trajectory was physically admissible. A policy can succeed through contacts that no physical hand produces.
- A simulator must handle every geometry it is given, but a designer chooses the geometry.

## The question

Can a physically realizable contact morphology remove the contacts a simulator gets wrong, without changing the hand's kinematics, the simulator or the learning algorithm, and without making the manipulation less useful?

## The criterion (2026-12-10)

What "good for sim-to-real" means here, and what counts as evidence for it:

- **The goal is to find, inside the simulation, the states that cannot happen in reality, and the morphology that produces them.** A hand is better for sim-to-real when a policy trained on it meets fewer such states.
- **It is not shown by the simulated and the real state being similar.** Trajectory repeatability, sensitivity of the object's motion to contact parameters, and a state error against hardware are not the criterion. The evidence can be complete in simulation.
- **Two things are kept apart in every result:**
  - a contact that is non-ideal but real: the object touches a rigid housing, or drops into a gap wide enough for it;
  - a state that is impossible: the object overlaps a rigid part beyond a contact tolerance, passes through a pad's thickness, or sits in a space narrower than itself.
- **The continuous pad is the hypothesis:** it was proposed because it should remove the places where the impossible states start. Whether it does is what the studies test; it is compared against the void (pad-void-pad) and the rigid joint (pad-rigid-pad).
- **Working view:** one finger's section in place of the whole hand, and angular objects (bars, edges) in addition to cylinders and balls, since edges reach the places round objects roll over.

## The philosophy

- Keep the hand fixed and redesign the contact: same hand, same simulator, same learning algorithm, different contact surface.
- Do not solve difficult contacts in the solver. Design them out.
- A more complex mechanism can produce simpler contacts. Continuity comes from the kinematics; compliance is used only where it is necessary.
- Design contacts for learning, not merely for manipulation.

## Contributions

As the manuscript states them (Sec. I):

1. **An audit.** A learned dexterous policy is audited with a simulator-independent checker; every episode passes through rigid hand parts, located at the joint.
2. **An analysis of the soft-constraint contact model.** It ties these contacts to discontinuities of the contact interface: an object leaving the pads (off-pad), rigid contacts that start deep, and an object sinking through a pad under load.
3. **A comparison of three joint surfaces.** Pad-rigid-pad, pad-void-pad and pad-pad-pad are compared in four simulators against finite-element and stiff-contact references; only the continuous surface removes off-pad contact, and the CFL, unlike a fixed axis, makes it realizable.
4. **A continuous joint cover for a full hand,** evaluated with independently trained policies. The evaluation is a placeholder in the manuscript (SSoT.md §6).

## What is not claimed

- No novelty of rounded collision geometry, continuous skins, the CFL, penetration detection, policies exploiting simulators, or of morphology affecting simulation fidelity in general. No first-ever claims. The manuscript says that physical contact continuity is not new.
- No new hand, simulator, contact solver or learning algorithm, and no optimization of the bridge.
- No real-world claim without hardware data. Without SiT 5 the paper claims simulation fidelity and realizability, not transfer.
- Continuity does not remove through-pad contact; it is a property of the contact model and the manuscript states it as a limit.

## Relation to Keep in Touch

- Keep in Touch (RSS 2027, `paper-rss/`) is a separate paper with its own manuscript and claims. The two are never mixed.
- The CFL and the clearance relation of Keep in Touch are cited enablers here, not contributions.
- Keep in Touch's contact-motion claims are not repeated. Its walking policy and hand appear only as the audited prior work.

## The hand

CoDe v1: the current prototype (pivots 8 mm, pad extension 0, convergence run_004), with driver links on both sides and the coupler in the middle. The simulated studies and the hardware studies use this one hand, and only its contact surface changes.

## Study structure

The studies are named SiT 0-5 to keep them apart from Keep in Touch's studies; their write-ups are in `docs/experimental/stay_in_touch/studies.md`.

| Study | What it is for |
|---|---|
| SiT 0 | Contact mechanics and the simulator's mathematics: why a soft-constraint simulator gets contact wrong where the interface is discontinuous |
| SiT 1 | Three joint surfaces in a planar section, four simulators, two references: whether a continuous surface removes the unrealistic contacts |
| SiT 2 | The full hand and learned policies: one hand with the three joint surfaces, each with its own independently trained policies and the same audit |
| SiT 3 | Sensitivity: whether the benefit survives changes of the simulation settings, and what remains for the contact model |
| SiT 4 | Hardware: fabrication, operation over the flexion range, and the measured pad compression curve. No transfer claim |
| SiT 5 | Reach goal: sim-to-real transfer. If it is not reached, transfer is stated as future work |

## What would challenge the thesis

Each of these is pursued, not avoided: unrealistic contact mostly away from the joint; edge rounding alone sufficing; a bridge that is unnecessary or harmful; smaller time steps removing the differences; the collision representation explaining more than the geometry; less penetration only through less capability; effects specific to one simulator.
