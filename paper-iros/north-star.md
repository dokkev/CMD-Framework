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

What "good for sim-to-real" means here, and what counts as evidence for it.

- **The goal is to find, inside the simulation, the contacts that cannot happen in reality, and the morphology that produces them.** A hand is better for sim-to-real when it produces fewer of them.
- **It is not shown by the simulated and the real state being similar.** Trajectory repeatability, sensitivity of the object's motion to contact parameters, and a state error against hardware are not the criterion. The evidence can be complete in simulation.
- **"The object penetrates a rigid part" is not the definition.** It is trivial, and it measures the contact model: with a contact model that tells rigid from compliant the overlap all but vanishes on every surface. A definition of non-ideal contact is needed that the morphology, not the contact model, decides (open, see the end of this file).
- **A pad is meant to be pressed in.** A round pad deforms under load, so a pad's overlap is not an error by itself. It is judged against the pad's own thickness where the object presses, not against a constant.
- **Two things are kept apart in every result:** a contact that is non-ideal but real (the object leans on a rigid housing, or drops into a gap wide enough for it), and a state that is impossible (the object is past a pad's mounting face, or inside a rigid part).

## Names (2026-12-10)

The three joint surfaces are called **pad-void-pad**, **pad-joint-pad** and **continuous pad**, in every reply, report and figure. Hand keys (V1, V1C, V1R, V1B, V1CB, V1RB) stay in code and file names. The manuscript still says pad-rigid-pad and pad-pad-pad (SSoT.md §9).

| Name | What it is |
|---|---|
| pad-void-pad | CoDe v1 as built: nothing between the proximal pad and the distal pad over the PIP |
| pad-joint-pad | A fixed-axis finger with its PIP servo housing between the two pads (the 2R-DD baseline) |
| continuous pad | CoDe v1 with the pad carried across the PIP: the hypothesis. It was proposed because it should remove the places where non-ideal contact starts |

## The evidence the paper stands on (2026-12-10)

- **Scripted motions, the same on every hand**: a grasp cycle, a full-torque squeeze and pinch, a tilted hand, with cylinders, balls and angular objects (bars). Angular objects placed over the joint separate the three surfaces far more than round ones.
- **One finger's section is the unit**: the three fingers move as one with the object across them.
- **Learned policies are set aside for now.** It is not established that the RL works well, and the policy's influence was larger than the surface's. They are not cited for or against a morphology until that changes.
- **The training simulator is the main one** (MuJoCo-Warp point contact in Isaac Lab, Newton 1.6.1). Newton 1.9's hydroelastic contact is used apart from it, in standalone scenes, as a check of what a better contact model changes; the main environment is not upgraded.
- **A better morphology than the continuous pad may be looked for**, from a contact-mechanics hypothesis stated before the test, never by random search.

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

Pads (2026-12-10): like a human finger's.
- **Section**: a half-ellipse across the width, with no flat.
- **Along the finger**: the height is constant, from the proximal pad over the joint to the distal pad. A dome along the finger is the wrong direction.
- **Fingertip**: the distal pad continues round the fingertip, as in the Onshape v1 finger (the double-support linkage).
- **MCP servo housing**: no pad on it.

## Study structure

The studies are named SiT 0-5 to keep them apart from Keep in Touch's studies; their write-ups are in `docs/experimental/stay_in_touch/studies.md`.

| Study | What it is for |
|---|---|
| SiT 0 | Contact mechanics and the simulator's mathematics: why a soft-constraint simulator gets contact wrong where the interface is discontinuous |
| SiT 1 | Three joint surfaces in a planar section, four simulators, two references: whether a continuous surface removes the unrealistic contacts |
| SiT 2 | The full hand: one hand with the three joint surfaces and the same audit. Scripted motions carry it for now; independently trained policies are set aside (2026-12-10) |
| SiT 3 | Sensitivity: whether the benefit survives changes of the simulation settings, and what remains for the contact model |
| SiT 4 | Hardware: fabrication, operation over the flexion range, and the measured pad compression curve. No transfer claim |
| SiT 5 | Reach goal: sim-to-real transfer. If it is not reached, transfer is stated as future work |

## What would challenge the thesis

Each of these is pursued, not avoided: unrealistic contact mostly away from the joint; edge rounding alone sufficing; a bridge that is unnecessary or harmful; smaller time steps removing the differences; the collision representation explaining more than the geometry; less penetration only through less capability; effects specific to one simulator.

## Open decisions (2026-12-10)

Not decided; nothing above depends on them.

1. **The definition of non-ideal contact.** Proposed: a contact is ideal when the object's contact force passes through the contact interface (the pads, whose behaviour is calibrated) and each pad stays within the range its model is valid for; it is non-ideal when load goes through a surface that is not a pad, when a pad and a rigid part share the load, or when a pad is pressed past its thickness. It is measured as a share of the contact impulse, with no depth threshold.
2. **The MCP end.** The MCP servo housing stands proud of the proximal pad's face where the pad starts, on every hand, and carries the object that gets there. With no pad on the housing, whether the pad is thickened, the housing lowered, or the paper states it as what remains.
3. **The fourth contribution.** The manuscript promises independently trained policies on the full hand. Whether it becomes the scripted audit of the full hand.
4. **Hydroelastic contact's place.** Proposed: the main results stay with the training simulator's point contact, and the hydroelastic check is supporting evidence that the load path, unlike the depth, does not change with the contact model.

