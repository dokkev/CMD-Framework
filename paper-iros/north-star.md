# Stay in Touch — North Star

These files follow the manuscript (`../Stay-in-Touch-IROS2027`, commit `7a20668`). How the manuscript is written is in [writing-rules.md](writing-rules.md).
Content that is not in the paper lives in `report/SiT/` (the hypothesis register, the decision log, the research charter, the first penetration specification) and in `docs/experimental/stay_in_touch/` (the experiment write-ups).

This file gives the direction the paper pursues. The mathematics and what each experiment verifies are in [SSoT.md](SSoT.md).

## In one sentence

We exploit the space freed by contact-centric articulation to construct a continuous contact interface that shields rigid finger structures from objects, reducing their exposure to numerical contact errors.

The design philosophy behind it: the mechanism inside a finger may be complex; the object does not have to experience that complexity.

## The argument (2026-12-10)

Stay in Touch is a hardware design paper. Its chain:

| Step | Claim |
|---|---|
| Premise | A hand acts on an object through its contact surface |
| Problem | Existing joint structures limit the space the contact surface should occupy |
| Insight | Separating the actuator from the joint, and the joint's centre of rotation from the joint's place, gives a contact structure both space and kinematic freedom |
| Design | The empty space of the CFL is used for a compliant interface |
| Consequence | The object has fewer chances to reach rigid structure that the simulator represents inaccurately |

- **Two things are kept apart: remote actuation frees the space; polycentric articulation makes the space usable.** A remote-actuated revolute joint (belt) also frees the space, and Keep in Touch already uses it as a baseline. Three articulations are therefore compared: the direct-drive revolute joint (2R-DD), the remote-actuated revolute joint (2R-remote) and the CFL.
- **Keep in Touch freed the space; Stay in Touch shows what the space is for.**
- **The cause and the result are different measures.** Exposed rigid geometry (a physical design problem) leads to off-pad contact (geometric exposure to numerical error), which leads to nonphysical penetration and erroneous contact forces (a simulation fidelity problem). The paper changes the first by physical design and measures how much the last improves. The final message is never only that the object stays on the pad.

## The problem

- Reinforcement learning in simulation treats the hand's geometry as a fixed input and closes the reality gap from the simulator side: contact models, time steps, randomization, filtering of episodes with interpenetration.
- The hand's collision geometry is whatever the mechanism leaves exposed: pads on links, the gap a joint needs to flex, and the housings and bars around that gap.
- Task success does not check whether a trajectory was physically admissible. A policy can succeed through contacts that no physical hand produces.
- A simulator must handle every geometry it is given, but a designer chooses the geometry.

## The question

Can a physically realizable contact morphology remove the contacts a simulator gets wrong, without changing the hand's kinematics, the simulator or the learning algorithm, and without making the manipulation less useful? And what does a continuous interface cost mechanically on each articulation?

## Contact fidelity (2026-12-10)

The paper's measure is contact fidelity, not stability: a simulation can be numerically stable and physically wrong, and a contact that switches surface is not wrong by itself (real objects change contact points, and force directions change at real edges).

| Priority | Metric | What it evaluates |
|---|---|---|
| Primary | Nonphysical rigid intrusion | A contact that is impossible in reality |
| Primary | Contact force direction error | A force transmitted wrongly |
| Secondary | Off-pad contact | Exposure to numerically fragile contact |
| Secondary | Through-pad contact | The error that remains through the cover |
| Secondary | Parameter sensitivity | Numerical robustness |

- Off-pad contact is close to the cause; nonphysical rigid intrusion is close to the result.
- **What "good for sim-to-real" means here**: fewer contacts in the simulation that cannot happen in reality, and the morphology that produces them identified. It is not shown by the simulated and the real state being similar (trajectory repeatability, a state error against hardware); the evidence can be complete in simulation.
- **A pad is meant to be pressed in.** A round pad deforms under load, so a pad's overlap is judged against the pad's own thickness where the object presses, not against a constant.
- **Depth alone measures the contact model**: with a contact model that tells rigid from compliant, the overlap with rigid parts all but vanishes on every surface. Rigid intrusion is therefore stated for the training simulator, against a reference, and next to the measures of where the load goes.

## Names (2026-12-10)

The three joint surfaces are called **pad-void-pad**, **pad-joint-pad** and **continuous pad**, in every reply, report and figure. Hand keys (V1, V1C, V1R, V1B, V1CB, V1RB) stay in code and file names. The manuscript still says pad-rigid-pad and pad-pad-pad (SSoT.md §9).

| Name | What it is |
|---|---|
| pad-void-pad | CoDe v1 as built: nothing between the proximal pad and the distal pad over the PIP |
| pad-joint-pad | A fixed-axis finger with its PIP servo housing between the two pads (the 2R-DD baseline) |
| continuous pad | CoDe v1 with the pad carried across the PIP: the hypothesis. It was proposed because it should remove the places where non-ideal contact starts |

The articulations are named apart from the surfaces: 2R-DD (direct-drive revolute), 2R-remote (remote-actuated revolute, belt), CFL. The pad-joint-pad surface so far is the 2R-DD finger's; a 2R-remote finger is not in the simulated hand set yet.

## The evidence the paper stands on (2026-12-10)

- **Scripted motions, the same on every hand**: a grasp cycle, a full-torque squeeze and pinch, a tilted hand, with cylinders, balls and angular objects (bars). Angular objects placed over the joint separate the three surfaces far more than round ones.
- **One finger's section is the unit**: the three fingers move as one with the object across them.
- **Learned policies have two roles and no other.** (i) Motivation: the existing policy of the audited prior hand, run zero-shot on that hand with its contact interface modified, walks 516 mm on the original hand, 530 mm with pad extensions only, and 362, 292 and -13 mm with 0.5, 1 and 2 mm bar covers. It shows how sensitive an existing policy is to the contact geometry and that it may have relied on rigid intrusion; it is not evidence that a continuous pad manipulates better, and the failure may also come from the changed shape and friction, which is said. (ii) Newly trained policies only check that manipulation capability is kept. The hardware contribution does not rest on RL results, and the comparisons of policies across the hand set stay set aside (the policy's influence was larger than the surface's).
- **The training simulator is the main one** (MuJoCo-Warp point contact in Isaac Lab, Newton 1.6.1). Newton 1.9's hydroelastic contact is used apart from it, in standalone scenes, as a check of what a better contact model changes; the main environment is not upgraded.
- **A better morphology than the continuous pad may be looked for**, from a contact-mechanics hypothesis stated before the test, never by random search.

## The philosophy

- Keep the hand fixed and redesign the contact: same hand, same simulator, same learning algorithm, different contact surface.
- Do not solve difficult contacts in the solver. Design them out.
- A more complex mechanism can produce simpler contacts. Continuity comes from the kinematics; compliance is used only where it is necessary.
- Design contacts for learning, not merely for manipulation.
- The mechanism inside a finger may be complex. The object does not have to experience that complexity.

## Contributions

As the manuscript states them (Sec. I):

1. **An audit.** A learned dexterous policy is audited with a simulator-independent checker; every episode passes through rigid hand parts, located at the joint.
2. **An analysis of the soft-constraint contact model.** It ties these contacts to discontinuities of the contact interface: an object leaving the pads (off-pad), rigid contacts that start deep, and an object sinking through a pad under load.
3. **A comparison of three joint surfaces.** Pad-rigid-pad, pad-void-pad and pad-pad-pad are compared in four simulators against finite-element and stiff-contact references; only the continuous surface removes off-pad contact, and the CFL, unlike a fixed axis, makes it realizable.
4. **A continuous joint cover for a full hand,** evaluated with independently trained policies. The evaluation is a placeholder in the manuscript (SSoT.md §6).

Where they are going (2026-12-10; the manuscript is not changed yet, SSoT.md §9):

- Items 1 and 2 stay as the motivation and the analysis.
- **New: the mechanical realizability of a continuous interface, compared across the three articulations** (2R-DD, 2R-remote, CFL) at the same finger length, pad thickness, mounting depth, material and target range of motion. Metrics: maximum achievable flexion (range lost to the continuous pad), maximum bridge strain (material deformation the motion needs), parasitic articulation torque (the pad's added load on the actuator), object-accessible rigid surface, and normal contact stiffness (whether the bridge works as a contact surface). Two comparisons matter: at the same range of motion, which structure realizes the interface with less strain and resistance; under the same constraint on the compliant structure, which keeps more range. A revolute joint is allowed a properly optimized compliant cover.
- Item 3 becomes the contact fidelity of the three joint surfaces; item 4's learned policies become a check of capability.

## What is not claimed

- That a revolute joint cannot carry a continuous pad. What is shown is the relative design cost under the same packaging and mechanical requirements.

- No novelty of rounded collision geometry, continuous skins, the CFL, penetration detection, policies exploiting simulators, or of morphology affecting simulation fidelity in general. No first-ever claims. The manuscript says that physical contact continuity is not new.
- No new hand, simulator, contact solver or learning algorithm, and no optimization of the bridge.
- No real-world claim without hardware data. Without SiT 5 the paper claims simulation fidelity and realizability, not transfer.
- Continuity does not remove through-pad contact; it is a property of the contact model and the manuscript states it as a limit.

## Relation to Keep in Touch

Keep in Touch (RSS 2027, `paper-rss/`, submitted manuscript `de2f6c0`) is a separate paper with its own manuscript and claims. The two find different scientific value in the same CFL and are never mixed.

| | Keep in Touch | Stay in Touch |
|---|---|---|
| Research problem | The disturbance an interface redesign causes to manipulation | The error a contact morphology causes in simulation |
| What is designed | The articulation | The continuous contact interface |
| Core principle | Contact motion preservation | Concealment of rigid structure |
| Role of the freed space | Accommodating various pads | Accommodating a compliant bridge |
| Main evaluation | Interface effect distortion | Contact fidelity |
| Use of policies | The same policy is reused | Trained per morphology, or an existing policy audited |

- Keep in Touch already claims: the palmar space freed by an off-joint servo, pad clearance improved by pole placement, the accommodation of a thick interface, and policy reuse through contact motion preservation. Stay in Touch cites these and does not claim remote actuation or the CFL's smaller gap as new.
- The CFL is an enabling mechanism here, not a contribution. Keep in Touch's gap equation is not repeated as a result.
- New here: the comparison of what a continuous interface costs mechanically, and its consequence for contact fidelity.
- Keep in Touch's walking policy and hand appear only as the audited prior work.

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

1. **The MCP end.** The MCP servo housing stands proud of the proximal pad's face where the pad starts, on every hand, and carries the object that gets there. With no pad on the housing, whether the pad is thickened, the housing lowered, or the paper states it as what remains. Concealment is claimed for the joint until this is settled.
2. **The reference for the two primary metrics.** Nonphysical rigid intrusion and force direction error need a reference on the corrected hands (finger-like pads). Candidates: the FEM pad and the stiff reference of the planar section study, or Newton 1.9's hydroelastic contact after calibration.
3. **Hydroelastic contact's place.** Proposed: the main results stay with the training simulator's point contact; the hydroelastic check is supporting evidence that where the load goes does not change with the contact model while the depth does.
