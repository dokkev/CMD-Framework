# Stay in Touch — SSoT

The definitions and mathematics of the paper and what each experiment verifies, as the manuscript states them. The direction is in [north-star.md](north-star.md), which also names the manuscript commit these files follow. Locations (Sec., Eq., Fig.) refer to the manuscript.

Joint-surface names: pad-rigid-pad, pad-void-pad, pad-pad-pad. Failure kinds: off-pad, through-pad. Simulator roles: the training simulator (MuJoCo-Warp in Isaac Lab, with the contact model the policy was trained with), the stiff reference (Drake with an implicit convex contact solver), the FEM reference (a finite-element pad).

## 1. Unrealistic contact: how it is measured and counted (Sec. III)

- A simulator reports penetration through its own contact list, which is the component under question. Overlap is therefore measured independently.
- **Checker.** Every collision shape of the hand is sampled on its surface in its simulated pose and tested against the object's analytic signed distance. The deepest hand point inside the object gives the overlap and its location on the hand.
- **Allowance.** Not every overlap is an error: a real pad compresses by an amount that depends on the load, the object and the elastomer. That amount is taken from an FEM pad pressed by the same objects, for a soft silicone and a stiffer thermoplastic. Each simulated pad contact is judged against the compression the real pad would show at that contact's force.
- **Definition.** A contact is unrealistic if it overlaps a rigid part, or a pad by more than the pad would compress.
- **Count.** Per object, not per time step: whether an episode contains an unrealistic contact at all, how many separate events, and how deep each one is. A time share would reward brief, deep intrusions and penalize long, shallow ones.

## 2. The contact model (Sec. V, Eq. 1, Fig. 2)

### 2.1 Relaxation sets the depth

A soft-constraint contact settles where the constraint's reference acceleration balances the load. For a single contact the steady depth is

$$r = \frac{1-d}{d^{2}}\, d_{\max}^{2}\,\tau^{2}\zeta^{2}\,\hat{A}\,F,$$

with impedance $d$, time constant $\tau$, damping ratio $\zeta$, the approximate inverse mass $\hat A$ of the constraint, and the load $F$.

- On a compliant pad this depth resembles the pad's own compression. On a rigid part it is an error (Sec. I).
- Pad curvature does not change the depth, because the simulator keeps one contact per pair for round objects.
- A real pad stiffens with load; the training contact deepens in proportion to it (Fig. 2(a)).

### 2.2 Rigid parts cannot be made both stiff and stable

- Removing the relaxation requires $d\to1$ or a smaller $\tau$.
- The time constant is floored at two time steps; below it the integration diverges.
- With $d\to1$ the constraint loses its damping: an object pressed onto a stiffened rigid part keeps rebounding, losing contact and re-arriving deep, instead of settling.
- An implicit convex contact solver holds the same parts to micrometers; it is the stiff reference.
- Conclusion: in the training simulator a rigid part is necessarily either too soft or unstable.

### 2.3 The two failure kinds

| Kind | Definition | Depends on |
|---|---|---|
| Off-pad | An object that leaves the pads' cover meets a rigid part; the contact is wrong by construction | where the morphology exposes rigid structure |
| Through-pad | An object on a pad ends inside the rigid part behind it | how much elastomer lies between a pad's end and the rigid part behind it |

- Through-pad contact in the paper's tasks is not the load-driven sink of Eq. 1 but a pinch: a pad's end and the rigid part behind it close on the object together.
- Every rigid contact is born deep: before the constraint acts, the object moves on for about one time constant. A contact reached from a pad starts shallower than a direct hit from outside the pads, which is the worst case.
- A momentary contact loss adds an overshoot of about $(F/m)\,\Delta t^{2}$.

### 2.4 What is verified

- Eq. 1 matches single-contact presses in the training model to within a micrometer, and the audit's contacts to a median ratio of 1.00 at forces of 23 N (median) to 51 N (90th percentile). At those forces the training contact sinks 2-6 mm, on a pad or on a rigid part alike.
- Fig. 2(a): the sink of a sphere into a 4 mm pad against the contact force, for the training contact and for FEM pads of silicone and of a stiffer thermoplastic. A pad-only contact can be fitted to the stiffer pad.
- Fig. 2(b): a sphere pressed at 5 N onto a rigid bar settles 0.6 mm inside it under the training contact; a contact stiffened toward a rigid one never settles. The whole hand diverges at $d=0.9999$.
- The load-driven sink stays below a millimeter at the forces of the scripted tasks. In the pinch the training simulator lets the object sink 1.6-2.5 mm at 2-4 N, which the stiff reference never shows.
- A rigid contact starts 0.45-0.56 mm deep when the object hits it directly, against micrometers in the stiff reference. Fig. 2(c): direct hits start deepest and hand-overs from a pad shallower, both two orders of magnitude deeper than in the stiff reference.

## 3. The audit (Sec. IV, Fig. 1)

Setup.

- The policy is from prior work: it walks a 15 mm-radius cylinder along three fingers. It is audited in the simulator and contact model it was trained with.
- 64 episodes are evaluated with the checker of §1.

Results.

- All 64 episodes contain unrealistic contacts with rigid parts: about 19 separate events per episode, 2.2 mm deep at the median and 3.4 mm at the 90th percentile.
- The bars of the PIP four-bar account for almost all of them and are entered in every episode.
- The intrusions into the bars occur at 100-116° of PIP flexion, when the distal pad curls over the cylinder; the median flexion over all steps is below 40°.
- The linkage closes the gap between the pad ends in flexion, but its bars then lie on the object-facing side of the joint, outside the pads' envelope.
- Doubling the physics substeps alone keeps the contact model, the intrusions and the task. Stiffening the contact as well removes most intrusions, and the policy no longer walks the cylinder (Fig. 1(c)).
- Covering the bars with a thin elastomer sleeve, with the contact unchanged, degrades the same policy in proportion to the sleeve's thickness: 516 mm walked per episode on the original hand, 362 and 292 mm with 0.5 and 1 mm sleeves, and nothing with 2 mm. Extending the pads across the gap alone does not hinder it (530 mm).
- Conclusion: the policy depends on the bars, and task success alone does not establish that a trajectory is physically admissible.

Fig. 1 shows one episode (the cylinder's advance with its overlaps of a pad beyond its compression and of a bar), where the overlaps occur over the 64 episodes, and the two counterfactuals.

## 4. Three joint surfaces (Sec. VI, Fig. 3)

The audit locates the violations but cannot isolate their cause, since the policy changes load, speed and contact location at once. The surfaces are therefore compared in a planar section of the joint.

| Surface | What it is |
|---|---|
| Pad-rigid-pad | A revolute joint whose knuckle fills the gap flush with the pads |
| Pad-void-pad | A revolute joint with the gap its range requires, and the CFL with discrete pads, whose gap closes from 22 mm at extension to 8 mm at 60° |
| Pad-pad-pad | The CFL with a continuous 2.5 mm bridge between its pads, following the linkage's actual relative pad motion |

Setup.

- Objects: a sphere, a cylinder and a cube on its edge.
- Conditions: pressed at 1 and 5 N, moved across the joint, squeezed while the finger flexes to 60°, wrapped at 90° and hooked at 75°.
- Four simulators: Drake point contact, Drake hydroelastic contact, MuJoCo-Warp with the training contact model, and Newton's own collision pipeline.
- Two references: an FEM pad and a stiff-contact Drake reference.

Results.

- **Press (Fig. 3(b)).** The object ends in rigid structure in 10-16% of the conditions for every discrete surface and in every simulator, the FEM reference included, and never for the continuous one. The exception is the hydroelastic model, which pushes objects through the thin bridge.
- **Approach along the pads' bisector.** A disk meets rigid structure first in 27-41% of the approach lines for the revolute surfaces at extension, in 12% for the discrete CFL, and in none for the continuous surface at any flexion.
- **Force direction (Fig. 3(c)).** On the pad face all designs and simulators agree with the FEM pad. Over the joint the 90th percentile of the force-direction error ranks revolute, discrete CFL and continuous surface in that order in every simulator: 32, 7.5 and 3.0° in the training simulator, and 53, 45 and 20° under Drake's point contact. This holds for a stiff bridge; a silicone bridge sags under the object in the FEM reference, which a rigid-shaped bridge cannot represent.
- **Scripted tasks, counted per object (Fig. 3(d)).** Every pad contact of the training simulator is judged against the FEM pad's compression at that contact's force, and rigid contacts are split by whether a pad was over-compressed at the same time.

| Runs with off-pad contact | Knuckle | Revolute | Discrete CFL | Continuous | Continuous, covered |
|---|---|---|---|---|---|
| Squeeze and sweep | 75% | 46% | 75% | 21% | none (bars covered by 2 mm of elastomer) |
| Wrap and hook at 75-90° | 100% | 75% | 94% | 56% | none (bars, housings and fingertip covered) |

- These shares match how often the stiff reference's object touches rigid structure at all. Off-pad contact is geometric, and only a continuous, covering surface removes it.
- Through-pad contact is not removed: the object sinks through a pad into the rigid part behind it in 46% of the runs for the continuous surfaces, as for the revolute joint, and in 88% with 2 mm pads. Pads are over-compressed in most runs of every design.
- Through-pad contact is not explained by the load or the speed: calibrating the pads' contact to the FEM curve or quadrupling the flexion time leaves it unchanged.
- A thicker cover removes it under moderate pinch (4 mm of elastomer: none in squeeze and sweep) but not in deep wraps (56%).

## 5. Why the CFL (Sec. VII, Fig. 4)

A continuous surface over a joint must span the gap between the pads and follow their relative motion. Its realizability is decided by the articulation.

- **The gap of a fixed-axis joint.** A fixed-axis joint flexing to 120° needs a gap of about $2t\tan 60^\circ$ between pads at depth $t$ below its axis, 24 mm for 7 mm pads. The relation is cited from Keep in Touch. The alternative is a knuckle at the surface, the pad-rigid-pad surface of §4.
- **The CFL closes its own gap.** It places its pole near the pads, so the pads' ends approach each other as the finger flexes. On the prototype the gap closes from 22 mm at extension to under 1 mm at 120° (Fig. 4(a,b)); on the audited hand from 11 mm to about 1.5 mm by 60°. Fig. 4(b) compares the gap over flexion with the gap a fixed-axis joint needs for 120° with 3 mm and 7 mm pads.
- **Sag.** A bridge must keep its shape under the object, and its sag grows with the cube of its span. A silicone bridge over the prototype's 22 mm sags to the bar below at 1 N, while a stiffer one holds. A short gap therefore admits a thin bridge.
- **Following the motion (Fig. 4(c)).** From the linkage kinematics, the pad ends shorten their distance by 96% while the distal pad turns by the flexion angle, a motion that pure bending of a strip cannot follow. Modeled as an elastic strip moved by the actual linkage motion, a flat membrane reaches about 25% strain and bulges toward the object; a strip pre-folded into the joint halves the strain.

## 6. A continuous cover for the full hand (Sec. VIII, Fig. 5)

Exposure of the audited hand, from its geometry.

- At extension, objects with a radius of 3-5 mm pass through the 11 mm gap between the pads to the bars below.
- From 90° of flexion the bars come out of the pads' envelope at the fold: a disk approaching the crease meets them first on up to 28% of the approach lines at 120°.
- A bridge in the pads' plane closes the first exposure but not the second. The cover therefore has two parts: the pads are extended across the gap, and the bars are sleeved in 2 mm of elastomer. With both, no disk of 5 mm radius or more meets rigid structure first at any flexion.
- In a rigid-body simulator the extensions are two pieces, one on each phalanx, that slide past each other under the pad faces as the finger flexes. The kinematics, actuation and joint limits are unchanged.

Learned policies: placeholder.

- Fig. 5 and the paragraph that refers to it are marked as dummies. Planned there: finger-walk policies trained on the original hand, with the pads extended and with the full cover, under the same algorithm, reward and budget, compared by task performance and by the audit of §3.

## 7. The limits the manuscript states (Sec. IX)

- In deep flexion the linkage's bars leave the pads' envelope, so the cover must include them.
- Through-pad contact is a property of the contact model that a continuous surface makes shallower and rarer but does not remove. Counted per object, the continuous surface is in unrealistic contact as often as a plain revolute joint, with fewer and shallower events.
- The evidence is in simulation, with finite-element and stiff-contact references that themselves fail for some edge contacts.
- The planar section abstracts the three-dimensional joint.
- A silicone bridge only works if it keeps its shape.
- Physical contact continuity is not new. The point is that the continuity of a hand's contact interface decides which contacts a simulator must resolve, and the articulation decides whether that continuity can be built.

## 8. Open inconsistencies in the manuscript

- **Contribution 4 and the abstract** say the cover is applied to a full hand and evaluated with independently trained policies; the evaluation is a placeholder (§6).
- **Through-pad and the load.** Sec. V and Sec. VI say through-pad contact in the tasks is a pinch and not the load-driven sink; the Conclusion says an object pressed hard onto any pad sinks through it in proportion to the load.
- **Pad-pad-pad.** Sec. VI's text defines it as the CFL with a bridge and treats the covered bars as a separate case; Fig. 3's caption defines it as the CFL with a bridge and elastomer-covered bars and housings.
- **Figure files.** Fig. 2 is `figures/fig4.pdf` and Fig. 4 is `figures/fig2.pdf`.

## 9. Manuscript lags (to revise in the manuscript first)

The manuscript predates the decisions below. This file is not updated ahead of it.

- **The hand.** Sec. IV and Sec. VIII build on the audited prior-work hand, and the cover of Sec. VIII is designed for it. The SiT hand is CoDe v1; the prior hand's results stay as the audit that motivates the study (`docs/experimental/stay_in_touch/phase1_contact_benchmark.md` §20, `studies.md` SiT 2).
- **Bar sleeves.** Sec. VIII's cover sleeves the bars. In the hand set the linkage does not collide, so there are no bar sleeves (`phase1_contact_benchmark.md` §22).
- **M0, M1, M3.** Fig. 5's caption compares three pad variants of the audited hand. The hand set is V1 (pad-void-pad), V1C and V1S (pad-pad-pad) and V1R (pad-rigid-pad, a fixed-axis baseline) on CoDe v1 (`phase1_contact_benchmark.md` §22, `studies.md` SiT 2).
- **Palm pad and servo colliders.** Every hand of the set has a palm pad and servo-housing colliders; the manuscript mentions neither (`phase1_contact_benchmark.md` §22).
- **Tasks.** The manuscript plans only the finger walk for learned policies. The tasks are walk, ball rolling and Baoding (`studies.md` SiT 2d-2f).
- **Hardware.** The manuscript has no hardware section and says its evidence is in simulation. SiT 4 (fabrication, operation, the measured pad curve) and SiT 5 (transfer, a reach goal) are decided (`studies.md`, `report/SiT/decisions.md`).
- **Sensitivity.** The manuscript has no section for SiT 3, and its results are spread over Sec. IV to Sec. VI. The proposed order of the paper has a short sensitivity section (`studies.md`, SiT 3 and the proposed order).
- **Names.** The manuscript says pad-rigid-pad and pad-pad-pad. The names are pad-void-pad, pad-joint-pad and continuous pad (north-star.md, "Names").
- **Pad shape.** The manuscript's full-hand pads are the audited hand's. The pads are finger-like: a half-ellipse across the width, constant height along the finger, a pad round the fingertip, none on the MCP servo housing (north-star.md, "The hand"; `phase1_contact_benchmark.md` §33).
- **Learned policies.** Sec. VIII's evaluation with independently trained policies is set aside; the full-hand evidence is the scripted audit (`phase1_contact_benchmark.md` §31, §33, §35).
- **Definition of unrealistic contact.** §1 above defines it by overlap. That is under review: overlap measures the contact model, the load path measures the morphology (north-star.md, "Open decisions"; `phase1_contact_benchmark.md` §34, §35).
- **Story and contributions.** The manuscript is organised around the soft-constraint contact model. The direction is a hardware design paper: the space freed by contact-centric articulation carries a continuous interface that shields rigid structure; three articulations (2R-DD, 2R-remote, CFL) are compared on what a continuous interface costs mechanically; contact fidelity is the consequence, with nonphysical rigid intrusion and force direction error as primary metrics (north-star.md, "The argument", "Contact fidelity", "Contributions").
