# SiT Study 2 formulation — Contact morphology and representation

2026-12-11. Formal protocol for [SiT Study 2](study2.md). It fixes the variables, controls, calibration, measurands
and acceptance criteria before the remaining experiments; it does not pre-register numerical thresholds, which are
set from the controlled experiments (§6) and frozen before the final SiT Study 3 comparison. Direction:
[North Star](../../../paper-iros/north-star.md). Mechanics and measurands: [SiT Study 0](../study0/study0.md).

## Research question

How does contact morphology affect how faithfully and reliably physical contact can be represented by a
computationally inexpensive contact model?

The aim is not the most accurate contact model. It is the physical contact interfaces that inexpensive point
contact represents faithfully and reliably, while they keep useful physical contact properties.

## 1. Factors

### Factor A — Contact morphology

All three share the pad envelope (40 mm long, 19 mm wide), the maximum thickness 4 mm, the rigid backing and the
mounting. What differs is the morphology itself (section, local thickness, surface area, number of features); these
are documented, not equalized.

| Code | Morphology | Implementation | Section across the width | Design hypothesis |
|---|---|---|---|---|
| C | Convex | B set, `PadProfile(ellipse_mm=4, across_width=True)` | full half-ellipse, 4 mm at the centre to 0 at the edges, no flat; extruded along the length | contact from diverse directions is accommodated |
| F | Rounded flat | `PadProfile(ellipse_mm=6, across_width=True)` | min(4 mm, 6 mm·√(1−(y/9.5 mm)²)): flat over the central 74.5% of the width (14.2 mm), elliptical shoulders to 0 at the edges | a broad flat region with rounded transitions gives reliable, transferable sparse contact |
| W | Sine-wave | V1W, `make_v1_hand.wave` (λ 8 mm, amplitude 0.4 mm) with the crest profile of `finger_walk/env_cfg.py` | flat base at trough level (3.2 mm) and a checkerboard of 0.8 mm crest domes on cells of at most 4 × 4 mm fitted to the pad (crest tops at 4 mm) | distributed features give several spatially separated contacts |

Collision representation, recorded with every result:

| Code | Point contact | Hydroelastic |
|---|---|---|
| C | one convex hull (`contact_interface.pad_mesh`) | same hull with an SDF (64, narrow band ±6 mm) |
| F | one convex hull | same hull with an SDF |
| W | base box (3.2 mm) + one convex dome hull per crest, 25 crests on 10 × 5 cells of 4.0 × 3.8 mm (`sim/newton19/wave_pad.py`, the full hand's generator and crest profile) | the same pieces, one SDF each (crest SDF resolution 32) |

W's collider surface deviates from the intended face 2a max(0, sin sin) on the fitted cells by RMS 0.043 mm (max 0.17 mm); its top is at the nominal face (0 mm) and its troughs 0.8 mm below. The pad centre lies on a cell corner (trough level), as in the hand. Depths on W are measured from the nominal face for both P and H. C and F are single convex pieces; W is a decomposition by necessity (the troughs cannot be hollow in a convex
collider). Numerical effects of W's decomposition are separated from its physical morphology using C2/C2b (split
flat boxes) as the reference for decomposition alone.

### Factor B — Contact model

- **Point contact (P):** Newton CollisionPipeline + SolverMuJoCo (`use_mujoco_contacts=False`), MuJoCo Newton solver,
  elliptic cone. The model intended for RL training.
- **Hydroelastic (H):** Newton HydroelasticSDF, pad kh 1e9 Pa/m, object and backing 1e11 Pa/m. A distributed-contact
  comparison model, **not physical ground truth**.

### Matrix

| Contact model | C | F | W |
|---|---|---|---|
| Point | P-C | P-F | P-W |
| Hydroelastic | H-C | H-F | H-W |

A flat box pad is kept as a control where earlier data use it (A5/A7, angle sweep), not as a fourth morphology.

### Collision provider

Every result names its provider: native MJWarp collision (the training environment, Isaac Lab / Newton 1.6.1),
Newton collision with the MuJoCo solver (the standalone scenes, Newton 1.9), or Newton hydroelastic generation.
Newton-specific collision behaviour is not generalized to native MJWarp; representative failures are cross-checked
in native MJWarp (§7).

### Environments and comparisons

| | Newton 1.6.1 (training environment) | Newton 1.9 |
|---|---|---|
| MuJoCo-Warp point contact (MuJoCo-Warp collision, training contact model) | Training-engine check on representative conditions (MuJoCo-Warp 3.12) | **Primary** (MuJoCo-Warp 4.1) |
| Newton point contact (Newton collision, MuJoCo-Warp solver) | not used | Collision-provider sensitivity |
| Newton hydroelastic | excluded (wrong results in this environment) | **Primary reference** |

The primary comparison P4.1 vs H4.1 runs in one version, one process and one scene, so a difference is a contact-model
difference. P4.1 stands in for the training engine where the version check covers the condition; representative
conditions of each experiment are repeated in MuJoCo-Warp 3.12 (2026-12-11 decision: the P–H comparison needs both
models in one version, and hydroelastic runs only in Newton 1.9).

Each pair answers one question:

- **P3.12 vs P4.1:** version dependence.
- **P4.1 vs H4.1:** contact model within one version.
- **MuJoCo-Warp point vs Newton point:** dependence on the collision-generation implementation.
- **P3.12 vs H4.1:** representation fidelity in the actual training environment.

Version equivalence is established **only for static indentation with a held indenter**: point contact in MuJoCo-Warp
3.12 and 4.1 agrees within 0.002 mm in every tested case ([study2.md §3.0b](study2.md)). Dynamic contact, friction,
wrench and contact transitions are not yet shown to match. P3.12 vs H4.1 differences are therefore read as contact
model differences only where the version check covers the condition.

| Experiment | Repeat across versions |
|---|---|
| Static indentation | done, within 0.002 mm |
| Directional loading | representative conditions |
| Rolling / sliding | representative conditions |
| Torsional wrench | representative conditions |
| Full parameter sweeps | not needed |

For each experiment the check is whether the main conclusion holds in both versions, not a full replication.

### Multi-CCD

`enable_multiccd` is a fourth configuration variable (`SIT_MULTICCD=0|1` in the standalone scenes; Isaac Lab
`MJWarpSolverCfg.enable_multiccd`, default False in the training environment). Results name their setting; the
effective flag is read back from the converted model. When comparing ON and OFF, nothing else changes (timestep,
friction, stiffness, damping, gap, iterations). Findings are classed as **configuration-dependent** (changed
substantially by the setting) or **robust** (hold under both, or under the selected training configuration).

### Three design variables

Contact model (point, hydroelastic), collision algorithm (MuJoCo-Warp, Newton) and physical morphology (C, F, W) are
separate design variables, and a result is attributed to one only when the others are controlled. Example: the
rounded flat's object-dependent response in A5/A7 depended on Newton's collision algorithm and disappears in
MuJoCo-Warp collision, while W's object-dependent response appeared in all three point-contact implementations.

## 2. Controls

Matched across the six configurations: pad envelope and maximum thickness; backing geometry and mounting; object
geometry, mass (30 g) and inertia; friction (pad 1.3, others 0.5; MuJoCo resolves the pair as the maximum, 1.3);
external loads, load directions and commanded motions; initial and boundary conditions; dt 1/240 s with 4
substeps; observation per physics substep; hardware (RTX 4070 Ti SUPER 16 GB).

Loads are external forces on a fixed-mass object, not object weight (point-contact depth scales with 1/mass, SiT
Study 0 §3), except in the mass experiment.

Fixtures:

- **Constrained indentation:** the indenter's lateral position is held (stiff guide), its normal translation is
  free. Answers: force–deformation and calibration.
- **Free-object retention:** no lateral guide; the object's orientation is held by a large rotational inertia
  (so the solver itself treats rotation as blocked; resetting it after each step discards the friction impulse);
  translation is free and only contact resists the tangential load. Answers: retention, sliding, force direction.
  A guide spring must never carry the applied tangential load.

## 3. Calibration

- **Nominal:** the training contact parameters (ke 6.9e3 effective, no morphology-specific change).
- **Calibrated:** one stiffness per configuration, fitted on the reference condition sphere R10, centre, 5 N, to the
  same morphology's hydroelastic depth (5 iterations), then frozen. W is calibrated against H-W, not the smooth
  pad's hydroelastic.
- **Held out:** loads 1–20 N, cylinder (across, along), block, off-centre and edge locations, load angles, masses.
- **Sensitivity:** the calibrated stiffness × 0.5 and × 2; and the timestep (× 0.5, × 2) where a dynamic result is
  claimed. A failure present across this range is not a calibration problem.
- No tuning per object, load, direction or location.

## 4. Experimental suite

Representative conditions, not a full Cartesian product. E2.1–E2.8 are the primary suite; E2.7b–E2.8c are the remaining stability-criteria experiments (SiT Study 0 §9), run once the primary suite shows which morphologies need them.

| Experiment | Variables | Fixture | Primary observations |
|---|---|---|---|
| E2.1 Static indentation | 1, 2, 5, 10, 20 N | constrained | force–deformation, equilibrium |
| E2.2 Object geometry | sphere R10, cylinder R5 across/along, 10 mm block | constrained | calibration generalization, contact representation |
| E2.3 Directional loading | 0, 15, 30, 45, 60° across the width and along the length; 5, 20 N | free | retention, sliding, force direction, wrench |
| E2.4 Contact location | centre, 6 mm off-centre, 2 mm from the edge | constrained (lateral position held) | contact generation, local thickness |
| E2.5 Mass | 10, 30, 100 g at matched external load | constrained | mass-dependent numerical compliance |
| E2.6 Transient | step load; approach at 0.1, 0.3 m/s | constrained | overshoot, settling, instability |
| E2.7 Rolling and sliding | constant-velocity drag and roll across and along | free normal, driven tangential | continuity, chatter, force fluctuation |
| E2.8 Torsion | torque ramp about the normal | constrained | resistance moment, contact wrench |
| E2.7b Seam traversal | W's crest boundaries and split colliders (C2/C2b reference) | free normal, driven tangential | contact loss, artificial force spikes |
| E2.8b Opposing contacts | the object squeezed between two pads of the same morphology | constrained | multi-contact instability |
| E2.8c Moving articulation | contact across a pad whose collider moves (bridge/pad seam, C5) | driven joint | stability of a moving contact interface |
| E2.9 Computation | 1, 128, 1024, 4096 worlds, CUDA graph | — | step time, throughput, memory, contacts, buffer use |

## 5. Measurands

### R1 — Fidelity and calibration generalization

Force–deformation; held-out error after calibration; resultant contact force and wrench (from the object's
momentum balance, F_c = m dv/dt − F_applied − m g, exact in window means); contact location and force-weighted
normal; sensitivity to object, mass, load, location. Model-to-model agreement (P vs H) is reported separately from
physical accuracy (coupons, §8).

Conditional errors (RMS over valid comparisons) are always reported with their failure counts and denominators;
failures are never silently excluded.

### R2 — Reliability and numerical stability

The measurands of SiT Study 0 §9, per physics substep: contact generation failure (no contact while loaded; object
passing the pad or the backing), excessive penetration (pad overlap over local thickness, backing contact), force
fluctuation in settled loading, contact chatter, unintended contact loss, force and velocity spikes, divergence.

Outcome classes per run: held, left the pad (slid off), fell through, diverged (non-finite), tipped.

A contact count change, a force spike or object motion is not a failure by itself. Each experiment first states
its physically expected response (e.g. a flat face holds an object for tan θ < 1.3, θ < 52°); a deviation is
called a numerical artifact only when it is absent from the physical reference, changes with timestep or solver
settings at fixed physics, or contradicts the expected response.

### R3 — Computation

Physics-step time and throughput (CUDA graph), GPU memory, active contacts and constraint rows, buffer utilization
and overflow, the largest tested parallelization. A configuration that gains throughput by dropping contacts is
not an improvement (E1: shrunken hydroelastic buffers drop contacts silently). Isolated-scene throughput is not RL
training throughput.

## 5b. Robot-facing results

Study 2 is reported in hand terms, with contact-level data as the explanation:

- **Object discrimination:** does the simulated pad respond differently to a sphere, a cylinder, a cube and a bar
  pressed with the same force, as a real pad does (E2.1–E2.2)?
- **Holding under a sideways push:** does a pressed object stay where it is, creep or slip at the push angles a real
  pad would hold (E2.3)?
- **Contact near the pad's edge:** does an object pressed near the edge stay on the pad or pass through it (E2.4)?
- **Rolling and twisting an object on the pad:** smooth, or catching and jumping (E2.7–E2.8)?
- **Cost to the robot learner:** how many hands fit on one GPU, and does the surface overflow contact buffers (E2.9)?

The practical question these answer is the SiT README's: should a hand use a convex, rounded-flat or wave pad, under
what conditions, and why. An object-dependent response, more contacts or hydroelastic agreement is not by itself
better manipulation; it counts only through these hand-level outcomes and, for fidelity, against a physical reference.

## 6. Analysis: morphology × contact model

- Does morphology change P more than H (interaction)?
- Which morphologies admit transferable point-contact calibration?
- Do failures persist across the calibration and timestep sensitivity range?
- Does contact multiplicity (W) add useful information (wrench, retention, force direction) or only stiffness and
  cost?
- Do numerical gains cost physical contact utility (e.g. retention under directional load)?

The P–H discrepancy is analysed per morphology; contact-level records (location, normal, force, penetration,
active constraints) explain differences, not aggregates alone.

## 7. Hypotheses and acceptance

| Hypothesis | Supported if | Rejected if |
|---|---|---|
| H1 Morphology-dependent calibratability: F generalizes a single calibration better than C | F's held-out error and failure count stay below C's across objects, load angle, location and mass, in both providers | the advantage disappears under directional loading, off-centre/edge contact or mass changes, or in native MJWarp |
| H2 Geometry-dependent contact generation | C's failures reproduce with substep logging, persist across the stiffness and timestep range, and are traced to collision detection, resolution or their interaction | they vanish with a provider change or a solver setting at fixed physics (then they are implementation issues, not design principles) |
| H3 Multiplicity is useful | W improves retention, force direction or wrench over F beyond what the same constraint count gives a split flat pad (C2/C2b) | W only stiffens the response and raises cost (Track B pattern) |
| H4 Utility vs compatibility trade-off | C retains objects better under directional load while F is easier to represent, or W adds information at measurable cost | no morphology shows a utility advantage the others lack |

The thresholds that classify numerical artifacts are fixed from E2.1–E2.8 and frozen before SiT Study 3.

## 8. Physical validation

Coupons of C, F and W (TPU, same envelope and backing): normal force–deformation; directional loading; contact
location; wrench or dynamic response where feasible. Fit point contact on one condition, test held-out conditions
against the coupon. Physical-fidelity claims are made only for morphologies with a coupon reference. The scope
follows the final claims; not every simulated condition is measured.

Out of scope: VBD or other solvers in the primary matrix; RL training; full-hand manipulation; sim-to-real policy
transfer.

## 9. Working perspective (2026-12-11): contact morphology–contact model co-design

(Refocused the same day: Study 2's question stays representation — R1 geometry, R2 mechanics, R3 time, report §0. The co-design view below is a working perspective for choosing baselines, not a contribution; model-side tuning (multi-CCD, a cheaper hydroelastic) is the fair baseline a morphology change must beat.)

The physical contact interface θ and its computational representation φ are both design variables. Question: how
should θ and φ be chosen together so that learned manipulation is computationally efficient, physically faithful and
reliable? This extends Study 2; Study 3 decides what matters for manipulation. No separate study.

**Design spaces (kept apart in the SSoT).** θ — physical, `design/core/contact_surface` `PadGeometry` (curvature,
thickness, feature pitch, feature radius, relief, arrangement) and material. φ — computational, `CollisionSpec` (hull,
hull array, primitive array, split) and `sim/scenes/physics.py` plus engine settings (point / hydroelastic, multi-CCD,
SDF resolution and band, hydroelastic contact reduction, contact stiffness and damping, friction formulation, collision
frequency, time step, solver). A change in numerical contact stiffness is never a change in material stiffness.

**Hypothesis (to test, not assumed).** A structured surface (W, bump) may discretize contact in hardware: its
features produce distributed contacts that cheap point contact can represent, in place of numerical discretization of
a smooth surface (multi-CCD, hydroelastic pressure quadrature). W is not taken as equivalent to coarse hydroelastic
contact: its feature forces are not pressure quadrature weights and its mechanics differ from a smooth surface's.

**Tracks.**
- A — hydroelastic baseline: profile the cost by stage (broad phase, SDF/contact-surface generation, reduction,
  solver, memory, host overhead) before tuning; sweep the supported settings (Newton: SDF resolution, voxel size,
  narrow band, contact reduction, substeps, solver iterations, buffers; Drake: mesh resolution) with geometry and
  pressure parameters fixed; accept a configuration only without truncation, overflow, missed contact, excess
  penetration, divergence or lost wrench information; build an accuracy–cost frontier (reference, balanced, cheapest
  acceptable), allowing for Newton's run-to-run spread (≈ 0.05 mm).
- B — hardware-induced discretization: C, F (point, multi-CCD off/on), flat, split4 (decomposition control), W, bump,
  and fine / coarse hydroelastic for each. Contact wrench, not only depth: net normal and tangential force, restoring
  moment against tilt, torsion, centre of pressure and its motion, force-bearing contact distribution, effective
  stiffness, transition continuity; moments from distributed forces kept apart from torsional friction. Three
  experiments first: force–displacement, restoring moment against tilt (controlled pose sweep), contact transitions at
  Study 3's speeds and loads. Feature pitch/radius variations only if these support the hypothesis, separating
  discretization from aggregate stiffness.
- C — meeting point: smooth + fine hydro, smooth + coarse hydro, smooth + multi-CCD point, structured + point,
  structured + coarse hydro.

**Two comparisons, never mixed.** Representation fidelity: each φ against the best reference for the same θ.
Manipulation utility: different θ under the same manipulation requirement. Matching another morphology's response is
not simulating one's own accurately.

**Evidence levels.** (1) agreement between representations, (2) between independent implementations (Newton, Drake),
(3) with physical contact. Hydroelastic is a provisional reference for C and F (Newton–Drake agree, S2-26), unsettled
for W and bump. One calibration protocol, held-out conditions.

**Common record per (θ, φ).** Physical fidelity (force, displacement, wrench errors), dynamic reliability (support
loss, excess overlap, instability), cost (time per step, throughput), memory (peak, safe batch), manipulation utility
(scripted task), learning relevance (policy behaviour, failure modes), manufacturability. No weighted score: Pareto
dominance only.

**Outcomes, all valid.** Coarse hydro suffices; structured point contact suffices; smooth multi-CCD suffices; structured
+ coarse hydro is best; no configuration keeps every property (a trade-off to characterise); physical tests contradict
the numerical agreement.

**Relevance test.** Every substantial experiment answers at least one of: can this interface be simulated more
efficiently; does this model keep the mechanics manipulation needs; does the morphology reduce the model complexity
needed; does the combination make learning-based manipulation more feasible.

## 10. Analytical-first stages (2026-12-11)

Study 2's question stays: how should the physical interface be designed so that inexpensive contact represents the
mechanics manipulation needs? The simulator becomes the validation tool. Internal stages (numbering of the study
unchanged):

- **2A Continuous reference.** Unilateral Winkler foundation p = k_a [delta]_+ on the SSoT face; wrench F, M by
  integration; preload equilibrium by root finding; closed forms for flat, cylindrical, spherical indenters as unit
  tests. An analytical reference under stated assumptions, not physical ground truth.
- **2B Ideal discrete representation.** Independent normal springs; K = sum k b b^T; Schur reduction at fixed
  preload = stiffness-weighted spatial covariance; equal total stiffness when comparing locations; quadrature view
  (zeroth/first/second moments), with the positive part moving the support.
- **2C Wrench capability.** Response (wrench generated by a displacement) vs capability (wrenches admissible under
  unilateral contact and friction at a preload): static LP/SOCP; tangential, bending, torsional capacity, coupled
  sections; distributed-force moments vs explicit torsional constraints.
- **2D Morphology.** C, F, W, bump, flat, split-flat from the SSoT: continuous response, morphology-constrained discrete
  sets; ideal vs morphology-constrained vs implementation-constrained representation, their gaps the result.
- **2E Collision queries.** The contacts the pipeline actually generates, compared with 2A–2D; force resolution
  separated (Study 0's A, R).
- **2F Targeted validation.** Quasi-static then dynamic, only for analytical predictions or a named open question.

Baseline hierarchy: analytical continuous → ideal sparse → morphology-constrained → hydroelastic (independent
distributed comparison) → MuJoCo/MJWarp point (the target implementation) → physical coupon. Suspended: large RL,
broad parameter sweeps, hydroelastic performance optimisation, unstructured morphology sweeps, general sliding
investigation. Record: [analysis.md](analysis.md).
