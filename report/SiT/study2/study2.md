# SiT Study 2: Contact morphology and representation

**Status: Formal study, first milestone (2026-12-11).** Structure, protocol and evidence are consolidated; the 2 × 3
comparison is partly complete. [Formulation](formulation.md) fixes the protocol; the
[evidence inventory](evidence_inventory.md) maps every existing record and the remaining work. No winning morphology
is selected.

## 1. Question and motivation

> How does contact morphology affect how faithfully and reliably physical contact can be represented by a
> computationally inexpensive contact model?

SiT Study 1 controls where the object meets the hand. SiT Study 2 asks which physical contact interface inexpensive
point contact represents faithfully and reliably, while the interface keeps useful physical contact properties.
The design principle under test: rather than raising the contact model's complexity to suit a given morphology,
design morphologies that admit faithful, reliable and computationally efficient contact representations.

Why point contact: hydroelastic is 4–8 × slower per physics substep at 128 worlds and needs about 27 MB per world,
so a 16 GB GPU holds 128 hydroelastic worlds where point contact holds 4,096; shrinking its buffers drops contacts
silently ([E1](../experimental/numerical_benchmark.md)). RL at scale runs on point contact.

## 2. Framework: 2 × 3

| Contact model | Convex (C) | Rounded flat (F) | Sine-wave (W) |
|---|---|---|---|
| Point contact | P-C | P-F | P-W |
| Hydroelastic | H-C | H-F | H-W |

- **C, convex:** the B set's full half-ellipse across the width (4 mm at the centre, 0 at the edges), one convex hull.
- **F, rounded flat:** flat over the central 74.5% of the width, elliptical shoulders; one convex hull.
- **W, sine-wave:** V1W, a flat base at trough level and 0.8 mm crest domes on a checkerboard (λ 8 mm); a base box and
  one hull per crest.

All share the 40 × 19 mm envelope, 4 mm maximum thickness and the backing. Hydroelastic is a distributed-contact
comparison model, not physical ground truth; physical fidelity comes from coupons (formulation §8). Definitions,
controls, calibration, the experimental suite (E2.1–E2.9) and the acceptance criteria are in the formulation.

## 3. Matching the training engine and the first cross-implementation result (2026-12-11)

### 3.0 What changed

The standalone scenes of A5–A7 and the angle sweep differed from the training environment in three ways:

1. **Collision detection.** They used Newton's CollisionPipeline (`use_mujoco_contacts=False`); training uses
   MuJoCo-Warp's own collision (`use_mujoco_contacts=True`, the Isaac Lab default). The solver is MuJoCo-Warp in both.
2. **Engine version.** Newton 1.9 ships MuJoCo-Warp 4.1.0; the training environment (Newton 1.6.1) ships 3.12.0.
3. **Contact model and objects.** The scenes used kd = 2√(0.03 ke) (6 × lower than training), MuJoCo's default solimp,
   condim 3, impratio 10, 1/960 s steps, geom gap 1 mm, 20 iterations, and the sphere's inertia formula for every
   object. Training (`pad13_condim4_v1`, dumped from the running environment:
   `data/study2_training_mjw_model_V1CB.json`): kd = 2/τ, solimp (0.95, 0.99, 1 mm), condim 4 with torsional friction
   0.003 m on pads and object, impratio 1000, 1/240 s, gap 10 mm, 100 iterations, the objects' own inertia.

The scenes now take `SIT_COLLISION=mujoco|newton`, `SIT_CONTACT_MODEL=train` and `SIT_SUBSTEPS`; the point-contact
cells of the 2 × 3 matrix are run with the training engine (Isaac Lab's Python: Newton 1.6.1, MuJoCo-Warp 3.12), with
MuJoCo-Warp 4.1 and Newton collision as representative cross-checks.

**A false alarm on the way.** With free object rotation and tiny objects (cylinder R5 × 16 mm, 10 mm cube), MuJoCo-Warp
collision lost the objects on most pads; the walk task's cylinder (R15 × 70 mm) and a held indenter did not. On the
half-ellipse even a sphere rolls off when nothing holds it, which is physics. These were rig failures, not collision
failures. **Consequence for A5–A7:** those scenes also left the object's rotation free with the sphere's inertia for
every object, so part of their "tipped" and "fell through" counts on curved sections may be rig instability rather
than contact generation; their failure counts are not used as evidence until rerun with the held indenter.

### 3.0b Constrained indentation across three implementations

Held indenter (lateral position guided, orientation held), training contact model, depth from the nominal face
[mm] at 2 / 5 / 20 N, with contact counts (`sim/newton19/held_indent.py`; data `data/study2_held_indent_{mjw312,mjw41,newton}.json`).

| Pad | Object | MuJoCo-Warp 3.12 (training) | MuJoCo-Warp 4.1 | Newton collision |
|---|---|---|---|---|
| F rounded flat | sphere | 0.42 / 0.60 / 0.98 (2) | same | same |
| F | cylinder across / along | same as sphere (2) | same | 0.26 / 0.45 / 0.75 (4) |
| F | 10 mm cube, 70 mm bar | same as sphere (2) | same | 0.15 / 0.29 / 0.59 (8) |
| C half-ellipse | sphere, cylinders, cube, bar | all equal the sphere (2) | same | all equal the sphere (3–5) |
| flat box | cylinders | same as sphere (2) | same | 0.26 / 0.45 / 0.75 (4) |
| flat box | cube, bar | 0.14 / 0.29 / 0.59 (5) | same | 0.15 / 0.29 / 0.59 (8) |
| W sine-wave | sphere / cylinder across / along / cube / bar | 0.65 / 0.43 / 0.26 / 0.18 / 0.12 at 2 N (27) | same within 0.002 | within 0.01 (27–35) |

Contact counts include inactive contacts within the 10 mm gap (e.g. the backing).

Readings:

- **MuJoCo-Warp 3.12 and 4.1 agree to within 0.002 mm everywhere.** The version change does not matter here.
- **In the training engine, a convex-hull pad (C or F) gives every object the same single-point response.** A sphere,
  a cylinder, a cube and a 70 mm bar sink identically. The object-dependent response that A5/A7 credited to F exists
  only under Newton collision, which makes line and face contacts on F's flat region (4 and 8 contacts).
- **Primitive boxes keep face contact for boxes but not for cylinders** in MuJoCo-Warp; **W keeps an object-dependent
  response in all three implementations** (27–35 contacts; sphere 0.65, cylinder 0.43–0.26, cube 0.18, bar 0.12 mm at
  2 N).
- So H1 (F generalizes a single calibration better than C) does **not** hold in the training engine for this test:
  F and C are indistinguishable there. A morphology whose response is object-dependent in the training engine is W
  (and the flat primitive box for box-shaped objects). Object dependence is not yet better manipulation: whether W's
  response is the right one (against H and coupons) and whether it helps the hand hold, push and roll objects is open.

## 4. Consolidated evidence (earlier, Newton collision)

Provider for every result below: Newton collision + MuJoCo solver (point) or Newton hydroelastic, Newton 1.9
standalone, unless marked native MJWarp. Categories follow the evidence inventory.

### 3.1 Primary: static indentation and object geometry (C, F; A5, A7)

Calibrated on sphere R10, centre, 5 N, against each section's own hydroelastic; held-out loads 1–20 N, cylinder
across and along, 10 mm block.

| | P-C (half-ellipse) | P-F (rounded flat) | flat box (control) |
|---|---|---|---|
| Failed loads, calibrated stiffness (of 20) | 7 | 0 | 0 |
| Failed loads at stiffness × 0.5 / × 2 | 8 / 7 | 0 / 0 | 0 / 0 |
| Conditional RMS on valid loads, sphere / cyl. across / cyl. along / block [mm] | 0.04 / 0.06 / 0.11 / 0.64 | 0.04 / 0.03 / 0.07 / 0.10 | 0.04 / 0.07 / 0.07 / 0.10 |
| Contacts per object (sphere / cylinder / block) | 1 / 1–5 / 1–5 | 1 / 2 / 4 | 1 / 2 / 4 |
| Nominal (training) stiffness, RMS sphere / block [mm] | 3.28 / 9.08 (through-pad) | 1.96 / 0.65 | 1.96 / 0.65 |

C's failures: the sphere passes the pad at 20 N; the block meets the crown along a line, the contact is generated at
its edge 1.8 mm deep with backing contacts at 2 N, and at 10 N every contact is lost and the block falls through
pad and backing; the along-cylinder loses its contacts at 20 N. Which loads fail does not change over a fourfold
stiffness range ([A7](../experimental/geometry.md)).

The off-centre sphere column of A5/A7 is not reported here: the sphere slides along curved sections even in the
hydroelastic reference (up to 9.9 mm), so that test was not controlled.

### 3.2 Primary (partial): contact location at the centre (A6)

The RL walk policy's through-pad states reduced to a tilted cylinder (R15, 24°, 20 N). At the pad centre, P-C and P-F
both reach 4.54 mm (pad 4 mm, backing 0.54 mm), the same depth as a sphere on a flat pad at 20 N: load and stiffness,
not section, set it; H-C 1.09 mm, H-F 1.04 mm. At 2 mm from the edge the point-contact object was lost for every
section under weak orientation support, so the edge case is unresolved ([A6](../experimental/geometry.md)).

### 3.3 Primary (running): directional loading

`sim/newton19/angle_sweep.py`: load tilted 0–60° from the normal across the width or along the length, 5 and 20 N,
no lateral guide, orientation held by a large rotational inertia, per-substep records. First conditions (flat box,
sphere, 5 N): point contact creeps 0.6–1.6 mm at 15–45° and leaves the pad at 60°; hydroelastic holds within 0.1–0.3 mm
up to 60°, beyond the friction cone (tan 60° = 1.73 > 1.3), which is itself to be explained. C and F results pending.

### 3.4 Supporting: multiplicity and decomposition (Track B, C2/C2b)

- Splitting one flat surface into colliders changes point-contact depth (block 20 N 1.23 → 0.65 mm with 8 colliders),
  pushes objects sideways near internal edges, and makes a dragged block catch and tip; hydroelastic static depth is
  invariant to the split ([C2/C2b](../experimental/collision_representation.md)). This is the decomposition-only
  reference for W.
- Spherical-cap textures stiffen point contact and resemble hydroelastic at nominal stiffness, but a calibrated smooth
  pad matched as well or better; torsion showed no consistent texture advantage; some textures lost the object
  ([Track B](../experimental/texture.md)). Caveat: Track B calibrated every texture against the smooth pad's
  hydroelastic; reanalysis against each texture's own hydroelastic is pending.

### 3.5 Exploratory: sine-wave in the full hand (native MJWarp)

V1W (sine crests on a flat base, V1E envelope): objects touch 35–64 crests versus 6–12 pieces on flat or domed pads;
the default 70-contact buffer overflowed (2,392 warnings, 15 mm through-pad in 16–19% of episodes); with larger
buffers the pad maximum overlap was 1.18–3.33 mm versus 1.81–4.03 mm on the flat pad ([findings §8](../experimental/findings.md)).
W has no standalone coupon yet.

### 3.6 Supporting: computation and numerics

- Point contact per substep at 4,096 worlds (CUDA graph): flat 0.44 ms, C hull 0.50 ms, split 8 0.54 ms, cap texture
  0.73 ms; hydroelastic C hull 0.80 ms at 128 worlds; F and W not measured ([E1](../experimental/numerical_benchmark.md)).
- Static point-contact depth does not change with timestep (× 0.5–2) or iterations (10–50); seam effects change with
  timestep ([E3](../experimental/numerical_benchmark.md)).
- Point-contact depth scales with load and inversely with object mass (SiT Study 0 §3); not yet measured per morphology.

## 5. Observations so far, qualified

- **H1 (calibratability):** under Newton collision F separated objects and C did not; in the training engine
  (MuJoCo-Warp collision, 3.12 and 4.1) both hull pads collapse every object to one point (§3.0b). H1 is not supported
  in the training engine for static indentation.
- **H2 (contact generation):** C's failures are geometric (stable across stiffness) and appear where a block or
  cylinder meets the crown along a line. Whether they come from Newton's hull narrowphase, the contact reduction or
  the solver is not established; native MJWarp is untested.
- **H3 (multiplicity):** W is the only morphology whose static response stays object-dependent in all three
  implementations (§3.0b). Whether that is useful information or only added stiffness is the next question
  (calibration against H-W, wrench, directional loading).
- **H4 (trade-off):** the expected benefit of C, accommodating load from several directions, is what §3.3 tests.

## 6. Limitations and alternative explanations

- All standalone results use Newton's collision pipeline; the training environment uses native MJWarp collision.
- Hydroelastic is a model reference; it also drifts sideways under pure normal load (sphere 2.2 mm) and holds beyond
  the friction cone in the first directional runs.
- C and F are single hulls; W is a decomposition by necessity, so its numerical behaviour mixes morphology with
  representation; C2/C2b separate the latter.
- Calibration is one stiffness on one condition; other parameters (damping, impedance) are untouched.
- The flat box control and the morphologies share friction 1.3; a real TPU pad's friction depends on its texture.

## 7. Design implications (provisional)

In the training engine a single convex-hull pad, flat-topped or not, represents every object by one point; only a
surface made of several pieces (W) or a primitive box (for box-shaped objects) keeps an object-dependent response.
Under Newton collision a flat region also separates objects. Whether that holds when objects push from different directions, at the pad's
edge and at other masses, decides whether the B set's half-ellipse should change. No morphology is selected.

## 8. Closure

The ordered list of remaining experiments is in [evidence_inventory.md §3](evidence_inventory.md): the W coupon and
its static, object and directional tests first; then contact location with the lateral position held, mass,
transient, rolling/sliding, torsion and cost for C, F, W; the native MJWarp cross-check; the Track B reanalysis; and
the physical coupons.

## 9. Stability criteria from controlled experiments

Numerical instability is judged first where the physical response is known, not in RL trajectories. Each experiment
of formulation §4 states its expected response, measures the SiT Study 0 §9 quantities per physics substep,
diagnoses anomalies with the physical reference and timestep sensitivity, compares morphologies, and fixes the
criteria SiT Study 3 uses. Thresholds are set from this evidence and frozen before the final RL comparison.

Studies 2 and 3 iterate: a failure SiT Study 3 discovers is reproduced in a minimal scene here, diagnosed,
redesigned where justified, and validated again in SiT Study 3 on separate trajectories (see
[SiT Study 3](../study3/study3.md)). SiT Study 2 does not include RL training, full-hand manipulation or policy
transfer.
