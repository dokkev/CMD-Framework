# SiT Study 2 — working report (experimental)

The working record of SiT Study 2: readings, cycles, superseded interpretations and plans. Only established results
are in [study2/study2.md](../study2/study2.md). Moved here 2026-12-11.

Paper framing (user, 2026-12-11): the analytical results are Study 0's foundation (§7b, half to one page, three
messages: normal compliance is not enough; contact locations decide the representable wrench; a nominally exact
representation fails when the contact region changes); derivations and quadrature analysis go to supplementary material.
The central figure shows real morphologies, their generated contact distributions and the resulting wrench response.

# (former report) SiT Study 2: Contact morphology and representation

**Status: Formal study, refocused on representation (2026-12-11; §0).** Structure, protocol and evidence are consolidated; the 2 × 3
comparison is partly complete. [Formulation](../study2/formulation.md) fixes the protocol; the
[evidence inventory](study2_evidence_inventory.md) maps every existing record and the remaining work. No winning morphology
is selected.

## 0. What the pad lets the solver represent (representation view, 2026-12-11)

**Question.** When a physical pad is represented by inexpensive point contact, what contact information is
preserved, lost or distorted, and how does the pad's morphology change that? Three aspects: R1 geometry (which
contacts the solver receives), R2 mechanics (which forces and moments they can carry), R3 time (whether that holds as
the object moves). Study 0's formulation is the explanation layer: the pipeline turns the pad into a contact set
{(g_i, p_i, n_i, r_i)}; each force-bearing contact is a row of J with a translational part n_i and a rotational part
(p_i - o) x n_i; the solver resolves f from A = J M^-1 J^T, the regulariser R and a_ref. Morphology changes the
contact set; contact-generation settings (multi-CCD, collider decomposition) change it without changing the pad;
contact parameters change how it is resolved.

**R1 — Geometry (S2-31, Figure 1; earlier S2-15).** With multi-CCD off, C and F give a ball, a cylinder and a cube
the same single contact at the same place and the same depth (0.44 mm at 5 N): the solver cannot tell them apart.
Multi-CCD on gives the cylinder two contacts and the cube four at its edges (F: 0.29, 0.16 mm). On C the cylinder's
two contacts are 0.3 mm apart, so the extra row adds almost no lever arm. W and bump separate objects with multi-CCD
off: 4–6 (W) and 2–10 (bump) contacts on distinct features, depths 0.27–0.85 mm; on W the ball reaches the base between
crests. Mechanism (Study 0 §2): for a held object A is rank one in the normal rows, so the per-row compliance
R adds up in parallel and depth falls roughly as 1/N_c (cube: 1 contact 0.44 mm, 4 contacts 0.16 mm; d(r) makes it
less than 1/4). The object dependence that multi-CCD restores is this numerical effect, not contact area; it agrees
with the hydroelastic trend for C and F (S2-20, S2-26) but the cause differs.

**R2 — Mechanics (S2-30, Figure 2; S2-25).** Rotational support of a pressed block, measured as the centre of
pressure against tilt and compared with Drake hydroelastic on the same pad:
- A single contact on a smooth face (F, and C along its flat direction) has no moment arm at zero tilt, so rotational
  support is bang-bang: the support jumps to the block's edge by 0.25 deg (small-tilt stiffness 3–8x the reference,
  CoP error 2.4–4.7 mm). On the curved direction of C a single contact is right (0.2–0.3 mm), because curvature
  moves the contact.
- Multi-CCD on F, or the box primitive, gives rows with lever arms at the block's edges: stiffness within 15–30% of
  the reference, CoP error 1.3–2.2 mm.
- Splitting the box into four colliders (no physical change) doubles the error across one axis: collider
  decomposition changes the wrench the solver can carry.
- W (multi-CCD off) follows the reference most closely. Against the Newton-calibrated stiffness its CoP error is
  0.5–1.5 mm at twice the reference stiffness; recalibrated against Drake (the right W reference, S2-32/S2-33) it
  matches Drake at 2 N (CoP error 0.19–0.59 mm, small-tilt stiffness 9.3 vs 7.9 and 6.4 vs 6.4 N mm/deg), better
  than F with multi-CCD (1.6–1.7 mm). With the load raised gradually (S2-35) it stays valid at 5 N as well
  (CoP error 0.19–0.89 mm; it carries 10 N without lodging); the lodging seen first came from applying the load at
  once (R3). Bump, also Drake-calibrated and loaded gradually, errs by 0.10–1.11 mm (against a reference still open).
  With plain point contact, the structured pads represent rotational support more closely than any smooth pad
  representation tested (smooth: 1.3–4.7 mm). Explicit torsional friction contributes nothing to tilt moments: the moment comes from distributed forces.
- The squeeze failures of S2-25 (cubes and cylinders spinning and sinking through single-contact C and F; removed by
  multi-CCD; absent on W and bump) are where the missing lever arm shows in manipulation.

**R3 — Time (S2-18, S2-19, S2-23, S2-27, S2-28, S2-31).** Rolling keeps contact on every pad. Sliding faster than about
5 mm/s at light load loses support on every pad and setting (also in Drake SAP; origin open); the walk policy slides
that fast in 28–30% of its touching steps (S3-1). A 5 N load applied at once sinks a cylinder through W and bump to
the backing (staged loading does not); the tilted rim falls through F and the flat box with either setting and
through W with multi-CCD on; bump holds it.

**Wrench while rolling (S2-34).** Rolled at 20 mm/s, the hydroelastic reference shows rolling resistance on every
pad (CoP 0.4–1.0 mm ahead of the axis, 0.03–0.16 N resisting). Point contact on a smooth pad loses it entirely (one
contact under the axis, no resisting force); on W and bump it keeps 30–40% of it and the CoP swings over the features
with the reference's amplitude (0.7–1.0 mm), but in steps 2–3x larger than the reference's (0.7–1.6 vs 0.2–0.5 mm),
and on bump at 2 N the normal force jumps by 9% of the load where the reference's moves by 0.3%. Contact changes
(10–12 /s, one per feature) are not themselves failures; the larger steps are what the solver sees as discontinuity.

**References.** Drake and Newton hydroelastic agree on C, F and the flat box; for W, Newton's SDF is too coarse for
0.8 mm crests (2–3x too stiff) and Drake matches the ideal field (S2-32), so W's comparisons use Drake and its S2-20
calibration is redone against Drake (S2-33: W multi-CCD off reaches 0.11 mm held-out error with plain point contact, level
with F + multi-CCD at 0.10 mm; W with multi-CCD and bump cannot be calibrated to Drake without lodging, 1.3–1.5 mm); bump's reference is still open.

**Evidence map.**

| Experiment | Aspect | Status |
|---|---|---|
| Static indentation across objects (S2-15, S2-20, S2-31) | R1, R2 | supported: single contact collapses objects; multi-CCD or features separate them |
| Multi-CCD off / on | R1 | supported: contact generation, not the pad, decides the contact set on C, F |
| Calibration and held-out objects (S2-20, S2-26) | R2 | supported for C, F (Drake-confirmed); W to redo against Drake; bump open |
| Split flat vs flat (S2-30) | R1, R2 | new: numerical decomposition changes rotational support |
| Tilt wrench (S2-29, S2-30) | R2 | supported for C, F, flat; W and bump against an unsettled (bump) or now-corrected (W) reference |
| Directional loading (§3.2) | R2 | supported (friction-consistent on every pad) |
| Opposing contacts (S2-25) | R2, R3 | supported: missing lever arm fails under squeeze; multi-CCD fixes C, F |
| Tilted cylinder (S2-23) | R1, R3 | supported: bump holds the rim; W only with multi-CCD off |
| Rolling and sliding (S2-18, S2-19, S2-27, S2-28) | R3 | supported; the multiplicity explanation of S2-17 contradicted |
| Transient loading (S2-23, S2-31) | R3 | supported: sudden loads lodge or sink through W and bump |
| Cost (S2-16, S3-1 memory, A1 profile) | cost | partial: full-hand memory measured; hydroelastic cost reduction running |
| Study 3 contact usage (S3-1) | relevance | supported for one policy: fast light sliding, high squeeze |

**Missing, and what could change a decision.** W recalibrated against Drake (changes W's R2 numbers);
the bump reference; contact-wrench continuity during rolling and feature crossing (R3 with wrench and CoP, not only
support loss); a cheaper hydroelastic baseline (does it carry the wrench at lower cost than structured point contact).

## 1. Question and motivation

> How does contact morphology affect how faithfully and reliably physical contact can be represented by a
> computationally inexpensive contact model?

SiT Study 1 controls where the object meets the hand. SiT Study 2 asks which physical contact interface inexpensive
point contact represents faithfully and reliably, while the interface keeps useful physical contact properties.
The design principle under test: rather than raising the contact model's complexity to suit a given morphology,
design morphologies that admit faithful, reliable and computationally efficient contact representations.

Why point contact: hydroelastic is 4–8 × slower per physics substep at 128 worlds and needs about 27 MB per world,
so a 16 GB GPU holds 128 hydroelastic worlds where point contact holds 4,096; shrinking its buffers drops contacts
silently ([E1](numerical_benchmark.md)). RL at scale runs on point contact.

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

> **MultiCCD note (2026-12-11).** Every point-contact result in §3.0b–§3.7 uses MuJoCo-Warp collision with
> **multi-CCD OFF**, the training environment's setting. They are kept as the restricted-contact-generation baseline.
> §3.8 shows that turning multi-CCD on changes the static conclusions for the convex-hull pads (C, F); the
> conclusions that depend on it are marked there. Off does not mean one contact for every pair: box–box and other
> specialized pairs still produce several.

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

### 3.1 Can the simulated hand tell a ball from a bar? (calibration generalization, P4.1 vs H4.1)

**Finding.** On a single convex-hull pad, the training engine cannot tell objects apart: pressed with the same force,
a ball, a cylinder, a cube and a 70 mm bar all sink the same (C 0.44 mm, F 0.36 mm at 5 N), while the hydroelastic
reference says the bar should sink 2–7 times less than the ball. Fitting the contact stiffness does not fix it: one
fit matches the ball and misses every other object, and halving or doubling the fit keeps the objects identical. On
the sine-wave pad the simulated hand keeps the objects in the right order (ball > cylinder > cube > bar) with errors
of 0.13–0.16 mm on every object, and it is already closest at the untuned training stiffness.

| Pad | Error after one fit, all objects [mm] | Ball | Cube / bar | Depth at 5 N, ball → bar: point / hydroelastic [mm] |
|---|---|---|---|---|
| C half-ellipse | 0.20 | 0.06 | 0.28 / 0.25 | 0.44 → 0.44 / 0.43 → 0.18 |
| F rounded flat | 0.24 | 0.06 | 0.33 / 0.34 | 0.36 → 0.36 / 0.35 → 0.05 |
| W sine-wave | 0.13 | 0.06 | 0.14 / 0.15 | 0.84 → 0.24 / 0.86 → 0.40 |
| flat box (control) | 0.15 | 0.06 | 0.10 / 0.14 | 0.36 → 0.11 / 0.36 → 0.04 |

Raw tables and setup: [experimental/study2_controlled.md S2-2](study2_controlled.md).

**Why it is interesting for a hand designer.** The pads of our training hand are single convex hulls, so in training
every object feels like a ball to every pad, whatever its section. A surface built from several pieces restores the
object dependence without changing the contact model or its cost class. **Limits:** model agreement, not physical
fidelity (coupons pending); static indentation only; object dependence is not yet shown to change grasping, pushing
or rolling; the flat box at doubled stiffness drives the cube and bar past the pad (to be examined).

### 3.2 Does a pressed object stay put when pushed sideways? (directional loading, sparse)

**Finding.** In the training engine every pad behaves as friction predicts: at 0° and 30° from the normal the
object stays (it creeps 0.14–0.16 mm while the load builds), at 60° it slides off, on C, F and W alike and for a
ball, a cylinder and a cube. At this sparse resolution the pad's shape does not change whether a sideways-pushed
object is held. The convex pad's expected advantage under multidirectional load did not appear. The hydroelastic
reference is the less physical one here: it holds a cube on C and a ball on F at 60°, beyond the friction cone
(tan 60° = 1.73 > 1.3), and lets the others go.

Raw table: [experimental/study2_controlled.md S2-3](study2_controlled.md). **Open:** the angles near
the friction limit (45–55°) are where a shape effect would show; this pass had none there.

### 3.3 Contact near the pad's edge, and the walk policy's failure state

**Finding.** A ball or a cube pressed 2 mm from the pad's edge stays on every pad with no rigid contact, in both
models. The walk policy's failure state is different: a 70 mm cylinder tilted 24° with its rim 2 mm from the edge
(the state mined from the policy) stops 1.5–2 mm into the sine-wave and bump pads, reaches 3.9 mm of the 4 mm convex
pad, and falls through the rounded-flat pad and the flat box at 20 N in the training engine. Distributed surfaces
(W, bump) keep this load off the rigid structure; single-piece pads do not reliably. Hydroelastic agrees for C, W,
bump and F, and holds on the flat box. ([S2-5, S2-6](study2_controlled.md))

### 3.4 Can the hand roll and slide an object smoothly across the pad?

**Finding.** In the training engine a ball or the task's cylinder rolls smoothly over C and the flat box (height
change ≤ 0.02 mm, drive force ≤ 0.05 N). W and bump make rolling bumpy in proportion to their relief (0.03–0.44 mm,
drive force peaks 0.3–1.4 N), as a real textured surface would. A flat box split into four colliders, which has no
physical relief, makes the cylinder bump just as much (0.43 mm, 0.77 N): an artificial seam. On F the rolling
cylinder dips 1.07 mm, unexplained. Hydroelastic is the less stable model here: on W and bump the rolling object
jumps (up to 4.4 mm and 1 m/s) and loses contact 7–16 times per second. ([S2-7](study2_controlled.md))

### 3.5 Can the pad take a sudden contact?

**Finding.** In the training engine any pad lets an object dip 3.1–3.4 mm into a 4 mm pad when 5 N arrives at once or
at 0.3 m/s (2.4 mm at 0.1 m/s), then settle to 0.3–0.8 mm within 40–80 ms; no rigid contact. The dip is the contact
model's, not the shape's: it is the same on every pad. One shape-specific failure: on the bump pad a cube hit
suddenly stays 2.9 mm deep (it passes the bumps and lodges in the base), while pressed slowly it rests at 0.3 mm.
Hydroelastic dips 0.3–1.8 mm. Making the pad stiffer to reduce the dip backfires: at doubled stiffness the flat box
under a cube oscillates (up to 0.6 m/s) and is pushed through the pad with a 2,467 N spike on the rigid backing.
([S2-8, S2-10](study2_controlled.md))

### 3.6 Is the pad suitable for large-scale RL?

**Finding.** All pads are affordable with point contact: at 4,096 parallel hands-worth of contact scenes the flat
box runs 8.0 M world-steps/s, C and F 7.7–8.0 M, bump 6.3 M and W 4.8 M. Convex-hull pads (C, F, W) take about 4×
the memory of primitive pads (2.3 vs 0.55–0.68 GB at 4,096 worlds). The practical limit is the contact buffer: W and
bump report 27 and 52 candidate contacts per object within the training gap (10 mm) while only 2–4 carry force; the
training hand budgets 70 contacts per environment for the whole hand, so W or bump on every pad needs a larger
buffer or a smaller gap (the V1W hand overflowed). Hydroelastic is not an RL option: 6–25× slower per step and out of
GPU memory for bump at 128 worlds. ([S2-9](study2_controlled.md))

### 3.7 Contact-count correction

Earlier contact counts in this report (§3.0b, §3.1: "27 contacts" on W) were MuJoCo-Warp's reported contacts, which
include inactive candidates within the 10 mm gap. With force-carrying contacts only, a held sphere at 5 N has 1
active contact on C, F and the flat box, 1–4 on W and 2 on bump. The depth-based conclusions of §3.0b and §3.1 do not
change.

### 3.8 MultiCCD screening (Stage A): static fidelity and sliding reliability pull apart

Raw records: [S2-15 to S2-17](study2_controlled.md).

**A1 — Does multi-CCD restore object-dependent contact on F?** Yes. With multi-CCD on, the rounded-flat pad
distinguishes objects exactly as a primitive flat box does: at 5 N a ball 0.60 mm (1 contact), a cylinder 0.45 mm
(2), a cube or bar 0.29 mm (4). The half-ellipse partly recovers (cylinder across 0.48 mm with 2 contacts, cube
0.33 mm with 4; the along-cylinder falls back to one contact at 20 N). W and bump do not change (they are already
made of many pieces). No backing contact or static anomaly appears.

**Agreement with hydroelastic (nominal stiffness):** RMS over five objects and three loads falls for C from 0.37 to
0.21 mm and for F from 0.48 to 0.26 mm; W stays 0.16 mm. Calibrated comparisons are Stage B.

**A2 — Cost.** Negligible for a ball (one contact either way). For a cube, multi-CCD adds 10–15% step time on C and F
at 4,096 worlds (5.9–6.4 vs 6.7–7.2 M world-steps/s) and 20–40% memory (C 3.4 vs 2.5 GB). Buffers stay small for C
and F (5 reported contacts per object).

**A4 — New anomaly: a sliding face hops.** In plain MuJoCo 4.1 (CPU and MuJoCo-Warp give identical numbers), a cube
dragged at a prescribed 8 mm/s under 1–2 N slides smoothly on one contact (F or C with multi-CCD off: height range
0.27–0.78 mm, no contact changes, friction reaction 1.67 and 2.98 N, exactly μ times the load). With four contacts
(F or C with multi-CCD on, or the flat box either way) it hops: contacts are lost 6–14 times per second, the height
varies 0.85–1.53 mm and the friction reaction averages only 55% of μN with a ±0.5–0.9 N swing. The flat box has
neither relief nor seams, so the hopping comes with the multi-contact face itself. Changing impratio (≥ 10), condim,
the cone type or halving the step does not remove it; impratio 1 removes it at 2 N only. The cause is not
established; the observation is robust across these settings.

**Revised by S2-19 (2026-12-11): the hopping is a sliding-speed effect, not a multi-contact effect.** Scanned over
3–30 mm/s with the walk's cylinder and a cube on the flat box, C, W and bump, multi-CCD off and on, the share of
time the object loses support is the same for 1 to 8 active contacts: it grows with speed and falls with load
(cylinder, flat box, 1 N: 0.00 at 3–5 mm/s, 0.03 at 8, 0.06 at 20, 0.07–0.08 at 30 mm/s, for 0.9 and 1.8 contacts
alike). The one-contact cube of the run above slid cleanly at 8 mm/s because, curved under the cube's edge, its onset
lies a little higher (0.00 up to 8 mm/s, 0.04 at 12). Speed, not contact count, is the variable.

**Also observed.** Under a sudden 5 N load (the cost scene), a cube lodges 4.0 mm into W with multi-CCD on (28 active
contacts, 2.5× slower), as on bump either way (2.8 mm). Pressed gradually it does not (S2-15).

### Decision checkpoint (Stage A)

| Question | Answer |
|---|---|
| 1. Does multi-CCD restore object-dependent responses on F? | Yes, to the flat box's level; partly on C |
| 2. Does it materially improve agreement with hydroelastic? | Yes at nominal stiffness (C 0.37 → 0.21 mm, F 0.48 → 0.26 mm); calibrated comparison pending |
| 3. Unacceptable computational or buffer cost? | No for C and F (10–15% time, 20–40% memory with a face contact); W with a lodged cube is 2.5× slower |
| 4. New numerical anomalies? | Yes: a face sliding faster than about 5 mm/s hops and under-transmits friction, for any contact count (revised by S2-19); a cube lodges in W under sudden load |

**Reading for the hand designer** (revised 2026-12-11, see §3.9). In the training engine a single-hull pad gives
the wrong static contact (every object is a point); turning multi-CCD on gives the right static contact. The sliding
hop first read as the price of multi-CCD is not: every pad hops when an object slides faster than about 5 mm/s,
whatever its contact count.

### 3.9 Cycle 1 of the concurrent Study 2 / Study 3 plan (2026-12-11)

Raw records: [S2-18 to S2-22](study2_controlled.md). Native CPU MuJoCo 4.1 from the pad SSoT
(`sim/scenes`), the training contact model, dt 1/240 s.

**Does the walk task's rolling suffer from the sliding hop? No.** The task's cylinder (R 15 mm, 30 g) rolled at
20 mm/s over C, F, W, bump and the flat box under 1–2 N stays in contact the whole way on every pad, multi-CCD off
or on: normal force steady (std < 0.01 N), no support lost, height varying 0.13 mm on W, 0.11 mm on bump and below
0.02 mm on C, F and the flat box, slip at most 2.5%. Slid instead (rotation locked) at the same speed, it loses
support 3–6% of the time on every pad, its height swings 0.6–1.5 mm and the drive meets only 0.69–0.78 of μN.
Rolling is clean; sliding above about 5 mm/s is not, on every pad. Whether the walk's policies slide the cylinder on
the pads, and how fast, is now a Study 3 question.

**Does multi-CCD's better static fidelity survive calibration and new objects? Yes, for C and F.** Calibrated on the
ball at 5 N against the Newton hydroelastic reference, held-out error falls with multi-CCD on from 0.23 to 0.15 mm
(C) and 0.34 to 0.13 mm (F), level with the flat box (0.15 mm); bump is unchanged (0.20 mm). Native CPU MuJoCo
reproduces the Newton/MuJoCo-Warp nominal numbers (C 0.37 → 0.23, F 0.48 → 0.26 mm), so the result does not hang on
Newton's conversion.

**A W-specific failure under multi-CCD: flat faces lodge in the crests.** With multi-CCD on and the contact only
slightly softer than training (time constant 12.5–13 ms instead of 12), a cube or bar starting within 0.3 mm of the
crest tops sinks 1.4–2.3 mm whatever the load, below the crests' base, a state a physical wave pad cannot reach.
Multi-CCD off never lodges (0.3–0.7 mm at 20 N for 8–16 ms), nor does an object dropped from 1 mm. The training
stiffness sits within 5% of the onset. Calibrated W (13.2 ms) under multi-CCD gives 0.79 mm held-out error, against
0.14 mm with it off.

**Squeezed between two pads, single-contact faces fail; multi-CCD fixes C and F, W and bump never fail.** With an
object held between two identical pads (2 and 5 N) and then rolled by moving the upper pad, multi-CCD off lets a cube
on C, a cylinder on F or on the flat box, and a cube under shear on F spin at 49–106 rad/s and sink 4.8–8.3 mm, through the
4 mm pad and onto the backing. With multi-CCD on, C, F and the flat box hold every object (spin at most 2.5 rad/s,
penetration at most 0.63 mm, no backing contact) and roll it at the expected half speed. W and bump hold every object
with either setting (spin at most 2.1 rad/s, penetration at most 0.69 mm).

**The tilted task cylinder: bump is the only pad that holds it with either setting.** The walk policy's failure
state (cylinder tilted 24°, its rim 2 mm from the pad's edge) falls through F and the flat box at 5 N with multi-CCD
off or on, sinks 3.5–3.6 mm into C (of 4 mm) either way, and is held by W (1.0–1.3 mm) only with multi-CCD off; with it
on, W lets it fall through. Bump holds it at 1.1–1.3 mm either way.

**Sudden loads.** A ball or cube hit by 5 N at once dips 3.1–4.2 mm on every pad, as before. Afterwards a cube
stays lodged on bump (2.9 mm) either way and on W with multi-CCD on (4.0 mm, on the backing 46–60% of the time).

**The sliding result does not hang on the drive.** Driven by position servos instead of the velocity actuator, the
cylinder loses support 5–6% of the time whenever it actually slides at 20 mm/s; only a servo too weak to overcome
friction avoids it, by not sliding at all.

**An independent hydroelastic reference (Drake 1.58) confirms C and F, and questions W and bump.** Built from the
same collision shapes, Drake's hydroelastic depths match Newton's within 0.02–0.05 mm RMS on the single-hull pads (C,
F, flat box), so the C/F conclusions do not depend on which implementation is the reference: against Drake, calibrated
point contact errs by 0.12 mm (C) and 0.10 mm (F) with multi-CCD on, against 0.20 and 0.27 mm with it off. On the
multi-piece pads the two hydroelastic implementations themselves differ by 0.18 mm (W) and 0.23 mm (bump), as much as
point contact differs from either; for W and bump the reference is not settled (one candidate: how a pressure
stiffness maps to Drake's modulus for small shapes).

**Study 3 put the sliding problem inside the task.** The first walk policy (C face) slides the cylinder over the
pads faster than 5 mm/s in 28% of its touching steps, mostly at the cylinder's own weight (0.3 N). Slid at that load
in the minimal scene, the cylinder is out of contact 28–34% of the time at 30 mm/s and 67–77% at 100 mm/s, on every
pad, with multi-CCD on or off (S2-27).

**Reading for the hand designer.** For smooth curved pads (C, F) the training engine should run with multi-CCD on:
it restores object-dependent static contact and removes the squeeze failure that a single contact point allows
(spinning, pad-through penetration), at 10–15% extra step time. It does not save C or F from the tilted rim. A
sine-wave pad should not be trained with multi-CCD on: it gains nothing statically and acquires two failures (flat
faces lodging near the training stiffness, the tilted rim falling through). Bump is the most robust in every
controlled test except a sudden load on a flat face. Sliding faster than a few mm/s is unreliable in this contact
model on every pad, so the pad's shape cannot fix it; whether learned manipulation slides that fast decides whether
it matters (Study 3).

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
stiffness range ([A7](geometry.md)).

The off-centre sphere column of A5/A7 is not reported here: the sphere slides along curved sections even in the
hydroelastic reference (up to 9.9 mm), so that test was not controlled.

### 3.2 Primary (partial): contact location at the centre (A6)

The RL walk policy's through-pad states reduced to a tilted cylinder (R15, 24°, 20 N). At the pad centre, P-C and P-F
both reach 4.54 mm (pad 4 mm, backing 0.54 mm), the same depth as a sphere on a flat pad at 20 N: load and stiffness,
not section, set it; H-C 1.09 mm, H-F 1.04 mm. At 2 mm from the edge the point-contact object was lost for every
section under weak orientation support, so the edge case is unresolved ([A6](geometry.md)).

### 3.3 Primary (running): directional loading

`sim/newton19/angle_sweep.py`: load tilted 0–60° from the normal across the width or along the length, 5 and 20 N,
no lateral guide, orientation held by a large rotational inertia, per-substep records. First conditions (flat box,
sphere, 5 N): point contact creeps 0.6–1.6 mm at 15–45° and leaves the pad at 60°; hydroelastic holds within 0.1–0.3 mm
up to 60°, beyond the friction cone (tan 60° = 1.73 > 1.3), which is itself to be explained. C and F results pending.

### 3.4 Supporting: multiplicity and decomposition (Track B, C2/C2b)

- Splitting one flat surface into colliders changes point-contact depth (block 20 N 1.23 → 0.65 mm with 8 colliders),
  pushes objects sideways near internal edges, and makes a dragged block catch and tip; hydroelastic static depth is
  invariant to the split ([C2/C2b](collision_representation.md)). This is the decomposition-only
  reference for W.
- Spherical-cap textures stiffen point contact and resemble hydroelastic at nominal stiffness, but a calibrated smooth
  pad matched as well or better; torsion showed no consistent texture advantage; some textures lost the object
  ([Track B](texture.md)). Caveat: Track B calibrated every texture against the smooth pad's
  hydroelastic; reanalysis against each texture's own hydroelastic is pending.

### 3.5 Exploratory: sine-wave in the full hand (native MJWarp)

V1W (sine crests on a flat base, V1E envelope): objects touch 35–64 crests versus 6–12 pieces on flat or domed pads;
the default 70-contact buffer overflowed (2,392 warnings, 15 mm through-pad in 16–19% of episodes); with larger
buffers the pad maximum overlap was 1.18–3.33 mm versus 1.81–4.03 mm on the flat pad ([findings §8](findings.md)).
W has no standalone coupon yet.

### 3.6 Supporting: computation and numerics

- Point contact per substep at 4,096 worlds (CUDA graph): flat 0.44 ms, C hull 0.50 ms, split 8 0.54 ms, cap texture
  0.73 ms; hydroelastic C hull 0.80 ms at 128 worlds; F and W not measured ([E1](numerical_benchmark.md)).
- Static point-contact depth does not change with timestep (× 0.5–2) or iterations (10–50); seam effects change with
  timestep ([E3](numerical_benchmark.md)).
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

The ordered list of remaining experiments is in [evidence_inventory.md §3](study2_evidence_inventory.md): the W coupon and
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

## Interpretations moved from the experimental records (2026-12-11)

Verbatim from the track reports, where these readings first appeared; the raw tables stay in [experimental/](). They are earlier readings, kept for traceability; where this study's main text differs, the main text holds.

### A5 — 읽기 (from `experimental/geometry.md`)

- 평판은 강성 하나만 맞추면 다섯 시험 모두 0.1 mm 안으로 들어온다. 깊이 오차는 곡률이 아니라 강성 차이가 대부분이다.
- 곡률을 준 단면 중 다섯 시험 모두 보정 후 0.6 mm 안에 든 것은 돔 0.5–1.5와 타원체형뿐이다.
- 한 방향으로만 휜 단면(폭 crown, 길이 crown, 꽉 찬 반타원)은 평평한 블록이나 휜 방향과 나란한 원통에서 점 접촉이
  pad를 지나간다. 휜 면과 평면이 선 하나로 만나 접촉점이 한두 개뿐인 경우로 보이나, 접촉별 기록은 아직 없다.
- B 세트 단면(꽉 찬 반타원)은 기본 강성에서 평평한 블록 2 N에도 pad를 지나가고, 보정해도 구 20 N에서 4.8 mm다.

### A5 — 다른 설명 (from `experimental/geometry.md`)

- 9 mm 깊이는 convex hull과 box 사이 충돌 검출의 문제일 수 있다(평판 box에서는 없음). 접촉 수(8개)는 남아 있어
  물체가 뒤판에 닿은 상태로 보인다. 접촉별 위치·법선을 기록해 확인해야 한다.
- 기준이 hydroelastic이라, hydroelastic 자체의 곡면 오차는 측정되지 않는다.

### A6 — 읽기 (from `experimental/geometry.md`)

- 최소 장면은 관통을 재현한다. 점 접촉 20 N에서 4 mm pad는 지나가고, hydroelastic은 1.4 mm 이하다.
- 가운데에서 깊이 4.54 mm는 평평한 pad에 구를 20 N으로 누른 값(A5, 4.54 mm)과 같다. 기울기와 단면이 아니라 하중과
  강성이 깊이를 정한다. 가운데에서는 네 단면의 두께가 모두 4 mm라 단면 차이가 나올 자리가 없다.
- 두께 6·8 mm는 같은 하중에서 뒤판 접촉을 없앤다(깊이는 4.90 mm로 그대로).
- 가장자리 2 mm에서는 점 접촉이 모든 조건에서 물체를 놓쳐, 단면이 가장자리 관통을 줄이는지는 이 장면으로 판단할 수
  없다.

### A7 — 읽기 (from `experimental/geometry.md`)

- **A5의 큰 오차는 대부분 보정 오차가 아니라 접촉 생성 실패다.** 실패한 하중을 빼면 곡면 단면의 RMS도 대부분 0.6 mm
  이하다(예외: 폭 crown 1·길이 crown 1의 블록 1.2–1.6 mm, 1–4개 하중만 남음).
- **실패는 강성이 아니라 형상과 하중에서 온다.** 강성을 4배 범위에서 바꿔도 실패하는 단면·시험이 거의 같다.
- **평판과 둥근 평판(ellipse 6)만 세 강성 모두에서 실패가 없다.** 두 단면에서는 접촉 수가 물체에 따라 1·2·4개로
  달라진다. 돔 1에서는 모든 물체가 접촉 1개이고, 원통·블록의 RMS가 평판의 3–4배(0.28–0.44 대 0.07–0.10 mm)다.
- **곡면의 실패는 두 가지로 나뉜다.**
  1. 표현이 한 점으로 줄어드는 경우(돔): 접촉은 생기지만 물체마다 같은 한 점이라 오차가 커지고, 하중이 커지면
     접촉이 사라진다.
  2. 곡면과 평면·원통이 선으로 만나는 경우(한 방향 crown, 반타원): 접촉점이 선의 끝에 깊게 생기거나 뒤판과
     닿고, 결국 접촉이 사라진다.
- **접촉 수 가설은 1번에는 맞고, 2번은 따로 설명해야 한다.** 2번은 이 구현(Newton의 convex hull과 원통·상자 접촉)에서
  생긴 접촉 생성 문제일 수 있다. 학습 환경의 MJWarp 충돌 검출에서도 같은지 확인해야 한다.
- 4 mm pad를 지나 뒤판까지 떨어지는 경우 뒤판(상자)도 물체를 잡지 못했다. 한 번 깊이 들어간 물체는 그 아래 충돌체도
  놓칠 수 있다.

### B — 읽기 (from `experimental/texture.md`)

- **기본 강성에서는 질감이 응답 모양을 바꾼다.** 매끈한 pad의 점 접촉은 구에서 거의 선형(4.91 mm @ 20 N)이고,
  질감 pad의 점 접촉은 깊이 들어갈수록 단단해져(1.22–3.05 mm @ 20 N) hydroelastic의 모양을 닮는다.
- **그러나 강성 파라미터를 맞추면 매끈한 pad가 같거나 더 잘 맞는다.** 같은 방식으로 보정했을 때 RMS 오차가 구
  0.040 대 0.055–0.057 mm, 원통 0.066 대 0.104–0.218 mm, 평평한 블록 0.092 대 0.241–0.428 mm로 매끈한 pad가 모두
  작다. 보정된 매끈한 점 접촉도 깊이에 따라 단단해지는데, 이 시뮬레이터의 접촉 임피던스(solimp)가 깊이에 따라 바뀌기
  때문이다. 즉 "질감이 비선형을 준다"는 이점은 파라미터 보정으로 대신된다.
- **이 설정에서는 B6의 반증 조건("보정한 매끈한 점 접촉이 똑같이 잘 맞는다")이 성립했다.**
- **비틀기는 질감이 일관된 이점을 주지 않았다.** 평평한 블록에서 매끈한 점 접촉은 모서리 4점으로 7.6 mm(고른 압력
  3.8 mm의 두 배)였고, 질감 pad는 0.5–5.4 mm로 질감마다 크게 달랐다. 매끈한 hydroelastic도 6.2 mm여서 고른 압력
  값과 달랐다(Newton의 접촉 축소가 패치 가장자리 점을 남기기 때문일 수 있음, 미확인). 구에서는 매끈한 점 접촉이 한
  점이라 비틀림 저항이 거의 없고(0.1 mm), 일부 질감(간격 4 mm)에서만 1.3–1.6 mm로 hydroelastic(1.2–1.9 mm)에 가까웠다.
- **질감은 불안정도 늘렸다.** 간격 4 mm, 높이 0.2 mm 질감은 보정 강성에서 물체를 잃었고, 여러 조건에서 깊이가 음수
  이거나 측정 실패였다.

### B — 다른 설명 (from `experimental/texture.md`)

- 기준이 hydroelastic이라, "질감이 hydroelastic을 닮는다"가 곧 "실제 pad를 닮는다"는 아니다. 실제 질감 pad는 돌기가
  먼저 눌려 매끈한 pad보다 무르다. 질감 pad의 FEM이나 측정이 기준이 되어야 한다.
- 시간 측정(us/step)은 JIT 컴파일과 동시 실행된 다른 작업 때문에 믿을 수 없어 표에서 뺐다. 계산 비용 비교는 Track E에서
  다시 잰다.
- 질감 격자의 위치(물체 아래에 돌기가 오는지 골이 오는지)에 결과가 민감할 수 있다. 위치를 바꿔 가며 평균을 내지 않았다.

### C2 — 읽기 (from `experimental/collision_representation.md`)

- **점 접촉에서는 같은 면을 나누기만 해도 강성이 바뀐다.** 구를 20 N으로 누르면 충돌체 1개에서 4.54 mm, 2개 이상에서
  1.93–2.76 mm다. 평평한 블록은 1.23 mm에서 0.65–0.82 mm다. 물체 아래에 걸친 충돌체마다 접촉이 따로 생기고, 각
  접촉이 자기 강성을 가져 병렬 스프링처럼 더해진다.
- **이음매 근처에서는 옆으로 미는 힘이 생긴다.** 점 접촉에서 구를 이음매 2.5 mm 옆에 놓으면 충돌체 2개일 때 20 N에서
  10.7 mm 옆으로 밀려나거나(5 N에서는 잃음), 4개일 때 2.5 mm 밀린다. 충돌체의 안쪽 모서리와 닿은 접촉의 법선이
  수직이 아니기 때문으로 보인다. 원통도 같은 이유로 옆으로 밀리거나 기울었다.
- **가로지를 때 이음매가 평평한 물체를 걸리게 한다.** 충돌체 1개에서는 깊이 변화 0.02 mm, 끄는 힘 흔들림 0.00 N으로
  매끄럽지만, 2개 이상에서는 깊이가 1.6–1.9 mm 흔들리고 끄는 힘이 2 N 넘게 흔들리며 블록이 89–120° 기울었다.
- **hydroelastic에서는 나눠도 정지 깊이가 거의 바뀌지 않는다**(구 0.80–0.82 mm, 평평한 블록 0.13–0.14 mm, 활성 접촉
  수는 44에서 134까지 늘어도). 압력장을 면 위에서 적분하므로 접촉 수가 응답을 정하지 않는다.

### C2 — 다른 설명과 확인할 것 (from `experimental/collision_representation.md`)

- 옆으로 밀리는 현상이 법선 때문인지, 접촉점 위치 때문인지, 풀이기 결합 때문인지는 접촉별 법선과 힘을 기록해야
  가려진다(C3). 지금은 물체의 위치와 접촉 수만 봤다.
- 마찰 0.05는 이음매에서의 마찰 문제를 빼고 본 것이다. 손에서는 마찰 1.3이다.
- 모서리 블록(모서리 아래)은 정지 시험에서 대부분 면으로 넘어져, 표의 값은 넘어진 뒤의 것이다(`findings.md` 참고).

### C2b — 읽기 (from `experimental/collision_representation.md`)

- 점 접촉에서 분할이 있으면 구는 0.54 mm, 원통은 최대 1.0 mm 오르내리고, 끄는 힘의 최대가 n = 1보다 10–30배 크다.
  분할 1개에서는 이런 변동이 없다.
- hydroelastic은 분할 수와 관계없이 높이 변동 0.03–0.08 mm, 비틀기 팔 7.6–7.9 mm다. 정지 시험(C2)에서 본 분할
  불변성이 움직임에서도 유지된다.
- 점 접촉 비틀기는 n = 8 이음매 위에서 14.0 mm로 커진다. 다른 조건은 9.2–10.1 mm.
- hydroelastic의 수직력 변동이 점 접촉보다 크다(0.6–0.9 N). 끄는 동안의 수직 진동으로 보이나 따로 보지 않았다.

### E1 — 읽기 (from `experimental/numerical_benchmark.md`)

- 같은 세계 수(128)에서 hydroelastic은 point contact보다 substep당 4–8배 느리다(상자 0.85 대 0.18 ms, 상자 8개
  1.50 대 0.19 ms).
- 더 큰 차이는 메모리다. 16 GB에서 hydroelastic은 세계 128개(질감은 16개)가 한계이고, point contact는 4,096개에서도
  0.4–0.6 GB다. 최대로 돌린 세계 수에서의 처리량은 point contact 상자 920만, hydroelastic 상자 15만 세계-substep/s로
  약 60배 차이다.
- 버퍼를 줄여 메모리를 맞추면 세계가 여럿일 때 hydroelastic 접촉이 경고 없이 빠지고 물체가 통과한다. 이 설정은
  쓸 수 없다.
- point contact 안에서는 pad 형상의 비용 차이가 작다. W4096에서 상자 0.44, 반타원 0.50, 상자 8개 0.54, 질감 0.73 ms.

# Working perspective and analytical-first plan (moved from the formulation, 2026-12-11)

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
investigation. Record: [study2_analysis.md](study0_analysis.md).
