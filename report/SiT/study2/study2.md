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

## 3. Consolidated evidence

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

## 4. Observations so far, qualified

- **H1 (calibratability):** under vertical loading at the pad centre, F generalizes one calibration across object
  shapes with no failures and C does not. Not yet tested under directional loading, off-centre/edge contact, mass
  changes or in native MJWarp.
- **H2 (contact generation):** C's failures are geometric (stable across stiffness) and appear where a block or
  cylinder meets the crown along a line. Whether they come from Newton's hull narrowphase, the contact reduction or
  the solver is not established; native MJWarp is untested.
- **H3 (multiplicity):** decomposition and caps change stiffness and motion; whether W adds useful contact information
  is untested in the standalone scene.
- **H4 (trade-off):** the expected benefit of C, accommodating load from several directions, is what §3.3 tests.

## 5. Limitations and alternative explanations

- All standalone results use Newton's collision pipeline; the training environment uses native MJWarp collision.
- Hydroelastic is a model reference; it also drifts sideways under pure normal load (sphere 2.2 mm) and holds beyond
  the friction cone in the first directional runs.
- C and F are single hulls; W is a decomposition by necessity, so its numerical behaviour mixes morphology with
  representation; C2/C2b separate the latter.
- Calibration is one stiffness on one condition; other parameters (damping, impedance) are untouched.
- The flat box control and the morphologies share friction 1.3; a real TPU pad's friction depends on its texture.

## 6. Design implications (provisional)

Under vertical loading, a broad flat region with rounded transitions admits a transferable sparse representation,
and a full convex section does not. Whether that holds when objects push from different directions, at the pad's
edge and at other masses, decides whether the B set's half-ellipse should change. No morphology is selected.

## 7. Closure

The ordered list of remaining experiments is in [evidence_inventory.md §3](evidence_inventory.md): the W coupon and
its static, object and directional tests first; then contact location with the lateral position held, mass,
transient, rolling/sliding, torsion and cost for C, F, W; the native MJWarp cross-check; the Track B reanalysis; and
the physical coupons.

## 8. Stability criteria from controlled experiments

Numerical instability is judged first where the physical response is known, not in RL trajectories. Each experiment
of formulation §4 states its expected response, measures the SiT Study 0 §9 quantities per physics substep,
diagnoses anomalies with the physical reference and timestep sensitivity, compares morphologies, and fixes the
criteria SiT Study 3 uses. Thresholds are set from this evidence and frozen before the final RL comparison.

Studies 2 and 3 iterate: a failure SiT Study 3 discovers is reproduced in a minimal scene here, diagnosed,
redesigned where justified, and validated again in SiT Study 3 on separate trajectories (see
[SiT Study 3](../study3/study3.md)). SiT Study 2 does not include RL training, full-hand manipulation or policy
transfer.
