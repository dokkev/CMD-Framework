# SiT Study 2: Contact morphology and representation

**Status (2026-12-11).** Established results only. Working readings, cycles, superseded interpretations, plans and
open hypotheses are in [experimental/study2_working.md](../experimental/study2_working.md); the analytical record in
[experimental/study0_analysis.md](../experimental/study0_analysis.md); raw records S2-1 to S2-35 in
[experimental/study2_controlled.md](../experimental/study2_controlled.md). Protocol: [formulation.md](formulation.md).

## Question

Study 0 (§7b) says what a pad must give an inexpensive contact model: contact points whose locations and spread
carry the needed wrench, and that keep doing so as the contact region changes. Study 2 finds out how a physical pad
can do that, through the actual collision detector and solver:

| Known from Study 0 (derivable) | Found in Study 2 (experimental) |
|---|---|
| The contact distribution sets the rotational stiffness | Which physical surface produces a suitable contact distribution? |
| The contacts' locations bound the centre of pressure | Which morphology lets the centre of pressure move naturally? |
| Sparse representations have structural limits | How far can hardware design relieve them? |
| Capability and response differ | Does the real detector and solver give a useful response? |

Pads: C (half-ellipse across the width), F (rounded flat), W (sine wave), bump (sphere bumps), flat box, split flat;
40 x 19 x 4 mm, from the geometry SSoT (`design/core/contact_surface`). Point contact: MuJoCo 4.1 and MuJoCo-Warp with
the training hand's contact model. References: Drake 1.58 hydroelastic (a distributed-contact comparison, not physical
ground truth) and Study 0's analytical foundation.

## Established results

**1. A single convex pad collapses different objects into one contact.** With multi-CCD off (the training setting),
C and F give a ball, a cylinder and a cube one contact at the same place and the same depth (0.44 mm at 5 N); the
solver cannot tell them apart. Multi-CCD on, the box primitive, or a structured face (W, bump) restore
object-dependent contact sets and depths. The depth difference that multi-CCD restores is numerical: each extra row
adds the regulariser's compliance in parallel (Study 0 §2). Evidence: S2-15, S2-20, S2-31 (Figure 1); CPU MuJoCo and
MuJoCo-Warp give identical numbers.

**2. Calibrated against the hydroelastic reference, multi-CCD (C, F) and W with plain point contact reach
0.10–0.14 mm static error on held-out objects and loads.** Held-out RMS against Drake: C 0.23 -> 0.14 mm and F 0.31 ->
0.10 mm (multi-CCD off -> on), W 0.11 mm with multi-CCD off, flat box 0.14 mm with multi-CCD on. Drake and Newton
hydroelastic agree within 0.02–0.05 mm on C, F and the flat box; for W, Newton's SDF is too coarse for 0.8 mm crests
(2–3x too stiff) while Drake reproduces the analytical field within 0.01 mm, so Drake is W's reference. Evidence:
S2-20, S2-26, S2-32, S2-33.

**3. A single contact on a smooth face carries no graded rotational support.** Pressed at a controlled tilt, a block
on F (multi-CCD off), or on C along its flat direction, has its support jump to the edge by 0.25 deg: small-tilt
rotational stiffness 3–8x the reference, centre-of-pressure error 2.4–4.7 mm. Multi-CCD on F and the box primitive
come within 15–30% of the reference stiffness (CoP error 1.3–2.2 mm); W with plain point contact follows the
reference closest (CoP error 0.19–0.89 mm, Drake-calibrated, load ramped). Splitting the box into four colliders
without changing the pad doubles the error across one axis. Torsional friction contributes nothing to these moments.
Evidence: S2-30, S2-33, S2-35 (Figure 2). Bump is excluded from this comparison: its hydroelastic reference is not
settled.

**4. Squeezed between two pads, single-contact faces let objects spin and sink through the pad.** With multi-CCD off,
cubes and cylinders between two C or F pads (or a cylinder between flat boxes) spin at 49–106 rad/s and sink
4.8–8.3 mm, through the 4 mm pad; multi-CCD on removes it; W and bump hold every object with either setting.
Evidence: S2-25.

**5. Rolling keeps contact; fast, light sliding does not, on any pad.** The walk task's cylinder rolls over every pad
in steady contact. Slid faster than about 5 mm/s at light load it loses support (0.3 N: 28–34% of the time at 30 mm/s,
67–77% at 100 mm/s) on C, F, W and bump, with multi-CCD off or on, also at an 8x smaller step and in Drake SAP; the
number of contacts does not change it. The first C-pad walk policy slides that fast in 28–30% of its touching steps.
Evidence: S2-18, S2-19, S2-24, S2-27, S2-28, S3-1. The cause is not identified.

**6. Structured pads fail under sudden loads; smooth pads fail under a tilted rim.** A 5 N load applied at once sinks
a cylinder through W and bump to the backing; applied gradually it does not (W carries 10 N). The walk policy's tilted
rim falls through F and the flat box with either setting and through W with multi-CCD on; bump holds it. Evidence:
S2-23, S2-31, S2-35.

**7. Cost in the training hand.** Multi-CCD on needs about 1.5x the GPU memory of off (C hand, 2,048 envs: 10.5 vs
7.5 GB; 4,096 envs do not fit 16 GB); the W hand needs about 2x the C hand with multi-CCD off and does not fit 2,048
envs with it on. Evidence: S3-1.

The analytical basis for reading results 1–3 (rotational stiffness as the spatial covariance of the contacts,
bounds of the centre of pressure, partial contact) is Study 0 §7b.

## For the hand designer

- Do not train a smooth single-hull pad with multi-CCD off if the task presses faces, tilts objects on the pad or
  squeezes them: the simulator gives every object the same single support point, no graded rotational support, and
  lets squeezed objects spin through the pad.
- To give point contact graded rotational support, either turn multi-CCD on (C, F; 1.5x memory) or give the pad a
  structured face (W): the face's features supply support points across the contact area without multi-CCD.
- Structured faces must be checked under sudden loads; smooth faces under rim loading.
- Sliding faster than a few mm/s at light load is unreliable on every pad tested; a pad's shape does not fix it.

## Limits

Hydroelastic and the Winkler foundation are numerical and analytical references, not physical measurements; no
physical coupon has been tested. Bump's reference is unsettled. One walk policy and one seed inform the task
relevance. Results are for the 40 x 19 x 4 mm coupon and the training contact model.
