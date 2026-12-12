# SiT Study 2 — Experiments A–C: synthesis (working; not yet promoted)

2026-12-11. Records: [Experiment A](study2_expA.md), [Experiment B](study2_expB.md), [Experiment C](study2_expC.md),
[S2-36 measurands](study2_controlled.md). Central figure: `../figures/study2/fig3_central_morphology_contacts_wrench.png`.

**Design guideline (candidate for the paper).** To let an inexpensive point-contact model represent the moments a
pad carries, give the pad physical features that place several support points across the area that can come into
contact — a staggered array of small spherical bumps at a pitch of about 6 mm on the 40 x 19 mm pad — instead of a
single smooth face. With the same contact model and no multi-CCD, such a pad follows its own hydroelastic reference's
centre of pressure within 0.59 mm (training stiffness) where a smooth single-contact pad errs by 3.6 mm and the same
pad with multi-CCD by 1.1 mm, holds the tilted rim, squeezed objects and sudden loads, rolls the task cylinder
smoothly, and costs what multi-CCD costs (half of W).

**Answers to the completion questions.**

1. *Which geometry parameters matter?* The spread of support points over the potentially active area (Study 0 §7b)
   and their arrangement relative to the indenter: pitch alone does not order the error (commensurability with the
   object matters, pitch 4 puts a 16 mm block's edges on bump rows); staggering removes the position sensitivity;
   relief does not matter in 0.4–1.2 mm; a curved base adds contact migration but takes away the support's travel
   (rotational utility). A dimensionless pitch/contact-length did not collapse the data (Experiment A).
2. *Can they guide a realizable design?* Yes for one candidate: bump_s6 was chosen analytically (Experiment A) and
   confirmed in MuJoCo against its own hydroelastic reference (Experiment B: CoP 0.13–0.16 mm at its calibrated
   stiffness, 0.59–0.81 mm at the training stiffness). Two of three candidates failed (curved base: no rotational
   utility across the width; pitch 8: too few supports, objects reach the base).
3. *Does the pipeline generate the predicted contacts?* Yes for spheres: one force-bearing contact per sphere under the
   face, at its apex (central figure); not tested for every position.
4. *Does the wrench improve after fair normal calibration?* Yes against every model-side alternative tested (C1),
   at a larger normal error (0.32 vs 0.24 mm for F + multi-CCD at the training stiffness).
5. *Across positions and orientations?* Analytically across five cell phases and an edge position (worst 0.62 mm);
   in MuJoCo across +-4 deg about both axes; positions in MuJoCo not yet swept.
6. *Can tuning, multi-CCD or hydroelastic match it?* Tuning: no — the single contact's error is structural (3.28 mm at
   every reachable stiffness), and MuJoCo clamps the time constant at 2 dt, capping single-contact stiffness at the
   training step. Multi-CCD: partly (1.1–1.7 mm), but it lets the tilted rim through. Hydroelastic: closest by
   construction but ~1,000x costlier at the tested settings and memory-bound (does not fit 1,024 worlds on 16 GB).
7. *Trade-offs.* Calibrating structured pads to the hydroelastic compliance (softer contacts) makes them fail the
   tilted rim and sudden loads; at the training stiffness they are reliable with a larger normal error. Coupon cost:
   bump_s6 = F + multi-CCD = 0.89x F; W 0.41x F.

**Experiment D (full hand, [record](study2_expD.md)).** The bump_s6 hand builds and runs in the training pipeline
(114 sphere primitives, multi-CCD off). Its memory equals the C hand's (13.6 GB at 4,096 envs) with the default
contact buffers; but within the training model's 10 mm gap the spheres raise the candidate contacts to 255–297 per
env (5–9 carrying force), above the default per-world share, and buffers sized for them (as W's) double the memory
(4,096 envs do not fit 16 GB). The existing C-face policy does not transfer zero-shot (74 mm). D2: a 2 mm contact gap
on the sphere pads alone keeps the candidates within the default buffers (196–221 per env), so 4,096 envs fit at the
C hand's memory (13.6 GB) with the walk rollouts unchanged. Open: a policy trained on V1S6 (Study 3).

**Limits.** One coupon size, the walk task's objects, the training contact model; hydroelastic and the Winkler
foundation are references, not physical measurements; full-hand integration, throughput and memory (Experiment D)
and physical coupons are not done; Newton's hydroelastic SDF is too coarse for W's crests (S2-32) and its bump
reference was not re-checked for the new candidates beyond Drake.
