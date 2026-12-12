# SiT overnight research summary (2026-12-11 night → 12-12)

Living briefing, updated after each meaningful result. Records: `experimental/study2_expE.md`, `study2_expF.md`,
`study2_expG.md` (hydroelastic tuning), and Studies 3–5 records as they start. Order (per the instructions): finish
Study 2 (E, F, G, master tables) → Study 3 (arrangement) → 4A (task reliability) → 4B (adversarial) → 5 (utility).

## A. Executive summary (so far)

1. **Collider type is a design variable on a fixed surface.** A flat pad as a box primitive gets 4 force-bearing
   contacts for free (CoP RMS 1.31 mm vs hydroelastic); the same flat pad as one convex mesh gets 1 (3.30 mm) unless
   multi-CCD is on. Multi-CCD changes nothing for the box, W's hull array or S6's sphere primitives. (E1/E3)
2. **A finer mesh is not safer with multi-CCD.** S6's bumps as 16-segment meshes behave exactly like spheres; as
   32-segment meshes with multi-CCD, each loaded bump gets 3 contacts, triples its stiffness and unloads its
   neighbours (CoP RMS 0.75 → 1.50 mm). Sphere primitives are immune by construction. (E3)
3. **C is directional.** Its point-contact error is 0.22 mm for tilts across its curved width and 4.1 mm along its
   length; multi-CCD halves only the latter. (E1)
4. **Material may decide whether bumps stay bumps (preliminary, FEA).** With the assumed soft silicone (E = 0.29 MPa),
   a 16 mm block at 5 N indents S6 by ~0.8 mm — the full bump relief — so the block nears the base between bumps.
   Checking at 2 E0 and against mesh refinement (F0/F4).

## B. Study status

| Study | Status |
|---|---|
| 2-E master comparison | E1, E3 done; E4 positions, E5 reliability, E6 cost running |
| 2-F FEA reference | own static Neo-Hookean solver (Drake FEM too slow, dynamic); material verified; Hertz within 10% (domain truncation being checked); mesh convergence running; F2 tilt running (F, C, flat) |
| 2-G tuned hydroelastic | queued after E/F |
| 3, 4A, 4B, 5 | not started |

## C. Unexpected findings
See A.2 (mesh resolution × multi-CCD stacks contacts) and A.4 (bump relief vs material compliance).

## G. Computational status
GPU: E6 coupon cost (MuJoCo-Warp). CPU: E4 (4 workers), FEA convergence (2 threads), FEA F2 (2 threads).
