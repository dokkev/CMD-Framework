# Stay in Touch: experiment plan and status (2026-12-09)

Stay in Touch only (`paper-iros/`). Keep in Touch (`paper-rss/`, `report/study*`) is not touched. Results are written up in
`phase1_contact_benchmark.md` (sections cited as §N); hypotheses are in `paper-iros/hypotheses.md`.

## The question, as it stands

When the training simulator (MuJoCo-Warp) gets an object contact wrong, how does the hand's contact morphology change
how often that happens and how badly? There are two failure kinds:

- **off-pad:** the object leaves the pads' cover and meets a rigid part. MuJoCo cannot make rigid parts both stiff
  and stable (H21). A geometry problem: only morphology removes it.
- **through-pad:** under load, MuJoCo's relaxation (H13, depth ∝ F) lets the object sink through the elastomer into
  the rigid part behind it, deeper than the real pad compresses at that force. A contact-model problem: elastomer
  thickness and the pad's contact parameters reduce it.

Joint surfaces compared: pad-rigid-pad (revolute knuckle), pad-void-pad (revolute, discrete CFL), pad-pad-pad (CFL
with a continuous bridge, plus covered bars).

## Done

| ID | Experiment | Result | Where |
|---|---|---|---|
| E1 | Source of MuJoCo penetration | relaxation formula matches single contacts; audit depth/prediction 1.00 | §7, H13 |
| E2 | Pad curvature, object shapes | curvature does not lower depth; sharp features reach rigid through narrow gaps | §7–8, H14–16 |
| E3 | Removing relaxation | tc < 2dt diverges; d 0.9999 NaN in the hand; stiff rigid chatters | §9, H21 |
| E4 | FEM reference corrections | wall BC, fixed contact layer, locking | §10 |
| E5 | Press and traverse over the joint vs FEM (4 simulators) | continuous: 0 rigid contact; joint-zone errors ranked rev > cfl > cont (TPU) | §11, H17–19 |
| E6 | Scripted joint task, Drake stiff reference vs MJWarp | exposed rigid removed by pad-pad-pad; per object not removed | §12, §14, H20, H20' |
| E7 | Hand O exposure and the OC cover design | O exposes bars in extension and past 90 deg; OC (bridge + sleeves) ≈ 0 | §13 |
| E8 | Drake reference limits | Convex corners and cylinder-on-box-edge normals are wrong; spheres exact | §12, §14, H22 |

## Done since (evening of 2026-12-09)

| ID | Experiment | Result | Where |
|---|---|---|---|
| E9 | Force-aware realism; off-pad vs through-pad | off-pad geometric (matches reference), removed by continuity + cover; through-pad remains | §15, H23 |
| E11 | Onset depth of rigid contacts | direct off-pad hits start deepest; handover not deeper (H26 refuted) | §17 |
| E12 | Pad-only stiffening contact calibrated to FEM | static match; no effect in tasks | §14, §16 |
| E16 | Through-pad mechanism and remedies | not load, not speed; a pinch artifact at pad end + rigid; 4 mm cover removes it in squeeze/sweep, not in deep wraps | §16, §18, H25, H27 |
| — | Zero-shot O policy on OB / OC | pads extended: 530 mm (O 516); bar sleeves degrade it (the policy uses the bars) | §15, H24 |
| — | Wraps and hooks with the fingertip covered | covered continuous surface: 0% off-pad; others 56–100% | §18 |

## Running

| ID | Experiment | Status |
|---|---|---|
| E10/E13 | Finger walk RL on OB (M1) then OC (M3), O's seed-20 protocol, then the audit of each | OB segment 3 (513 mm after segment 2) |

## Next

| ID | Experiment | Why |
|---|---|---|
| E13 | O vs OB vs OC audit, object level (`audit_compare.py`): episodes with off-pad / through-pad rigid contact, events, depth; walked distance | SiT 2, Fig. 5 |
| E14 | OC with 4 mm sleeves (OC4) | the section says 4 mm removes through-pad under moderate pinch |
| E15 | Rotate-Cube on O vs OC | a second task with both pads |
| E17 | Figure for SiT 0 (relaxation, chatter, onset, pad curves) | paper |

Paper: the draft (`paper-iros/manuscript/main.tex`) is rewritten to this story (v4); the RL figure stays DUMMY until
E13.
