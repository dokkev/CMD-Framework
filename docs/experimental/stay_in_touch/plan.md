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

## Running

| ID | Experiment | Status |
|---|---|---|
| E9 | Force-aware realism: pad contacts judged against the FEM compression at their own force; off-pad vs through-pad rigid contact; all section tasks, 4 / 2 mm pads | MJWarp reruns with per-contact force (chain11) |
| E10 | Finger walk RL on hand OC (seed 20, O's protocol) and the same audit as O | training segment 1 |

## Next (in order of cost)

| ID | Experiment | Why | Cost |
|---|---|---|---|
| E11 | Onset depth of rigid contacts: off-pad transitions (pad then rigid) vs direct approach, MJWarp vs Drake | tests whether pad-to-rigid handover is born deep (H16 mechanism) | analysis only |
| E12 | Pad-only depth-stiffening contact (solimp width ≈ pad thickness, dmax 0.999–0.9999), calibrated to the FEM curve | can through-pad be removed in the simulator without destabilising it? | minutes (section tasks) |
| E13 | O vs OC walk audit, object level (episodes with off-pad / through-pad contact, events, depth), plus the walk distance | the full-hand, learned-policy version of E6 | after E10 (≈ 2–3 h) |
| E14 | E12's contact on the OC hand: retrain or replay the OC policy | the combined fix (morphology + pad contact) on a learned policy | ≈ 1–2 h |
| E15 | A second task using both pads (Rotate-Cube on OC vs O) | generality beyond the walk | ≈ 1.5 h per hand |

Paper: the draft (`paper-iros/manuscript/main.tex`) is rewritten to this story (v4); the RL figure stays DUMMY until
E13.
