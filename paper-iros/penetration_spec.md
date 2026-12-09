# Penetration evaluation specification (v1, 2026-12-09)

Fixed before any comparison between morphologies. A change gets a new version here with its date and reason; results
say which version they used.

## Checker

`sim/isaaclab/scripts/stay_in_touch/audit_walk.py` (Isaac Lab / MuJoCo-Warp rollouts) and the analytic references of
`sim/drake/contact_gap_traverse.py` (benchmark). Independent of the simulator's contact list: every collision shape of
the hand is sampled on its surface (0.5 mm) in its posed frame and tested against the object's analytic signed
distance; the deepest hand point inside the object gives the overlap d and its location (shape, local point).
Validated on known overlaps (`audit_walk.py --selftest`: face overlaps 0.3–4 mm within 5 µm, edge overlaps exact).
Limits: sampled at control steps (30 Hz), not every physics substep; a swept check is added if between-step tunneling
is suspected. The checker uses the simulator's own collision geometry (domed pads, link capsules); the difference to
the physical part is a geometry-representation question, reported separately.

## Classes

| Class | Definition | Allowance |
|---|---|---|
| C1 compliant | overlap with a pad, d <= eps_pad | eps_pad = 1.0 mm (one third of the 3 mm silicone pad; the FEM pad of `contact_press.py` sinks 0.18 mm on its face and 0.52 mm at its edge under 1 N) |
| C2 regularization | overlap with a rigid component, d <= eps_rigid | eps_rigid = 0.2 mm |
| C3 excessive | overlap with a pad, eps_pad < d <= pad thickness | — |
| C4 rigid intrusion | overlap with a pad deeper than its thickness (into the backing), or with a rigid component (links, palm, servo bodies) deeper than eps_rigid | — |
| C5 tunneling | the object's centre crosses a component's surface, or an overlap deeper than the object's radius | — |

Unacceptable = C3, C4 or C5. Episode-level: d_max over the episode, the class of the worst step, the number and
duration of unacceptable steps. S_valid = P(task success and no unacceptable step). Report tolerance sensitivity
(eps_pad 0.5, 1.0, 2.0 mm; eps_rigid 0.1, 0.2, 0.5 mm).

Empty-gap entry (an object entering the space between pads without overlapping material) is not penetration.
