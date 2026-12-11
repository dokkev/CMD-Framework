# Stay in Touch — contact-level evidence (2026-12-09)

Playground report for `paper-iros/` (Stay in Touch). Spec: `report/SiT/penetration_spec.md` v1. Hypotheses:
`report/SiT/hypotheses.md`. Nothing here is in the paper yet.

## 1. Static pad: where do the contact models disagree with an FEM pad? (`sim/drake/contact_press.py`)

One 30 x 20 x 3 mm pad (top at z = 0, fixed at its base), a rigid object pressed with 1 N along the true normal, no
friction, the tangent held by a spring (its force gives the force direction). The object starts touching at positions
across the face, around the edge and down the side. Models: Drake point (two_pad_drake's 2.5 kN/m), Drake hydroelastic
(two_pad_drake's 0.1 MPa / 3 mm pad), Drake FEM pad (LUMO-like silicone, 0.294 MPa, nu 0.495, 1 mm tets) as the
reference.

![contact press](figures/contact_press_2026-12-09.png)

| Object, position | point sink / dir. err | hydro sink / dir. err | FEM sink / dir. err |
|---|---|---|---|
| sphere R10, face | 0.40 mm / 0 deg | 1.00 / 0 | 0.18 / 0 |
| sphere, corner (60 deg) | 0.40 / 0 | 5.25 / 5, pushed through | 0.52 / 1 |
| sphere, side (mid-thickness) | 0.40 / 0 | 37 / 0, pushed through | 0.19 / 0 |
| cylinder R15 (line contact), face | 0.40 / 0 | 0.35 / 0 | 0.05 / 0 |
| cylinder, corner (15 deg) | 0.40 / **35** | 1.11 / 5 | 0.20 / 1 |
| cylinder, side | 0.40 / 0 | 15, pushed through | 0.05 / 0 |
| flat face on the pad corner (cube, 0–90 deg) | 0.40 / 0 | 0.15–1.49 / 0 | 0.01–0.22 / 0 |

- **The physical pad is 2.5–5.5x softer at its edge than on its face** (FEM: sphere 0.18 → 0.55 mm, cylinder
  0.05 → 0.28 mm) and keeps the force along the true normal (<= 4.5 deg).
- **Point contact** has one stiffness everywhere (no edge softening) and turns the force by up to 35 deg when a smooth
  cylinder meets the pad's edge (the Drake point-contact query on Cylinder-Box; cf. the 2026-12-02 bug in `pr_mr.md`).
- **Hydroelastic** over-softens the edge and has almost no stiffness on the pad's side face: the object is pushed
  through under 1 N where the FEM pad holds 0.2 mm (the compliant box's pressure field is bounded by its half-thickness).
- Retracted: an earlier flat-face-on-corner error was a sign bug in the test (`report/SiT/decisions.md`).

## 2. Gap traverse: a cylinder crossing between two pads (`sim/drake/contact_gap_traverse.py`, `sit_analyze.py`)

Two coplanar 20 mm pads (3 mm thick) with a gap G, a rigid floor 6 mm below the faces, a 10 mm-radius cylinder pressed
with 1 N and pulled at 20 mm/s (rolling free or sliding, mu 0.5), dt 1 ms and 0.25 ms. Overlap from the recorded
centre against the analytic geometry, classed by the spec (C1 within eps_pad 1 mm, C3 excessive, C4 rigid intrusion:
deeper than the pad or into the floor, C5 tunneling). Worst class per run (dt 1 ms; 0.25 ms gives the same classes):

| Model, object, pad edge | roll: G 2 / 5 / 8 / 12 / 18 / 24 mm | slide: G 2 / 5 / 8 / 12 / 18 / 24 mm |
|---|---|---|
| point, cylinder, sharp | C1 / **C4 / C4 / C4 / C4 / C4** (3.4–3.5 mm) | C1 / C1 / C1 / **C4** / C4 / C4 |
| point, cylinder, 1.5 mm round | C1 at every G | C1 at every G |
| point, 128-gon prism, sharp | C1 at every G | C1 / C1 / C1 / C3 / C4 / C4 |
| hydro, cylinder, sharp | C1 / C1 / C3 / C3 / (solver failure) / C3 | C1 / C1 / C1 / C3 / C4 / C4 |
| hydro, cylinder, 1.5 mm round | C1 / (fail) / (fail) / C1 / (fail) / (fail) | C1 / C1 / C1 / C1 / C4 / C4 |

- **The dominant violation is a sharp pad edge met by a smooth object under point contact.** Rolling across any gap of
  5 mm or more drives the cylinder 3.4 mm into the next pad (through its 3 mm thickness) for 0.5–0.9 s; the contact
  force peaks at 7x the load and the pull at 4–10x the rigid-geometry reference (Table in `logs/sit_stage1_classes.json`).
- **Rounding the edges by 1.5 mm removes it at every gap** under the same settings; so does a faceted collision shape
  of the object in rolling. Rounding alone is enough here (the charter's falsification branch: H3 supported).
- **Gaps of about the object's diameter (G >= 18 mm at rho 10 mm) fail differently:** the cylinder drops onto the
  floor and is driven into a pad's side (C4 in both models, rounded or not). Part of this is genuine: from the floor a
  sliding cylinder cannot climb a 6 mm step at mu 0.5 (the wedge condition fails), so trapping is physical; the
  penetration of the pad's side under the pull is not.
- **Timestep does not change the classes** (1 ms vs 0.25 ms; H5). Hydro fails to converge (SAP) in several rolling runs
  with rounded pads (a composite of box, strip and cylinder geometries).

## 3. The gap the CoDe finger presents (`sim/drake` gap table, Keep in Touch Eq. 1)

Object-facing gap between the pad ends (mm) at q = 0 / 30 / 60 / 90 / 120 deg:

| Hand | gap |
|---|---|
| Study 3 O (3 mm pads) | 11.4 / 5.7 / 1.7 / 0.1 / 0.9 |
| Study 3 CoDe (7 mm) | 12.1 / 5.5 / 1.4 / 0.5 / 1.5 |
| Study 3 Skeleton (7 mm) | 22.8 / 14.3 / 7.3 / 2.4 / 0.2 |
| Study 3 Coverage (7 mm) | 17.5 / 9.5 / 3.6 / 0.4 / 0.4 |
| fixed-axis 2R bound, t 7 mm, q_req 120 | 24.2 at q = 0 |
| prototype (pivot 8 mm, e = 0), face-end corners | 21.7 / 14.6 / 8.4 / 3.7 / 0.9 |

The CFL closes the gap with flexion (the pole near the pads); the gap that matters is the one near extension.

## 4. Continuous contact interface: the prototype's relative pad motion (`design/scripts/stay_in_touch/`)

See `design/output/stay_in_touch/bridge/kinematics.html` (interactive, numerical kinematics) and section 5 of this file
once the elastica runs finish.

- Reference: `output/linkage/config/convergence/portfolio_001` balanced (run_004), report/prototype §3b (37a6a33).
  e = 0 means A'' = A + r_A and B'' = B - r_B (each pad ends over its 8 mm pin housing): A'' = 39.8, B'' = 61.5 mm.
- The face-end corners close from 21.7 mm to 0.9 mm at 120 deg (96% shortening) while the distal pad turns by q; the
  mount-level corners stay >= 7.3 mm apart. An inextensible circular arc tangent to both faces misses the distal corner
  by up to 17 mm: pure bending cannot take the motion; the bridge must fold. The room between the pad ends below the
  mount lines shrinks from 87 to 8 mm^2 (per unit width) at 120 deg: a face-level membrane would be pinched between the
  pad ends; the fold must go dorsally into the joint, between the pin housings.

## 5. Phase I audit: the Keep in Touch finger-walk policy in its own simulator (Isaac Lab, MuJoCo-Warp)

`sim/isaaclab/scripts/stay_in_touch/audit_walk.py` (raw states, 64 envs, eval seed 94000, deterministic policy, O
hand, checkpoint `code_finger_walk/2026-11-26_03-30-35_finger_walk_O_s20_walk_seg3/model_597.pt`), then
`audit_check.py` (spec v1; self-test passed). Every hand collider collides with the cylinder in the MuJoCo model
(contype/conaffinity checked); contact parameters solref (0.012 s, 1), solimp (0.95, 0.99, 1 mm), margin 0.

| Region (sim collision geometry) | live steps over allowance | p99 overlap |
|---|---|---|
| pads (domed convex, 3 mm), > eps_pad 1 mm | 53.2% | 4.8 mm |
| PIP four-bar links (servo and driver link capsules), > eps_rigid 0.2 mm | 29.2% | 3.3 mm |
| phalanx and MCP capsules | 4.2% | 0.7 mm |
| palm | 4.6% | 0.5 mm |
| PIP servo body | 0.5% | 0.0 mm |

- Every one of the 64 episodes has rigid-intrusion steps (C4: deeper than a pad, or into a rigid collider): median 100
  of 299 steps. The policy walks the cylinder (median 550 mm per episode): the task succeeds through states no rigid
  hand allows. Worst frame inspected (ring finger, step 238, env 23): the curled distal pad 7.1 mm and the servo-link
  bar capsule 6.6 mm inside the cylinder.
- Not yet separated: how much comes from the soft MuJoCo contact (solref/solimp) under the grip force versus from the
  geometry (edges, the four-bar bars exposed in the joint region); where on each pad (face vs edge) the overlaps sit;
  whether the policy depends on them (counterfactual replay with stiffer contact). Next.

## 6. Bridge, Level 2: reduced-order elastica under the actual CFL motion (`design/scripts/stay_in_touch/bridge_elastica.py`)

Extensible discrete rod (25 nodes), clamped to both pads' face-end corners and moved by the four-bar every 2 deg to
150 deg; TPU E 26 MPa (datasheet 95A; torque scales with E over 10–50 MPa), width 20 mm, wall 0.8 mm. No contact with
the pads or pin housings yet (the rod is free to pass through them; the palmar bulge is reported instead).

| Candidate | peak strain | peak articulation torque | palmar bulge past the face |
|---|---|---|---|
| P1 flat strip at the face | 24.6% (q 116) | 24.7 N mm | 3.0 mm |
| P3 inward fold, 3 mm deep | 18.0% (q 128) | 10.8 N mm | 2.3 mm |
| P3 inward fold, 6 mm deep | 12.0% (q 126) | 5.2 N mm | 2.0 mm |

- A deeper dorsal pre-fold halves the strain and cuts the torque fivefold. The torque is small against the PIP drive in
  every case (tens of N mm), so articulation resistance is not the binding constraint; strain and bulge are.
- The flat membrane fails: about 25% strain (above a roughly 10% working estimate for printed TPU, which has no
  published strain-fatigue data; bridge_structures_review.md) and a 3 mm bulge into the object's space.
- Next: contact with the pads and pin housings, wall 0.6 mm, a deeper or supported fold (the review's recessed hinge
  line, or a fold resting on the pin housing).

## 7. Where MuJoCo's penetration comes from: relaxation, pad curvature, contact tuning (2026-12-09)

`sim/isaaclab/scripts/stay_in_touch/mj_contact_sweep.py` (static press and a servo-driven approach, CPU MuJoCo with the
training solver settings: elliptic, impratio 1000, implicitfast, Newton 100 iterations, dt 1/240), the same press in
MuJoCo-Warp directly, and the audit rerun with MJWarp's own contacts recorded (`audit_walk.py --contacts`,
`logs/stay_in_touch/audit_walk_O_s20_contacts_raw.contacts.pkl`, `audit_relaxation_check.json`).

**Steady depth is the soft constraint's relaxation, exactly.** With one contact row, the steady state of MuJoCo's
constraint model gives

    r = (1 - d(r)) / d(r)^2 * dmax^2 * tc^2 * zeta^2 * A_hat * F

with A_hat MuJoCo's approximate inverse mass of the row (the bodies' `body_invweight0`), not the true one. Every
single-contact press (profiles, tc, zeta, dmin/dmax, width, mass, dt, impratio) matches it to the third decimal. In
the hand, A_hat is the light object's 33.3 /kg plus 0.2–9.4 /kg for the finger links: past the solimp width
(d = dmax = 0.99) a contact gives about 19 N per mm of overlap.

**The audit's overlaps are relaxation under large squeeze forces.** MJWarp's own contacts in the walk audit: active
object contacts carry 22.7 N median (p90 51 N) on the pads and 9.5 N (p90 40 N) on the link capsules (one servo stalls
at 1.03 N m). Depth over the force-based prediction: median 1.00 (pads 1.00, links 1.09). Of the contacts deeper than
1 mm, 82% are within 0.5–2x the prediction, 11% deeper than their force explains (half of those below 5 N: transient
approach, below).

**Approach speed adds a dynamic part, peak ≈ v · tc.** A force-limited drive (30 N) approaching at 0.05 m/s peaks at
the static depth; at 0.3 m/s it peaks at 2.6 mm (static 0.74 mm). dmax does not change the peak (2.60 at 0.999); tc
8.4 ms (the 2 dt floor at 1/240 s) gives 1.78 mm, zeta 0.5 gives 1.69 mm. No setting tested went unstable or bounced.

**Pad curvature does not change the depth in MJWarp.** MJWarp makes one contact per cylinder-pad pair for every
profile (flat, 1 mm crown, 0.5 and 1 mm domes), with or without multiccd, and the depth equals the single-contact
prediction. CPU MuJoCo makes 4–5 contacts on a flat face (box or mesh) and sinks 4–5x less: a CPU-only effect.
Curvature matters only for where the contact sits (edges), not for how deep it goes at a given force.

**Contact-tuning levers (static depth / approach peak):** tc ∝ tc² / ∝ tc, floored at 2 dt (needs substeps);
zeta ∝ zeta² / reduces it (below 1 is underdamped, no bounce at 0.5); dmin/dmax ∝ (1 - d), free of the timestep,
no effect on the peak; solimp width sets where d reaches dmax; the object's mass through A_hat (a property, not a
knob); impratio and multiccd none.

**Consequences for the spec.** (1) eps_pad 1 mm is load-blind: a physical 3 mm pad at 20–50 N compresses by more than
1 mm (the FEM reference was taken at 1 N), so the audit's "pads over 1 mm in 53% of steps" does not by itself show
nonphysical pad overlap; a force-aware allowance (FEM compression at the contact's force) is needed. (2) Rigid
colliders share the pads' soft contact (one solref/solimp for the whole hand), so links sink like pads under the same
force: the link intrusions are relaxation of a contact that should be rigid. A stiffer solimp on rigid colliders only
cuts the static part by (1 - d) without touching the timestep; the approach part needs a smaller tc (substeps).

## 8. Object shape (2026-12-09): sphere, cylinder, cube (face, edge, vertex down), square pyramid

`sim/isaaclab/scripts/stay_in_touch/mjw_object_sweep.py`, run in MuJoCo-Warp itself with the training contact model;
geometric overlaps from CPU `mj_geomDistance` on the same states (an independent narrowphase). All objects 30 g,
translation only. Logs: `mjw_object_sweep.log/json`, `mjw_object_traverse.log/json`, `mjw_traverse_dt.json`.

**Press and approach.** MJWarp's depth equals the geometric overlap in every case (sharp vertices and apices
included): no narrowphase error while pressing. Contacts per pair: one for the sphere and the cylinder on any pad,
and for every object on the dome; on the flat pad 4 (cube face), 3 (pyramid face), 2 (cube edge), 1 (vertex, apex).
More contacts sink less at the same force (cube face 0.065 vs 0.235 mm at 1 N, 0.68 vs 1.44 mm at 30 N): so the pad's
curvature does change the depth, but only for objects with flat faces or edges; the walk task's cylinder makes one
contact on any pad (section 7 holds for it). Approach at 0.3 m/s: peak 2.6–2.9 mm for every shape (≈ v · tc).

**Traverse (6 N, 20 mm/s, sliding, gaps 5 / 12 / 24 mm, a rigid floor 6 mm below the faces).**

| Object | flat pads: floor intrusion at G 5 / 12 / 24 | domed pads: floor intrusion at G 5 / 12 / 24 | trapped at G 5 (flat / dome) |
|---|---|---|---|
| sphere, cylinder | – / – / 1.1–2.0 mm | – / – / 2.0 mm | no / no |
| cube face-down | – / – / – | – / – / – | no / no |
| cube edge-down | – / 2.3 / 2.3 | – / 3.5 / 3.5 | yes / yes |
| cube vertex-down | – / 2.7 / 2.5 | – / 3.7 / 3.5 | no / yes |
| pyramid apex-down | 0.5 / 0.7 / 0.7 | 1.4 / 1.2 / 1.2 | yes / yes |

- **Sharp features reach the joint through narrower gaps**: an edge or vertex at 12 mm, an apex already at 5 mm,
  round objects only at 24 mm; a flat face spans every gap tested. The domed pads' lowered ends make a valley at the
  gap that catches edges and vertices (trapped at 5 mm on the dome, not on the flat pad for the vertex) and lets them
  go deeper into the floor (3.5 vs 2.3 mm).
- **Pad overlaps of 3–4.7 mm with no floor contact come from a one-step contact loss.** At stick-slip release the
  object separates for one step (no contact) and accelerates freely under the load: F/m dt² = 6 N / 30 g (1/240 s)²
  = 3.47 mm, then the next step finds it 3.3–3.9 mm deep. Halving dt cuts it to 0.65–1.9 mm; at 1 N it is 0.6 mm.
  With margin 0 the contact is not active until the shapes overlap, so any momentary separation under a large load
  over a light object becomes an overshoot of (F/m) dt².
- **A genuine narrowphase dropout occurred once** (sphere on the flat pad, at one place on its face: 3.9 mm overlap
  and no contact for a step).
- In the audit, contacts that are new at a policy step make up 25% of the contacts deeper than 1 mm but 44% of those
  deeper than their force explains, consistent with contacts arriving deep (approach or loss-overshoot).

Mechanisms of nonphysical penetration in the training simulator, in order of how much of the audit they explain:
(1) static relaxation, (1 - d)/d² dmax² tc² zeta² A_hat F (82% of the deep contacts); (2) contacts arriving deep,
approach ≈ v tc and loss-overshoot ≈ (F/m) dt²; (3) geometric access to rigid parts through a gap, shape-dependent
(sharp features through narrower gaps); (4) rare narrowphase dropouts.

## 9. Removing the relaxation (2026-12-09)

`sim/isaaclab/scripts/stay_in_touch/mjw_hard_contact.py` (MJWarp, single object) and the walk audit with
`CODE_CONTACT_SOLIMP` (new env override in `contact_model.py`, default unchanged).

| Setting | press 30 N steady | approach peak | traverse (6 N) | hand (walk policy, 64 envs) |
|---|---|---|---|---|
| training (tc 12 ms, d 0.95–0.99) | 1.44 mm | 2.86 mm | 3.9–4.7 mm | walks 550 mm |
| d = 0.9999 (MuJoCo's ceiling) | 0.014 mm | 2.57 mm | cylinder 4.1 mm; cube face on flat pad: **non-finite** | **non-finite in 13–14 of 16 envs at the first step** |
| tc = 2 dt, d = 0.9999 | 0.007 mm | 1.72 mm | as above | non-finite at the first step (also with 4 substeps, tc 4.2 ms) |
| + zeta 0.5 | – | 1.13 mm | cube face press: 8.7 mm oscillation, 2 m/s rebound | – |
| tc = dt or dt/2 (refsafe off) | **non-finite at 0.1 s** | 11–38 m/s rebound | 8–16 mm | – |
| tc 5 ms + 4 substeps, default d (section 5) | – | – | – | finite; intrusions 2%, walks 0 mm |

- The relaxation cannot be removed. Below tc = 2 dt the integration diverges (MuJoCo's refsafe exists for this); at
  d -> 1 the regularizer R = (1 - d)/d A_hat vanishes and redundant contacts (a face on a face: 4 rows on one rigid
  DOF set; the hand's closed chains with many simultaneous contacts) make the solve singular.
- What d -> 1 removes is the static part only; the approach (v tc) and loss-overshoot ((F/m) dt²) parts remain.

## 10. The Drake FEM reference needs two corrections (2026-12-09)

- **Wall boundary condition.** Drake fixes the vertices with n . (p - Q) < 0 (DeformableModel docstring). The
  existing call `SetWallBoundaryCondition(Q = (0, 0, -t - 0.05 mm), n = (0, 0, -1))` (contact_press.py,
  two_pad_fem.py for the proximal pad) therefore fixes every vertex: the pad does not deform. Check: the same press
  with every vertex fixed explicitly gives the identical sink (0.184 mm); fixing only the mounting layer
  (n = (0, 0, +1), Q 0.05 mm above the mounting face) gives 0.253 mm. Section 1's FEM column was a non-deforming pad.
- **A fixed contact layer.** Drake's deformable-rigid contact adds a pressure field of gradient C = 1e8 Pa/m on the
  deformable side (`deformable_driver.cc`: `const T C = 1e8;`, g = 1/(1/C + 1/g_rigid)), independent of the
  material: the fully fixed pad sinks 0.184 mm at 1 N and 0.365 at 4 N (∝ sqrt F) for E x1 and x10, any mass or dt.
- Linear tetrahedra at nu 0.495 lock. Sphere R10 at 1 N, mounting face fixed, 1.5 mm tets (the contact layer's
  0.184 mm subtracted):

  | body | nu 0.45 | nu 0.495 | Hertz half-space |
  |---|---|---|---|
  | 3 mm pad | 0.24 mm (1.0 mm tets) | 0.07 mm | – (a thin bonded layer is stiffer) |
  | 20 x 20 x 10 mm block | 0.44 mm | 0.29 mm | 0.745 / 0.719 mm |

  The reference uses nu 0.45 and 1.5 mm tets: still about 1.7x stiffer than Hertz on the block (finite size, two
  elements across the contact radius), so its absolute sinks carry about +-50%; force directions and outcomes (contact
  with the housing, loss) are the quantities compared.

## 11. Joint region: Rev vs CFL (discrete pads) vs CFL continuous, against the FEM pad (2026-12-09)

Section: `sim/drake/joint_geometry.py`. CFL pad poses come from prototype run_004 (`sim/drake/data/cfl_run004_poses.json`).
In extension the CFL is almost all gap (21.7 / 14.6 / 8.4 mm at q 0 / 30 / 60). Rev is a fixed axis 8 mm deep
(27.7 / 22.6 / 16.0 mm) with one bearing housing. CFL continuous bridges the CFL gap with a 2.5 mm Bezier band over
the same housings and bar. The press covers 90 conditions per design: q 0/30/60 × sphere R10, cylinder R15, cube
edge 20 × face-6/face-2/end/quarter/middle × 1/5 N. The traverse moves the object along x at 20 mm/s over the joint.
Simulators: Drake point and hydro, MJWarp with the training contact model, and Newton's pipeline (one mesh per pad
body). The reference is the Drake FEM pad (silicone 0.29 MPa and TPU 26 MPa, nu 0.45, mounting face fixed, §10).
Rigid parts (housings, bar) are rigid in every model; in FEM, object–rigid contact is SAP point contact.
Figure: `report/SiT/figures/joint_final.png`. Data: `report/SiT/data/joint_final.json`,
`joint_press_fem_zone.json`, `joint_traverse_fem.json`.

**Contact with the rigid joint structure** (press, share of the 90 conditions):

| | FEM (TPU) | Drake point | MJWarp | Newton mesh | Drake hydro |
|---|---|---|---|---|---|
| Rev | 10% | 14% | 10% | 11% | 27% |
| CFL | 13% | 16% | 12% | 13% | 33% |
| CFL continuous | **0** | **0** | **0** | **0** | 27% (push-through, thin-layer artifact) |

- With the object in contact with a rigid part at 5 N, the depth is FEM 0.29 mm, MJWarp 0.47–0.50, and Newton
  0.54–0.84 (median). The FEM reference's rigid contact is not µm-stiff: the depth is linear in F (0.06 mm at 1 N),
  an effective stiffness of about 1.7e4 N/m, which matches SAP's near-rigid regularization at dt 2 ms.
- In the traverse, FEM itself is trapped once: Rev, q 60, sphere, TPU. The sphere wedges between the housing and the
  distal pad (97 N on the housing, 3.6 mm overlap). The gap catches objects physically, beyond being a modelling
  problem.

**Error against FEM** (TPU, |force direction − FEM's|, median / p90):

| object position | simulator | Rev | CFL | CFL continuous |
|---|---|---|---|---|
| pad face | MJWarp | 0.0 / 0.1° | 0.0 / 0.1° | 0.2 / 4.0° |
| pad face | Newton mesh | 0.7 / 12.8° | 0.8 / 12.8° | 0.7 / 4.5° |
| over the joint | Drake point | 30 / 53° | 12 / 45° | **2.4 / 20°** |
| over the joint | Drake hydro | 9.9 / 46° | 4.9 / 28° | **0.8 / 12°** |
| over the joint | MJWarp | 0.6 / 32° | 0.2 / 7.5° | **0.4 / 3.0°** |
| over the joint | Newton mesh | 1.8 / 22° | 2.0 / 13° | 1.8 / **7.5°** |

- On the pad face the designs are alike. Over the joint, the error tail ranks Rev > CFL > CFL continuous in every
  simulator. The rigid-contact outcome (yes/no) disagrees with FEM over the joint in 2–22% of conditions for Rev and
  CFL, and 0% for CFL continuous (hydro excepted).
- Traverse at 5 N, over the joint, TPU:
  - Path deviation max|z − z_FEM| (median / p90): MJWarp Rev 1.9 / 6.2, CFL 1.35 / 1.9, continuous 1.0 / 1.8 mm.
    Newton Rev 2.2 / 65 (the object escapes), CFL 1.2 / 2.7, continuous 1.2 / 2.8 mm.
  - Rigid overlap beyond FEM's: MJWarp Rev up to +3.3 mm, CFL +0.37, continuous 0. Newton +3.6 / +0.6 / 0.
  - Peak vertical speed of the object (median), FEM: Rev 62, CFL 44, continuous 14 mm/s. Simulators: Rev 81–268 mm/s.

**Conditional and negative results:**
- **Silicone bridge.** A silicone (0.29 MPa) bridge sags under the object in FEM, and the simulators' rigid-shaped
  bridge does not. Over the joint, MJWarp and Newton p90 are 13.6 / 16.4° for continuous vs 11.3 / 11.5° for CFL.
  Sink errors are 0.6–0.8 mm. The continuous advantage needs a bridge stiff enough to keep its shape (TPU here).
- **Drake hydro** pushes objects through the thin bridge, so it cannot validate the continuous design.
- **Stiffer rigid contact does not help** (MJWarp traverse, housing solimp d 0.999–0.9999, tc down to 2 dt). Rev
  rigid overlap grows from 7.9 to 9.3 mm, with velocity spikes of 1.3–1.7 m/s. CFL grows from 0.61 to 2.46 mm
  (cause not identified; wedging suspected). Continuous stays 0 in every setting.
  (`mjw_joint_traverse_housing.json`)

## 12. Unrealistic contact during a scripted task: pad-rigid-pad vs pad-void-pad vs pad-pad-pad (2026-12-09)

**Designs.**
- **pad-rigid-pad:** `rev_knuckle`, the revolute joint's housing (r 8 mm) flush with the faces.
- **pad-void-pad:** `rev` (27.7 mm void at q 0) and `cfl` (21.7 mm, closing with flexion).
- **pad-pad-pad:** `cfl_cont`.

**Scene** (`sim/drake/joint_kin.py`, the run_004 poses interpolated as rigid motions).
- Every pad sits on a rigid link 6 mm thick, the phalanx.
- The distal phalanx (pad, link, pin housing B), the bar and the 12 bridge capsules are bodies held at servo
  stiffness: Isaac Lab's XM335, K_q 5 N m/rad, D_q 0.08, armature 0.0031 kg m², reflected to a 20 mm lever, with the
  commanded velocity fed forward.
- The finger flexes 0 → 60 → 0° in 2 s, so a pinched object loads the servo instead of being crushed by a kinematic
  drive. An earlier kinematic drive crushed pinched objects through everything in both simulators.
- The frictionless object (sphere R10, cylinder R15, cube edge-down 20) is pressed at 1 or 5 N. It is either held by
  a spring at end / quarter / middle, or swept across the joint during the flexion. That makes 24 runs per design and
  simulator.

**Simulators.**
- **Drake (`joint_task.py`):** point contact with SAP. Pads at 1e4 N/m, the training pads' effective stiffness
  (0.59 mm at 5 N). Rigid parts and the object at 1e7 N/m with the near-rigid threshold off.
- **MJWarp (`mjw_joint_task.py`):** the training contact model on every geom.
- **Checker:** `joint_kin.contact_depths` runs on each simulator's own logged body poses.
- **Drake rigid parts must be boxes.** A sphere on a `Convex` corner gave 1–2 mm depth at 3–7 N. Rectangles are now
  boxes in both simulators. §11's rigid parts were already boxes and cylinders.

**Results** (`report/SiT/data/joint_task.json`, `joint_task_analyze.py`):

| | Drake reference: time with rigid overlap > 0.1 mm | MJWarp: same | MJWarp: rigid exposed at the surface | MJWarp: through a pad or bridge | MJWarp peak object speed p90 (Drake) |
|---|---|---|---|---|---|
| pad-rigid-pad (`rev_knuckle`) | 0.6% | **44.8%** | 43.8% | 1.0% | 0.24 m/s (0.07) |
| pad-void-pad (`rev`) | 0.3% | 20.8% | 20.2% | 0.7% | **0.48** (0.09); 1 run escaped through the joint |
| pad-void-pad (`cfl`) | 0.5% | 28.5% | 26.5% | 2.0% | 0.32 (0.13) |
| pad-pad-pad (`cfl_cont`) | 0.3% | **4.9%** | 3.3%* | 1.6% | 0.26 (0.10) |

\* `cfl_cont` exposes no rigid part. These samples go through the 2.5 mm bridge (capsules, radius 1.25 mm, below the
1.9 mm through-pad threshold).

- **The reference stays out of rigid parts** in about 99.5% of samples for every design: rigid overlap p90 ≤ 0.09 mm.
- **MJWarp is in nonphysical rigid overlap 4–9× more often with a discrete joint than with the continuous pad.** The
  pad-rigid-pad knuckle is worst: the object rides on a rigid surface that the training contact makes as soft as a
  pad.
- **The worst cases are alike** (p90 of the per-run maximum 2.2–3.0 mm; the checker saturates at a part's half
  thickness, 2 mm for pads and 3 mm for the bar). With a pinch at full flexion, MJWarp's pad relaxation lets the
  object reach the rigid parts behind a pad in every design, the continuous one included. A continuous surface
  removes exposed rigid parts. It does not remove the relaxation through a pad under high load (H1'').
- **Path deviation from Drake** (median / p90 of the per-run maximum) does not favour the continuous pad:
  knuckle 1.3 / 3.8, rev 2.3 / 8.2, cfl 3.6 / 4.5, cfl_cont 3.4 / 4.0 mm. Pad overlap under the pinch dominates it.

## 13. The full hand: where hand O exposes rigid structure at the PIP, and a continuous cover for it (2026-12-09)

**Model.** `sim/drake/hand_section.py` builds the index finger of hand O (`design/output/sim/study3/hands/cfl_q120_h3to7_h0.json`) as a planar section:
- The pads are the description's boxes.
- The rigid parts are its capsules: the proximal and distal bones, and the four-bar's driver and servo links (the bars).
- Each body is posed at any PIP flexion from the description's four-bar table.

**Test.** A disk of radius r approaches the crease along the bisector of the two pads' normals. The approach lines are offset −20 to +20 mm across. For each line we record whether the disk touches a rigid part first.

| q (deg) | r 3 mm | r 5 mm | r 10 mm |
|---|---|---|---|
| 0 | 14% (bars) | 4% (servo link) | 0 |
| 30, 60 | 0 | 0 | 0 |
| 90 | 16% (bars) | 10% (bars) | 0 |
| 105 | 26% | 19% | 4% |
| 120 | 28% | 20% | 4% |

**Findings.**
- Hand O exposes its four-bar in two places:
  - In extension, small objects pass through the 11.4 mm pad gap to the bars 9–14 mm below.
  - From 90° flexion on, the bars come out of the pads' envelope at the fold. This is the audit's link intrusion at 100–116° (H1').
- The gap closes by 60° (about 1.5 mm), so mid-flexion is safe.
- A bridge in the pads' plane fixes the extension case but not the fold:
  - Boxes extending the proximal pad forward and the distal pad backward, 6 + 6 mm, flat.
  - The fold needs the bars themselves covered.
- **Hand OC = O + bridge (6 + 6 mm) + 2 mm elastomer sleeves on the bars.** No disk of r ≥ 5 mm meets rigid structure first at any q. For r 3 mm, 1% of lines do at 120° (the distal bone).

**Rigid-simulator form.**
- The two bridge boxes sit on different phalanges. They overlap and slide past each other under the pad faces as the finger flexes:
  - From 2° on, they would intersect each other and the opposite pad.
  - So OC filters proximal-distal collisions. The pads themselves never meet between −10 and 120°.
- A bridge corner sticks out of the opposite pad's face by at most 0.77 mm, at 120°.

**Asset.**
- `sim/isaaclab/scripts/stay_in_touch/make_cover_hand.py` writes the OC description. New boxes end in `_pad`, so they take pad friction and the pad contact class.
- The task's pad profile stays on the six original pads only.
- OC is registered as hand key "OC", with the tasks `CoDe-Finger-Walk-OC` and its `-Eval`.
- A walk policy on OC is training under O's seed-20 protocol (`scripts/stay_in_touch/run_walk_cover.sh`), followed by the same penetration audit as O's.

## 14. Object-level count of unrealistic contacts; wrap and hook; pad thickness; covered bars (2026-12-09)

**Metric (replaces §12's time share).** For each run, the object either has or has not overlapped a rigid part by more than 0.1 mm (`joint_task_analyze.py`, `object_level`). An event is one contiguous stretch of such overlap, and its depth is the deepest overlap within it. A time share rewards brief, deep intrusions and penalises long, shallow ones; counting per object does not.

**Conditions added.**
- **Wrap:** the finger closes to 90° on an object held at the quarter or the middle point.
- **Hook:** the finger closes to 75° around a bar (R 5 mm) or a cylinder; the set point then drags it 8 mm towards the distal pad.
- **Pad thickness:** 2 mm pads (`JOINT_PAD_T_MM`).
- **`cfl_cover`:** `cfl_cont` plus 2 mm elastomer sleeves on the bar and the pin housings, the section version of hand OC.
- **`rev`** gets a clevis under the housing. A planar section has no sides, so a bar would otherwise slip below the joint.

**The Drake reference holds only for spheres and edge-down cubes.** A Drake cylinder lying parallel to a box edge (a line contact) reports a normal that does not separate the bodies, so the overlap persists: 0.5–0.8 mm at 3 N, the same at 1e7 and 1e9 N/m. Static presses on tilted boxes give 5 µm. This is the edge-normal problem (M2) inside the reference itself. Drake's nonzero rows below are all cylinders and bars. With spheres the reference is 0 in every task and design.

**MJWarp, share of runs with an unrealistic rigid contact | events per run | event depth p90.**

| design | squeeze / sweep, 4 mm pads | 2 mm pads | wrap + hook |
|---|---|---|---|
| pad-rigid-pad (`rev_knuckle`) | 75% \| 3.0 \| 2.4 mm | 75% \| 4.2 \| 2.4 | 100% \| 10.5 \| 2.5 |
| pad-void-pad (`rev`) | 46% \| 3.3 \| 2.4 | 50% \| 4.1 \| 2.4 | 81% \| 10.8 \| 2.6 |
| pad-void-pad (`cfl`) | 88% \| 6.5 \| 2.9 | 96% \| 8.2 \| 2.8 | 100% \| 17.1 \| 3.0 |
| pad-pad-pad (`cfl_cont`) | 46% \| 3.2 \| 2.1 | 83% \| 4.4 \| 2.0 | 100% \| 16.0 \| 3.0 |
| pad-pad-pad + covered bars (`cfl_cover`) | 46% \| **1.3** \| **1.0** | – | 100% \| **8.0** \| **1.9** |

Drake reference, spheres: 0 for every design and task.

**What this changes.**
- **Per object, the continuous pad is not a cure.**
  - In squeeze and sweep it ties the plain revolute (46%) and beats the knuckle (75%) and the discrete CFL (88%).
  - With 2 mm pads it rises to 83%.
  - At 75–90° (wrap, hook) every design reaches rigid parts in every run.
- The remaining contacts go through the pad or bridge under pinch loads: MuJoCo's relaxation (§7) lets the object sink through a few millimetres of elastomer. They are not exposures. In the crease-approach geometry `cfl_cont` exposes nothing at any q.
- **Covering the bars halves the events and the depth** (1.3 vs 3.2 events per run; p90 1.0 vs 2.1 mm). It cannot lower the share of runs: any pinch still reaches some rigid part through 2–4 mm of material.
- **The defensible claim:** a continuous, enveloping pad turns the training simulator's unrealistic contacts from exposed rigid contacts (direct hits, deepest, most frequent with a knuckle) into through-pad overshoots. These are shallower and fewer, and they scale with the elastomer thickness.
- **What would cure the through-pad overshoots:** thicker cover or MuJoCo contact tuning (stiffer solimp on the cover only, §9). No geometry change alone does it.

## 15. Off-pad vs through-pad with a force-aware pad allowance; the hand cover meets a learned policy (2026-12-09)

**Metric (`sim/drake/joint_task_realism.py`).**
- MJWarp now logs every object contact's depth, normal force and part class (`mjw_joint_task.py`).
- A pad, bridge or sleeve contact is unrealistic when it is deeper than the FEM pad compresses at that force, by more than 0.1 mm.
  - The FEM compression is a·F^b, fitted per material (silicone, TPU) and object on the 4 mm FEM pad's face.
  - It is scaled with the layer's thickness and capped at 75% of it.
  - It includes Drake's fixed 0.18 mm contact layer, so it is a generous allowance.
- A rigid-part contact is unrealistic when it is deeper than 0.1 mm. It is then split by what happened to the pad at the same sample:
  - **off-pad:** no pad is over-compressed, so the object left the pads' cover;
  - **through-pad:** a pad is over-compressed, so the object went through it.
- The Drake stiff reference gives how often the object really touches rigid structure.

**Squeeze and sweep, 4 mm pads, silicone allowance (TPU in brackets).**

| | off-pad rigid contact (runs) | Drake: rigid touched (runs) | through-pad (runs) | unrealistic pad compression (runs) |
|---|---|---|---|---|
| pad-rigid-pad (knuckle) | 75% (71%) | 75% | 71% (75%) | 75% (88%) |
| pad-void-pad (rev) | 46% (42%) | 50% | 46% (54%) | 75% (88%) |
| pad-void-pad (cfl) | 75% (67%) | 75% | 92% | 100% |
| pad-pad-pad (cfl_cont) | **21% (12%)** | 21% | 46% | 100% |
| pad-pad-pad + covered bars | **0%** | 0% | 46% | 100% |

- **Off-pad contact is geometric.** MJWarp's off-pad share follows the reference's rigid-touch share design by design: the object really reaches the rigid part. A continuous surface cuts it to about a fifth, and covering the bars removes it.
- **Through-pad and pad over-compression are not geometric.** Every design over-compresses pads in most runs; the training contact is linear in F while a real pad stiffens.
  - Through-pad stays at 46% for the continuous surfaces, the same as the plain revolute.
  - It rises to 88% with 2 mm pads (off-pad unchanged: 12–25% continuous, 0% covered).
- **Wrap and hook at 75–90°:**
  - Off-pad contact is 100% for every discrete surface and 94–100% for `cfl_cont`: the run_004 bar leaves the bridge's cover.
  - Covering the bars brings it to 50%.

**Zero-shot: hand O's walk policy (seed 20) on the cover variants (MJWarp, 1024 episodes).**

| hand | walked (mm) | dropped |
|---|---|---|
| O | 516 | 2.3% |
| OB (pads extended across the gap, face flush with the domed pad ends) | 530 | 0.6% |
| OC with 0.5 / 1 / 2 mm bar sleeves | 362 / 292 / −13 | 8.2 / 8.4 / 28% |

- Extending the pads does not hinder the walk; it drops the cylinder less often.
- Sleeving the bars degrades the policy monotonically with the sleeve's thickness. O's policy uses the bars, consistent with the audit's link intrusions at 100–116° (§12 of the audit notes, H1').
- The first OC run is void: its bridge sat at the pads' nominal face height and left a 1 mm ridge at the domed pad ends.
  - It did not learn (walked 1.6 mm after 200 iterations; O's seeds reach 420–480 mm).
  - It is archived as `walk_cover_v1_ridge`.
- OB and OC are now trained under O's protocol (`scripts/stay_in_touch/run_walk_hand.sh`).

## 16. Through-pad contact is a MuJoCo pinch artifact at the crease, not load and not speed (2026-12-09)

Squeeze and sweep, MJWarp, 4 mm pads, silicone allowance (`joint_task_realism.py`). Tags: `_padtpu` uses the
pad-only stiffening contact; `_cyc1.0` / `_cyc4.0` use flex cycles of 1 and 4 s (default 2 s, `JOINT_T_CYCLE`).

| design | through-pad runs: training | pad-only TPU contact (E12) | cycle 1 s | cycle 4 s | off-pad (all conditions) |
|---|---|---|---|---|---|
| rev | 46% | 42% | 38% | 50% | 42–46% |
| cfl | 92% | 88% | 62% | 75% | 71–75% |
| cfl_cont | 46% | 46% | 46% | 42% | 21% |
| cfl_cover | 46% | 46% | 42% | 42% | 0% |

- **The pad-only stiffening contact changes nothing in the tasks.** It is calibrated to the FEM curve and is stable in static presses (§14, `mj_pad_stiffening.py`). Pad contact forces in the tasks are mostly below 6 N (15–25 N in under 1% of contacts), where the calibrated and training curves coincide.
- **The flex speed changes nothing either.** Through-pad events are not an approach overshoot (v τ).
- **Where they occur.** The through-pad samples sit where a pad's end lies directly in front of a rigid part:
  - cfl_cont: the bar behind the distal pad's proximal end (409 of 748) or the last bridge capsule;
  - rev: the housing behind the distal pad (263 of 407);
  - cfl_cover: through the bar's sleeve (182 of 222).
  - The pad overlap there is 1.6–2.5 mm (median) at only 2–4 N per contact. Relaxation (Eq. 1) gives about 0.4 mm at that force.
- **The stiff Drake reference never shows it.** With the same pad stiffness (1e4 N/m) its sphere overlaps a pad by at most 0.9 mm in any run, for every design.
- **Conclusion.**
  - Through-pad is a training-simulator artifact of pinching at the crease, where a pad end and the rigid part behind it close on the object together. Its mechanism inside MuJoCo is open (E16).
  - The fix is plausibly geometric: no rigid part directly behind a pad end, or a cover thicker than the artifact's depth. Contact calibration does not help.
  - Off-pad contact is unchanged by the contact and speed conditions: 21% continuous, 0% covered.

## 17. Onset depth of rigid contacts: direct hits start deepest; every MJWarp rigid contact starts far deeper than the reference (2026-12-09)

`sim/drake/joint_task_onset.py`, MJWarp scripted tasks (per-contact logs). A rigid-contact event's onset depth is its depth at the first sample, about 4 ms after the contact appears. Events are split by whether the object was on a pad in the sample before.

| | handover events (from a pad), onset p50 / p90 | direct events, onset p50 / p90 | Drake stiff reference, onset p50 / p90 |
|---|---|---|---|
| squeeze / sweep, 4 mm | 0.11–0.23 / 0.39–0.63 mm | **0.45–0.56 / 0.70–0.82 mm** | 0.003 / 0.020 mm |
| wrap / hook | 0.24–0.36 / 0.45–0.82 mm | **0.40–0.70 / 0.73–1.38 mm** | 0.017 / 0.19 mm |

- **The "handover is born deep" hypothesis (SiT 0.4) is not supported.** A rigid contact reached from a pad starts shallower than one hit directly. The object comes off a pad slowly and is still partly carried by it.
- **Direct hits, the off-pad contacts, start deepest.** In the training simulator every rigid contact starts 30–150× deeper than in the stiff reference. The constraint resolves within its time constant, so a contact has already sunk that deep by the first sample after it appears.
- SiT 0.4 is restated: rigid contacts in the soft-constraint model are born deep at the approach speed. Off-pad direct hits are the worst case.

## 18. Geometric remedies for through-pad; the fingertip; wrap and hook with every rigid end covered (2026-12-09)

Conditions in `joint_kin.py` (environment flags):
- `JOINT_COVER_MM`: the sleeve thickness of `cfl_cover`;
- `JOINT_LINK_SETBACK_MM`: links stop short of the pads' joint ends;
- `JOINT_ENDCAP`: elastomer on the links' joint-side end faces (a what-if; it may intersect the bar near extension);
- `JOINT_TIPCAP`: every design's fingertip end covered by 3 mm of pad, as a real fingertip.

Metrics as in §15 (silicone allowance; MJWarp training contact).

**Squeeze and sweep.**

| | off-pad | through-pad |
|---|---|---|
| cfl_cover, 2 mm sleeves | 0% | 46% |
| + link setback 3 mm | 0% | 46% |
| **4 mm sleeves** | **0%** | **0%** |
| 6 mm sleeves | 0% | 0% |
| 4 mm sleeves + setback 3 mm | 0% | 0% |

- With 4 mm of elastomer over the bar and housings, the object never reaches a rigid part in the training simulator. The pinch artifact of §16 (1.6–2.5 mm) no longer gets through the cover.
- A setback of the links does nothing: the artifact is at the bar and housings, not the links.

**Wrap and hook (75–90°).**
- **Without a fingertip cover**, the remaining rigid contacts of `cfl_cover` (50%, with any sleeve) are at the bare fingertip end of the distal link. That end is not part of the joint; it is a simplification of the section. The joint-end caps change nothing.
- **With the fingertip covered in every design:**

| | off-pad (MJWarp) | Drake reference: rigid touched | through-pad |
|---|---|---|---|
| pad-rigid-pad (knuckle) | 100% | 100% | 81% |
| pad-void-pad (cfl) | 94% | 94% | 81% |
| pad-void-pad (rev) | 75% | 69% | 50% |
| pad-pad-pad (cfl_cont) | 56% | 50% | 69% |
| **pad-pad-pad + 2 mm sleeves** | **0%** | – | 62% |
| **pad-pad-pad + 4 mm sleeves** | **0%** | – | 56% |

**Findings.**
- **Off-pad contact is fully geometric and fully removable.** A continuous surface that also covers the bar, the housings and the fingertip leaves no rigid part for the object to reach, in every task including 90° wraps and hooks. The training simulator's shares track the stiff reference's for every other design.
- **Through-pad contact is removable by elastomer thickness under moderate pinch** (squeeze and sweep, 4 mm). It is not removable under deep-flexion pinch (wraps, hooks: 56% even with 4 mm). That remainder belongs to the contact model.

## 19. Learned policies on the full hand (SiT 2d), interim: M0 (O) vs M1 (OB) (2026-12-09)

**Protocol.** Each finger-walk policy was trained like O's seed 20 (`scripts/stay_in_touch/run_walk_hand.sh`): 200-iteration segments, stopped at a plateau.

**Audit.** The audit is the same for every policy:
- 64 deterministic episodes, eval seed 94000, in the training simulator;
- checked with `audit_check.py`, then compared per episode with `audit_compare.py`;
- an episode counts as unrealistic if the cylinder overlaps a rigid shape by more than 0.2 mm, or a pad by more than its thickness.

**Results** (`report/SiT/data/walk_audit_compare.json`):

| hand | walked (eval, mm) | episodes with unrealistic rigid contact | events / episode | depth p50 / p90 | bar contact (episodes, events) |
|---|---|---|---|---|---|
| M0 = O (seed 20, 3 segments) | 516 | 100% | 19.3 | 2.16 / 3.35 mm | 100%, 15.2 |
| M1 = OB (pads extended, seed 20, plateau at segment 3) | 538 | 100% | 14.4 | 1.84 / 2.40 mm | 100%, 14.0 |

**Findings.**
- Extending the pads across the gap keeps the task, with slightly more walk distance.
- It lowers events and depth, but the bars are still entered in every episode.
- This is what the planar analysis of hand O predicts (§13): the extension closes the gap at extension, and the bars come out of the pads' envelope past 90°, where the walk uses them (H24).
- The same holds at thresholds of 0.1, 0.5 and 1.0 mm.
- M3 = OC (bridge plus bar sleeves) is training under the same protocol.

## 20. The SiT hand is CoDe v1 (user, 2026-12-09)

**Source.**
- CoDe v1 is the current prototype: pivots 8 mm, pad extension e = 0, pads 4 mm. It is convergence run_004, balanced = most_coverage: C̄ 0.666, MA_wc 0.40, L_f 90.9 mm (report/prototype/prototype.md §3b).
- `design/scripts/stay_in_touch/make_sit_hand.py` turns the seed into hand parameters with the prototype track's mapping, left unchanged. It checks the fingertip against the finger's own sweep (3.5e-14 mm) and exports `design/output/stay_in_touch/hand/sit_hand_p8e0.json`.
- `sim/isaaclab/scripts/stay_in_touch/make_v1_hand.py` builds the Isaac Lab description, laid out as in Onshape v1:
  - the driver links (export `servo_link`, A′–B, turned by the PIP servo) are plates on both sides (y = ±8 mm, 3 mm thick);
  - the coupler (export `driver_link`, A–B′, kept clear of the servo body by the optimization) is one plate in the middle (4 mm thick);
  - all plates are 6 mm high and unbowed.
- Hand keys:
  - V1 (M0);
  - V1C (M3): the pads extended across the 21.7 mm gap, 11 + 11 mm, face flush with the domed ends.
- Renders: `report/SiT/figures/code_v1_render.png`.

**Exposure, crease approach (`hand_section.py` on the v1 export).**

| q | r 3 mm | r 5 mm | r 10 mm |
|---|---|---|---|
| 0 | 38% | 28% | 4% |
| 30 | 21% | 11% | 0 |
| 60 | 6% | 0 | 0 |
| 90–105 | 0 | 0 | 0 |
| 120 | 6% (distal bone) | 6% | 5% |

- Unlike hand O, CoDe v1 exposes its bars only through the wide extension gap. They do not come out past 90° (pivot 8 mm, e = 0).
- Extending the pads across the gap (V1C) brings every q to 0 except the distal bone at 120° (5–6%). Bar sleeves add nothing here.
- So for CoDe v1 the continuous pad alone is the cover (M1 = M3).

**Status and earlier results.**
- Walk policies for V1 and V1C are training under O's seed-20 protocol, each followed by the audit.
- Hand O's results (§13, §15, §19) stay as the audit of the prior work's hand.

## 21. Does the bridge have to bend? Flat sliding extensions vs a curved bridge (2026-12-10)

**Why the full hand uses flat extensions.** A rigid-body simulator cannot change a collider's shape.
- The full hand's continuous pad (V1C) is therefore two flat extensions, one on each phalanx (`cfl_slide` in `joint_kin.py`, 11 + 11 mm across the 21.7 mm gap).
- They overlap and slide past each other as the finger flexes.
- The section's `cfl_cont` is a bridge that bends: 12 capsules driven to the Bezier at every q.
- A bending bridge on the full hand would need extra driven joints per finger.
- MJWarp, scripted tasks, silicone allowance (§15).

| | squeeze / sweep: off-pad (reference) | through-pad | wrap / hook, fingertip covered: off-pad | through-pad |
|---|---|---|---|---|
| cfl (discrete) | 75% (75%) | 92% | 94% (94%) | 81% |
| **cfl_slide** (flat extensions) | 42% (38%) | 58% | 56% (56%) | 69% |
| cfl_cont (curved bridge) | 21% (21%) | 46% | 56% (50%) | 69% |
| cfl_cover (curved bridge + 2 mm sleeves) | 0 | 46% | 0 | 62% |
| **cfl_slide_cover** (flat + 2 mm sleeves) | **0** | 46% | **0** | 69% |

**Findings.**
- With flat extensions, the off-pad contacts are the bar at 55–60° flexion (1,290 samples, all on `bar_ab`). There the two extensions open a V, and the bar shows through it.
- The bending bridge covers that V, which halves off-pad contact in squeeze and sweep.
- In deep wraps the two are equal.
- With the bars sleeved, the flat extensions reach the bending bridge's result: no off-pad contact in any task, and the same through-pad shares.
- So the full hand needs no bending bridge. V1C = flat extensions plus sleeves on the coupler and the driver plates (`make_v1_hand.py`; one sleeve box per plate around its bowed extent).

## 22. The hand set for SiT 2: CoDe v1 with a palm, and a revolute pad-rigid-pad baseline (2026-12-10)

The user's decisions of 2026-12-10, and what each hand is in simulation (`scripts/stay_in_touch/make_v1_hand.py`,
descriptions in `sim/isaaclab/logs/stay_in_touch/hands/`; renders `report/SiT/figures/code_v1_collision.png`,
`code_v1_palm_pad.png`, `code_v1_rev_collision.png`). Earlier runs of V1 and V1C (linkage colliding, no palm pad) are
archived (`walk_V1_linkcol`, `_nopalm`, `_stairpalm`, `_nofe`) and are not compared with the runs below.

**Common to every hand.**

- **No linkage collision.** The driver and coupler links do not collide (0.2 mm placeholders). Rigid exposure is
  then the servo housings, the phalanx bones and the palm housing.
- **Palm pad.** 4 mm of elastomer under the heel's palmar face, x -64..24 mm (6 mm short of the MCP axes),
  y -62..12 mm, with one rectangular void for the thumb (x -38..-10, y -14..12 mm: the bounding box of the thumb's
  CMC and metacarpal sweep over their joint limits plus 2 mm, `palm_clearance.py`). It covers 89% of the footprint.
  The fingers' MCP bodies and proximal phalanges (servos included) clear it over abduction +-30 deg, MCP -10..100 deg
  and PIP 0..120 deg. The distal phalanges and the thumb's outer segments can still reach it (a fist); palm-finger
  pairs are filtered, so that contact is not simulated.
- **Servo colliders.** The PIP and the MCP flexion servo housings are convex colliders. Neighbouring MCP servos do
  not overlap at rest; they meet only near +30 deg abduction of both.

**The three joint surfaces.**

| Hand | Joint surface | Geometry |
|---|---|---|
| V1 (M0) | pad-void-pad | CoDe v1's discrete pads; the gap between the pad faces is 21.7 mm at q = 0 |
| V1C (M3) | pad-pad-pad | flat 11 mm extensions on both pads, sliding over each other (§21) |
| V1S (M3, Baoding) | pad-pad-pad | V1C with full-height extensions and elastomer on the servo housings |
| V1R | pad-rigid-pad | 2R-DD fingers: a fixed-axis PIP with its servo housing on the joint, standing 3.1 mm proud of the two pad faces, which are coplanar; pads 29.1 and 29.2 mm; the gap between the pad face ends is 22.2 mm at q = 0 |

V1R's finger is the 2R-DD, the serial 2R with the PIP servo on the joint, as the study's native search finds it at
CoDe v1's pad height (4 mm), required flexion 120 deg, finger length 90 mm and, as CoDe v1, the two contact faces
in one plane (`scripts/study/2r_dd.yaml` with `goal.alignment.contact_faces=true`; run
`design/output/stay_in_touch/2r_dd/revolute/2r_dd_sit_q120_h4_aligned`; exported by
`design/scripts/stay_in_touch/make_2r_dd_finger.py` to `design/output/stay_in_touch/hand/2r_dd_q120_h4.json`, which
`rev()` reads). The simulated finger takes the design code's solids, not hand-made numbers:

- **Links.** PIP axis 49.7 mm from the MCP flexion axis on the link line, distal phalanx 40.3 mm (finger 90.0 mm;
  CoDe v1 is 90.9 mm).
- **Pads.** Proximal pad from 9.5 to 38.6 mm (29.1 mm); distal pad from 11.1 to 40.3 mm past the axis (29.2 mm).
  Both are mounted 2.4 mm below the link line, their faces 6.4 mm below it, in one plane. Width 19 mm and thickness
  4 mm as CoDe v1.
- **Servo housing.** The XM335 body (D-shaped section, radius 9.5 mm, 25.5 mm long behind the shaft, 22 mm deep)
  is fixed to the proximal phalanx with its shaft on the PIP axis and its body laid back 45 deg dorsally. It is a
  rigid convex collider. Its round front reaches 9.5 mm below the link line, so it stands 3.1 mm proud of both
  faces at q = 0: the joint surface is pad-rigid-pad with a protruding rigid housing, neither flush nor recessed.
- **Bones and masses.** 4 mm capsules along each phalanx, moved 1.6 mm dorsally so that each lies on the back of
  its pad as CoDe v1's do. Masses are CoDe v1's proximal 39 g and distal 10 g; the two dropped 3 g links are not
  redistributed.

| q_pip (deg) | 0 | 30 | 60 | 90 | 120 |
|---|---|---|---|---|---|
| gap between the pad face ends (mm) | 22.2 | 18.1 | 12.8 | 6.6 | 0.01 |
| distal pad to servo housing (mm) | 1.9 | 1.9 | 1.9 | 1.9 | 1.9 |

The design's q_max is 120.0 deg: the pads meet at 120.1 deg, and the distal pad stays clear of the housing over that range. The
The palm pad keeps V1's void: the
clearance rule run on V1R's own MCP bodies and proximal phalanges gives the same rectangle. The walk and ball start
range and targets scale with where the proximal pad ends, 38.6 / 44 = 0.877 (V1: 0.905), so the far target stays
just past the pad's end as on V1.

A first 2R-DD design, searched with the study's default of independent pad depths, had its proximal face 4.3 mm
lower than its distal one; it was replaced by the aligned design above so that both hands have coplanar faces.
The first V1R (CoDe v1's pads on a fixed axis 8 mm under the faces, with a rigid knuckle flush with the pads) was
replaced because it gave the revolute finger the CFL's pad coverage.

| Finger | Pads l_p + l_d (mm) | L_f (mm) | (l_p + l_d) / L_f | Design C-bar |
|---|---|---|---|---|
| CoDe v1 (CFL) | 39.8 + 29.4 | 90.9 | 0.761 | 0.666 |
| 2R-DD (V1R) | 29.1 + 29.2 | 90.0 | 0.648 | 0.717 |

The two C-bar values come from different rule sets (CoDe v1 from the prototype optimization, the 2R-DD from the
study's) and are not a comparison of the mechanisms; the pad length over finger length is what the simulated
hands differ by.

**Checks.** Baoding at zero action for 2 s: both balls rest on the palm pad at 17.4 mm (radius 17.5 mm), no motion,
on V1, V1S and V1R. A 2 mm crown across the palm pad's 74 mm width made it a dome the balls rolled off within 0.5 s,
so only the fingers' pads are crowned. V1C at 4096 environments fits the GPU with the added colliders.

**First result.** Walk on V1, seed 20, segment 1 (200 iterations): 256.5 mm walked (mean of evaluation seeds 94000
and 95000). The same task on the earlier V1 with unscaled targets gave -20 mm.

**Queue (seed 20).** Walk V1, walk V1C, ball V1, ball V1C, Baoding V1, Baoding V1S, then walk, ball and Baoding on
V1R; each walk and ball run is followed by its penetration audit.

## 23. Finger walk on the hand set, by region of the hand (2026-12-10, in progress)

Each run: seed 20, 200-iteration segments until the walked distance gains less than 5%, then the penetration audit
of the released policy (64 deterministic episodes, one cylinder each; `audit_walk.py`, `audit_check.py`). The audit
is read per object and per region (`scripts/stay_in_touch/audit_regions.py`, data `report/SiT/data/walk_*_regions.json`):
an event is a run of contiguous steps in which the cylinder overlaps a rigid shape by more than 0.2 mm (off-pad) or a
pad by more than its 4 mm thickness (through-pad). Rigid shapes are grouped as `mcp` (the MCP bone and the MCP
flexion servo housing, at the proximal pad's start), `pip` (the phalanges' bones and the PIP servo housing, at and
around the PIP joint) and `palm`. The linkage does not collide and is left out.

**V1 (pad-void-pad).** Walked 256.5, 349.7, 386.7, 400.4 mm after segments 1 to 4 (plateau at 4).

| | any | off-pad | mcp | pip | palm | through-pad |
|---|---|---|---|---|---|---|
| episodes with an event | 100% | 100% | 100% | 78% | 0% | 92% |
| events per episode | 12.7 | 11.1 | 9.2 | 2.7 | 0 | 4.2 |
| event depth p50 (mm) | 0.63 | 0.66 | 0.54 | 1.62 | - | 1.25 |
| event depth p90 (mm) | 3.60 | 3.51 | 2.95 | 4.16 | - | 4.62 |
| share of steps | 19.6% | 18.6% | 15.8% | 4.1% | 0% | 5.0% |

Two things stand out.

- **Most off-pad events are at the MCP, not the PIP.** The cylinder meets the MCP flexion servo housing where the
  proximal pad starts, in every episode (9.2 events per episode). The MCP is a fixed-axis joint with its servo on the
  axis in every hand of the set, so this is a pad-rigid-pad junction (palm pad, servo housing, proximal pad) that the
  PIP's morphology cannot change. It has to be reported separately, or it hides the PIP comparison.
- **The PIP region is entered in 78% of the episodes** (2.7 events per episode), and its events are the deepest
  (p50 1.62 mm). This is the number the PIP's joint surface should change: V1C and V1R follow.

**V1C (continuous pad): the trained policy is a different gait, and it is worse.** Walked 306.8, 420.7, 467.6,
488.9 mm after segments 1 to 4 (plateau at 4). Its own audit:

| | any | off-pad | mcp | pip | palm | through-pad |
|---|---|---|---|---|---|---|
| episodes with an event | 100% | 100% | 100% | 100% | 0% | 100% |
| events per episode | 17.0 | 15.4 | 9.9 | 12.1 | 0 | 13.7 |
| event depth p50 (mm) | 4.49 | 4.31 | 3.92 | 3.21 | - | 3.86 |
| event depth p90 (mm) | 7.59 | 7.44 | 7.00 | 7.14 | - | 7.19 |
| share of steps | 63.4% | 59.0% | 28.6% | 49.0% | 0% | 52.3% |

The cause is the policy, not the pad. V1's policy keeps the cylinder level on the three proximal pads (axis tilt out
of the pad plane: p50 0.5 deg, p95 8.9 deg). V1C's policy rolls it tilted (p50 10.4 deg, p95 27.8 deg), so one end
of the cylinder digs 6 to 13 mm into a proximal pad and the bone under it. The reward has no term for penetration or
tilt, so nothing stops a seed from finding this gait; one seed per hand cannot say whether the hand invites it.

**Same policy, other hand (cross-play).** Each released policy was run on both hands (same 64 reset seeds;
`logs/stay_in_touch/walk_cross/`, data `report/SiT/data/walk_v1_v1c_cross_regions.json`). Walked distance and tilt
are from the audit episodes.

| hand | policy | walked (mm) | tilt p95 (deg) | pip: episodes | pip: events/ep | pip: step share | mcp: events/ep | through-pad: events/ep |
|---|---|---|---|---|---|---|---|---|
| V1 | V1's | 405 | 8.9 | 78% | 2.7 | 4.1% | 9.2 | 4.2 |
| V1C | V1's | 400 | 6.9 | 66% | 1.8 | 2.6% | 8.9 | 3.1 |
| V1 | V1C's | 132 | 23.4 | 100% | 9.3 | 37.8% | 6.4 | 9.6 |
| V1C | V1C's | 373 | 27.8 | 100% | 12.1 | 49.0% | 9.9 | 13.7 |

- **With V1's policy, the continuous pad lowers the PIP-region events and leaves the MCP alone.** Paired over the 64
  episodes (bootstrap 95% interval of the per-episode difference, V1C minus V1): PIP events -0.97 [-1.63, -0.30],
  PIP step share -1.6 points [-3.1, -0.2], through-pad events -1.17 [-2.05, -0.25]; MCP events -0.28 [-1.14, +0.61].
  The MCP is the same geometry in both hands, so it is the control, and it does not move. The walked distance is the
  same (405 and 400 mm).
- **The policy changes the count far more than the hand does.** V1C's tilted gait gives 9 to 12 PIP events per
  episode on either hand, and on V1 it walks a third of the distance (it leans on the extensions).

What this supports: under one fixed controller, filling the PIP void removes about a third of the PIP-region events
at no cost in the task. What it does not support: that a policy trained on the continuous hand makes fewer
unrealistic contacts; here it makes more. Limits: one seed per hand, one policy per comparison, 64 episodes, and
paired episodes share only the reset.

**Ball rolling, V1.** Walked 68.4, 100.2, 137.5, 170.8, 204.7 mm after segments 1 to 5 (still rising at the
5-segment cap). The ball does not reach the PIP region: 0% of the 64 episodes have a PIP event. The only off-pad
events are light touches of the MCP servo housing (61% of episodes, 1.2 events per episode, depth p50 0.25 mm,
0.4% of steps); through-pad in 9% of episodes. With no PIP events in V1 this task cannot show a difference at the
PIP; it stays as a check that V1C and V1R do not add events.

**Ball rolling, V1C, and cross-play.** V1C walked 105.7, 155.0, 194.6, 216.2, 229.6 mm after segments 1 to 5.
Data `report/SiT/data/ball_v1_v1c_cross_regions.json`; walked distance from the audit episodes.

| hand | policy | walked (mm) | mcp: episodes | mcp: events/ep | pip: episodes | through-pad: episodes | share of steps with any event |
|---|---|---|---|---|---|---|---|
| V1 | V1's | 151 | 61% | 1.2 | 0% | 9% | 0.5% |
| V1C | V1's | 16 | 19% | 0.2 | 0% | 0% | 0.1% |
| V1 | V1C's | 6 | 47% | 0.8 | 8% | 27% | 0.4% |
| V1C | V1C's | 218 | 100% | 6.8 | 3% | 89% | 3.3% |

- The cross-play does not hold here: each policy moves the ball 6 to 16 mm on the other hand, so the off-diagonal
  rows count events of a ball that barely moves and compare nothing.
- On its own policy V1C again has more events than V1 (MCP servo touches 6.8 against 1.2 per episode, through-pad
  in 89% against 9% of episodes), all shallow (depth p50 0.37 mm), while rolling the ball 44% farther. As in the
  walk, the events follow what the policy does, and the PIP region is nearly untouched in both hands.

The ball task gives no evidence for or against the continuous pad at the PIP.

**Walk, V1R (2R-DD, pad-rigid-pad).** Walked 61.5, 76.6, 81.5, 118.8, 130.7 mm after segments 1 to 5 (still
rising at the cap; 117 mm in the audit episodes). Data `report/SiT/data/walk_v1r_cross_regions.json`.

| hand, own policy | walked (mm) | pip: episodes | pip: events/ep | pip: depth p50 (mm) | pip: step share | mcp: events/ep | through-pad: events/ep |
|---|---|---|---|---|---|---|---|
| V1 | 405 | 78% | 2.7 | 1.62 | 4.1% | 9.2 | 4.2 |
| V1C | 373 | 100% | 12.1 | 3.21 | 49.0% | 9.9 | 13.7 |
| V1R | 117 | 100% | 17.1 | 0.84 | 11.6% | 3.6 | 11.0 |

- V1R has the most PIP-region events (17.1 per episode, in every episode) while walking the least: the cylinder
  meets the PIP servo housing and the bones around the joint, which stand between the two pads. Against V1 this is
  6 times the events over 0.3 times the distance.
- Cross-play with V1 does not hold: V1's policy moves the cylinder 8 mm on V1R, V1R's 3 mm on V1 (different PIP
  transmission), so those runs compare nothing. With V1's policy the cylinder sits almost still on V1R and still
  counts 27 shallow PIP events per episode (depth p50 0.37 mm): the housing is touched whenever the cylinder rests
  near the joint.
- Limits: one seed, and V1R's run had not converged at the 5-segment cap.

**Where the evidence stands (walk, seed 20).** The CFL hand V1 has fewer PIP-region events than the 2R-DD hand V1R
by a wide margin, each on its own policy. The continuous extension (V1C against V1) helps only under a fixed policy
(a third fewer PIP events) and is worse on its own policy because of the tilted gait.

**Ball rolling, V1R.** Walked 137.2, 173.6, 191.9, 197.7 mm after segments 1 to 4 (plateau at 4). Data
`report/SiT/data/ball_v1r_regions.json`. Each hand on its own policy:

| hand | walked (mm) | pip: episodes | pip: events/ep | pip: depth p50 (mm) | mcp: events/ep | through-pad: episodes |
|---|---|---|---|---|---|---|
| V1 | 151 | 0% | 0 | - | 1.2 | 9% |
| V1C | 218 | 3% | 0.03 | 3.27 | 6.8 | 89% |
| V1R | 199 | 100% | 8.9 | 0.28 | 0 | 100% |

The ball touches V1R's PIP-region rigid shapes in every episode (8.9 events per episode, shallow), and in none or
almost none on the two CFL hands, at a comparable rolled distance. This is the second task in which the 2R-DD hand
has the PIP-region contacts and the CFL hands do not.

**Baoding.** V1 and V1S stopped at iteration 6 on a NaN reward (the torque penalty was the one term that did not
guard a non-finite state; guarded in `tasks/baoding/mdp.py`, reruns queued). V1R ran its 600 iterations and did not
learn the task: 0.027 turns per episode, 27% of episodes end with a ball lost. The task needs work (reward or
curriculum) before it can compare hands.

Next: more seeds per hand for the walk (is the tilted gait a seed or the hand?; seeds 21 and 22 queued), and the
same cross-play for V1R when its run finishes. Ball V1C, V1R and the Baoding runs are queued.

## 24. Finger walk without learning: a scripted controller on the hand set (2026-12-10)

RL paused (user). The question: can one hand-independent feedback law replace the policy, so the hands are compared
under the same controller. Code: `scripts/stay_in_touch/scripted_walk.py`, run by `audit_walk.py --scripted`
(Isaac Lab, Newton MuJoCo-Warp, the walk's Eval environments). Data `report/SiT/data/scripted_walk_regions.json`.

**What the trained policy does (V1, one episode unrolled).** It is not a quasi-static roll. Two fingers strike the
cylinder toward the MCP (it leaves the pads by up to 7 mm), it runs to x = 5 mm and meets the MCP servo housing,
comes back with the fingers open, and is struck again. The MCP events of §23 are this turn-around.

**The pads are domed (1 mm).** The proximal pads are level (0.09 deg), but on the joint-side half of the dome a
free cylinder rolls toward the PIP joint by itself (37 to 48 mm in 0.2 s).

**Two quasi-static laws that did not work.** (1) Closing the wedge between the two pad faces to push the cylinder
toward the MCP, and (2) strokes ended by touch force (approach until 1 N, turn, lift): on every hand the cylinder
stops at x = 32 to 34 mm with the touch force rising to 5 to 11 N, and the lifting fingers carry it back 2 mm. The
task's MCP-side target (18 mm) is not reached without striking the cylinder.

**The same slow command on the three hands** (close to 50 deg at 30 deg/s, open to 0 at 6 deg/s; 16 episodes):

| hand | where the cylinder comes to rest | height | distal touch force | rigid overlap > 0.2 mm |
|---|---|---|---|---|
| V1 | x = 47 to 50 mm, in the void at the PIP, held between the two pads' ends | 4.5 mm lower | 39 N per finger, the fingers stopped at 19 deg | none (pad ends only, up to 1.75 mm) |
| V1C | x = 41 mm on the pads; closing to 50 deg moves it from 46 to 40 mm | unchanged | 0 N | none (pads only, up to 0.8 mm) |
| V1R | x = 36.5 mm, against the PIP servo housing; does not move | unchanged | 0 N | PIP housing, 81% of episodes |

- V1's void catches the cylinder and the fingers cannot get it out: opening leaves it there, closing squeezes it
  with the servos' full torque. The contact stays on the pads' ends, so this is a function loss, not a rigid
  contact.
- V1R's housing stops the cylinder before the joint; the distal pads never reach it.
- V1C is the only hand on which the cylinder stays on pad faces and answers the flexion.

**Position feedback (integrator on the target error, targets 38 and 44 mm, 64 episodes) fails on all three.** V1:
caught in the void at 49 mm, command saturated at 120 deg. V1R: fixed at 36.5 mm. V1C: with these gains the
cylinder is not held; it crosses the dome's top and ends at the MCP (x = -1 mm). Rigid events: V1 PIP 3% and MCP
23% of episodes, V1C MCP 55% (the cylinder resting on the MCP housing), V1R PIP 84%.

Where this stands: the slow sweep separates the three joint interfaces with one command and no policy, and is the
clearest statement so far of what the continuous pad changes (the object stays on pad faces and can be moved by the
flexion). A closed-loop walk without learning is not there yet: the task as defined needs a strike, and the
integrator is not tuned for V1C.

## 25. Grasp cycle on the hand set: the same motion, contacts only (2026-12-10)

The user's point: what matters is how few unrealistic contacts a hand makes, not whether a task succeeds. So the
hands get one motion that uses the proximal and distal pads together, with no target and no learning
(`scripted_walk.py`, `cycle=1`): every finger flexes at 60 deg/s until its own distal touch force passes 1 N, the
grasp is held 0.5 s, the fingers open to 0 and rest 0.3 s, and the cycle repeats for 10 s. The object is enclosed
by the two pads and released, and moves over the PIP joint in between. Walk and ball Eval environments (MCP locked,
palm up), 64 episodes each, object radius set with `audit_walk.py --radius_mm`. Events as in §23 (rigid overlap
> 0.2 mm; through-pad > 4 mm). Data `report/SiT/data/grasp_cycle_regions.json`, runs `logs/stay_in_touch/grasp/`.

PIP-region rigid contact (episodes with an event; events per episode; share of steps):

| object | V1 (pad-void-pad) | V1C (continuous pad) | V1R (2R-DD, pad-rigid-pad) |
|---|---|---|---|
| cylinder R 10 mm | 89%; 2.9; 16.1% | 0%; 0; 0% | 100%; 3.7; 19.3% |
| cylinder R 15 mm | 0%; 0; 0% | 0%; 0; 0% | 94%; 6.4; 20.3% |
| cylinder R 20 mm | 0%; 0; 0% | 0%; 0; 0% | 100%; 4.3; 45.9% |
| ball R 15 mm | 0%; 0; 0% | 0%; 0; 0% | 14%; 0.1; 0.0% |
| ball R 20 mm | 0%; 0; 0% | 0%; 0; 0% | 28%; 0.3; 0.1% |

The object's lowest height above the proximal face (1st percentile, mm) shows the void:

| object | V1 | V1C | V1R |
|---|---|---|---|
| cylinder R 10 mm | -5.4 | 8.7 | 8.7 |
| cylinder R 15 mm | 9.1 | 13.9 | 13.9 |
| cylinder R 20 mm | 16.0 | 18.9 | 19.2 |
| ball R 15 mm | 7.9 | 12.7 | 12.7 |
| ball R 20 mm | 14.5 | 17.9 | 18.0 |

- **V1C has no PIP-region rigid contact with any of the five objects** (0 of 320 episodes), and no through-pad
  event. Its only rigid event is the 20 mm cylinder resting on an MCP servo housing (11% of episodes, 0.1 per
  episode).
- **V1R touches the PIP servo housing with every cylinder** (94 to 100% of episodes, 20 to 46% of the steps: the
  cylinder rests against it) and with the balls in 14 to 28% of the episodes. Depths are shallow (p50 0.22 to
  0.50 mm): this is a rigid surface in the contact path, not a penetration artifact.
- **V1's void takes the object in.** Every object sits 3 to 5 mm lower than on V1C, and the 10 mm cylinder goes
  below the pad face (-5.4 mm) onto rigid shapes in 89% of the episodes. With the larger objects the contact stays
  on the two pads' ends, so no rigid event is counted, but the grasp differs: V1 runs 7 to 8 short cycles per
  episode with the cylinders where V1C and V1R run 3, because the fingers meet the sunken cylinder at once.
- MCP and palm rigid events are absent (0 to 3% of episodes) apart from the one case above: unlike the RL walk,
  nothing here throws the object at the MCP.

What this supports: under one hand-independent motion, the continuous pad is the only interface on which the object
meets pad faces alone, for every object tried; the void fails for small objects and changes the grasp for the
others; the rigid joint is in the contact path for all. Limits: one motion, MCP locked, palm up, five objects, one
simulator, no hardware yet.

## 26. Grasp cycle under other contact parameters: which results depend on the simulator's settings (2026-12-10)

A stand-in for the sim-to-real question that needs no hardware: a result that changes when the contact parameters
change is a result the simulator's settings decide, and the real pad's friction and stiffness are not known to that
accuracy. The grasp cycle of §25 (cylinders R 15 and 10 mm, 64 episodes, same initial states) is rerun with the pad
friction at 0.8 and 1.8 (nominal 1.3), the contact time constant at 0.006 s (stiff) and 0.024 s (soft; nominal
0.012 s), and once unchanged (`repeat`: the GPU solver's run-to-run floor). Data:
`report/SiT/data/grasp_cycle_contact_sensitivity.json`; runs in `logs/stay_in_touch/grasp_sens/`.

Episodes with PIP-region rigid contact:

| cylinder | hand | nominal | repeat | mu 0.8 | mu 1.8 | stiff | soft |
|---|---|---|---|---|---|---|---|
| R 15 mm | V1 | 0% | 2% | 2% | 0% | 2% | 2% |
| R 15 mm | V1C | 0% | 0% | 0% | 0% | 0% | 0% |
| R 15 mm | V1R | 94% | 89% | 88% | 97% | 97% | 92% |
| R 10 mm | V1 | 89% | 88% | 89% | 91% | 53% | 100% |
| R 10 mm | V1C | 0% | 0% | 0% | 0% | 0% | 0% |
| R 10 mm | V1R | 100% | 100% | 100% | 100% | 100% | 98% |

Mean distance of the cylinder from its place in the nominal run, same episode and step (along the finger; mm):

| cylinder | hand | repeat | mu 0.8 | mu 1.8 | stiff | soft |
|---|---|---|---|---|---|---|
| R 15 mm | V1 | 0.31 | 22.6 | 2.16 | 0.48 | 0.61 |
| R 15 mm | V1C | 1.83 | 18.4 | 6.55 | 2.60 | 2.09 |
| R 15 mm | V1R | 0.04 | 19.7 | 0.08 | 0.07 | 0.16 |
| R 10 mm | V1 | 0.15 | 2.05 | 0.19 | 0.51 | 0.35 |
| R 10 mm | V1C | 1.74 | 7.76 | 3.32 | 2.40 | 2.21 |
| R 10 mm | V1R | 0.01 | 1.58 | 0.02 | 0.03 | 0.10 |

- **V1C's contact class does not depend on the parameters**: no PIP-region rigid contact and no through-pad event
  in any of the 10 runs here (640 episodes), as in §25.
- **V1's does, for the small cylinder**: whether it reaches the rigid shapes in the void goes from 53% (stiff) to
  100% (soft) of the episodes, and its lowest height from -2.8 to -5.2 mm. The simulator's stiffness decides how
  far the object sinks into the void.
- **V1R keeps the PIP servo housing in the contact path** in 88 to 100% of the episodes whatever the parameters.
- **The trajectory is not more repeatable on V1C; it is less.** The cylinder's place moves least on V1R (0.01 to
  0.16 mm, friction 0.8 aside), where it rests against the rigid housing, and on V1 where it sits in the void. On
  V1C it lies free on a flat pad: 1.7 to 1.8 mm between two identical runs, 2 to 7 mm across parameters. Its height
  moves little (0.05 to 0.5 mm).
- Friction 0.8 changes the task on every hand: the cylinder is squeezed out toward the MCP (x about 10 mm), the
  fingers close to 120 deg, and it ends on an MCP servo housing in 17 to 23% of V1 and V1C episodes (67% on V1R).

What this supports: on the continuous pad, which surfaces carry the contact is the same under every parameter set
tried, so a simulation of V1C does not rely on the rigid-shape contacts and the void depth that the parameters move.
What it does not support: that the object's motion on V1C is less sensitive to the contact model. A rigid stop
fixes the object's place better than a pad does. Whether either carries over to hardware is not shown here.

## 27. First grasp of the cycle: what the simulation predicts for a hardware check (2026-12-10)

From the runs of §25 and §26: the state 0.4 s into the first hold (cylinder placed at x about 32 mm, fingers closing
at 60 deg/s until each distal pad reads 1 N). Median over 64 episodes, the interquartile range over the initial
placements in brackets, and the range of the median over the parameter sets without friction 0.8 (which changes the
task, §26). Data: `report/SiT/data/grasp_cycle_first_grasp_predictions.json`.

| cylinder | hand | PIP flexion at touch [deg] | over parameters | cylinder x [mm] | over parameters | height [mm] | over parameters |
|---|---|---|---|---|---|---|---|
| R 15 mm | V1 | 72.0 (2.6) | 37.1 to 72.9 | 33.8 (0.8) | 33.8 to 42.7 | 14.1 (0.1) | 13.4 to 14.2 |
| R 15 mm | V1C | 72.3 (3.3) | 57.3 to 72.4 | 33.7 (0.9) | 33.6 to 37.9 | 14.1 (0.1) | 13.7 to 14.2 |
| R 15 mm | V1R | 68.8 (0.5) | 68.0 to 70.1 | 35.7 (0.1) | 35.5 to 36.0 | 14.0 (0.1) | 13.8 to 14.1 |
| R 10 mm | V1 | 32.5 (8.1) | 32.1 to 33.0 | 45.5 (1.5) | 45.4 to 45.8 | 6.4 (1.3) | 5.7 to 6.7 |
| R 10 mm | V1C | 69.6 (2.7) | 64.2 to 72.6 | 38.1 (0.4) | 37.7 to 39.3 | 8.8 (0.1) | 8.5 to 8.9 |
| R 10 mm | V1R | 77.9 (0.5) | 77.6 to 79.7 | 37.4 (0.1) | 37.2 to 37.5 | 8.7 (0.1) | 8.5 to 8.8 |

- The clearest prediction to test on the CoDe v1 prototype with and without the TPU bridge: with the 10 mm cylinder
  the void hand closes on it at about 33 deg with the cylinder at x 45 mm and 2.4 mm lower; the bridged hand closes
  at about 70 deg with the cylinder at 38 mm on the pad face.
- On V1 that grasp also depends most on where the cylinder was placed (flexion spread 8 deg, height 1.3 mm), on
  V1C less (2.7 deg, 0.1 mm), on V1R least (0.5 deg, 0.1 mm).
- High friction (1.8) moves the touch earlier on the two CFL hands with the 15 mm cylinder (V1 37 deg, V1C 57 deg),
  not on V1R. As in §26, the pad hands' object motion is the more parameter-dependent one; the rigid stop's is not.

These are predictions, not a sim-to-real result: no hardware number is in this table.

## 28. Impossible states, not non-ideal contacts: recount by depth, tilted hand, square bars over the joint (2026-12-10)

The criterion changed (user, 2026-12-10; `paper-iros/north-star.md`, "The criterion"): what is looked for is the
state that cannot happen in reality, kept apart from a contact that is non-ideal but real. Touching a rigid housing
is real; overlapping it by more than a contact tolerance is not. §23 to §27 counted both at 0.2 mm; from here the
overlap with rigid parts is reported at 0.2, 0.5 and 1 mm, and the pad overlap against the pad's thickness (4 mm).
§26's trajectory spread and §27's predictions are not the criterion.

**Recount of §25 and §26** (share of episodes whose deepest rigid overlap passes the depth):

| hand | runs | episodes | > 0.2 mm | > 0.5 mm | > 1 mm | deepest | through a pad |
|---|---|---|---|---|---|---|---|
| V1 | §25 | 320 | 18% | 11% | 4% | 2.87 mm | 1% |
| V1 | §26 | 640 | 44% | 29% | 12% | 2.91 mm | 3% |
| V1C | §25 | 320 | 2% | 0% | 0% | 0.50 mm | 0% |
| V1C | §26 | 640 | 2% | 0% | 0% | 0.97 mm | 0% |
| V1R | §25 | 320 | 67% | 5% | 0% | 0.77 mm | 0% |
| V1R | §26 | 640 | 97% | 16% | 1% | 1.23 mm | 0% |

V1R's contact with the PIP servo housing is frequent and shallow (mostly 0.2 to 0.5 mm): a real contact at the
simulator's relaxation depth. The void's are the deep ones.

**Tilted hand** (`audit_walk.py --tilt_deg`: gravity pitched 10 deg about the face's y; tips down with the fingers
opening to 30 deg only, `open_to_deg=30`, so the distal pads catch the cylinder and it crosses the PIP joint both
ways every cycle; tips up with full opening). Episodes with rigid overlap > 0.5 mm; data
`report/SiT/data/grasp_cycle_tilt_depth.json`:

| tilt | cylinder | V1 | V1C | V1R | where |
|---|---|---|---|---|---|
| tips down | R 10 mm | 0% | 3% | 16% | PIP region (V1C: the distal bone at the fingertip) |
| tips down | R 15 mm | 0% | 2% | 11% | PIP region |
| tips up | R 10 mm | 6% | 14% | 20% | MCP servo housing |
| tips up | R 15 mm | 3% | 2% | 12% | MCP servo housing |

No rigid overlap passes 1 mm on any hand. Tips up, the cylinder rolls onto the MCP servo housing on every hand
(69 to 100% of episodes at 0.2 mm): what is done at the PIP does not change it. Tips down with R 15 mm, 3% of the
episodes pass through a pad on V1 and on V1C (5.97 and 4.09 mm).

**Square bars over the joint** (`--shape box|diamond`, a bar of side 2 x radius, 70 mm long, across the three
fingers, which move as one, `sync=1`; started over the PIP joint, `--start_mm 36 50`; `audit_check.py` measures the
hand's surface points against the bar itself). Share of episodes by deepest rigid overlap; data
`report/SiT/data/grasp_cycle_bar_depth.json`:

| object | hand | > 0.2 mm | > 0.5 mm | > 1 mm | deepest | through a pad | lowest height (median) |
|---|---|---|---|---|---|---|---|
| bar 10 mm, face down | V1 | 78% | 58% | 34% | 2.31 mm | 2% | -7.6 mm |
| | V1C | 0% | 0% | 0% | 0.00 mm | 0% | 3.6 mm |
| | V1R | 94% | 36% | 0% | 0.75 mm | 0% | 3.9 mm |
| bar 10 mm, edge down | V1 | 59% | 38% | 17% | 4.94 mm | 0% | -7.3 mm |
| | V1C | 0% | 0% | 0% | 0.00 mm | 0% | 3.9 mm |
| | V1R | 89% | 53% | 11% | 1.44 mm | 0% | 3.9 mm |
| bar 20 mm, face down | V1 | 2% | 2% | 2% | 1.31 mm | 6% | 2.1 mm |
| | V1C | 0% | 0% | 0% | 0.10 mm | 2% | 9.2 mm |
| | V1R | 100% | 42% | 23% | 2.85 mm | 0% | 10.0 mm |
| cylinder R 5 mm | V1 | 3% | 0% | 0% | 0.45 mm | 0% | -9.9 mm (falls through the void: every episode ends) |
| | V1C | 0% | 0% | 0% | 0.00 mm | 0% | 3.6 mm |
| | V1R | 100% | 19% | 0% | 0.62 mm | 0% | 3.6 mm |

- **With an angular object at the joint the three surfaces separate far more than with cylinders.** V1C: no rigid
  overlap in 256 episodes (deepest 0.10 mm). V1: the 10 mm bar goes into the void and overlaps the rigid shapes there
  by more than 1 mm in 17 to 34% of the episodes, up to 4.9 mm. V1R: the bar is pressed on the PIP servo housing,
  more than 1 mm deep in 11 to 23% of the episodes with the edge-down and the 20 mm bar.
- A 10 mm cylinder falls through V1's void (a real event if the opening is that wide: non-ideal, not impossible).
- V1C's one remaining event is the 20 mm bar through a pad in 2% of the episodes (4.10 mm against 4 mm).
- Limit of the measure: a bar's edge pressing into a large flat rigid face is seen only through that face's sample
  points, so edge overlaps are understated rather than overstated.

**Where V1C still reaches an impossible state** (§25, §26, tilt; rigid overlap > 0.3 mm or through a pad):

| where | episodes | deepest | when |
|---|---|---|---|
| MCP servo housing (the proximal pad's start) | 29 | 0.97 mm | PIP flexion 117 to 118 deg; the 20 mm cylinder, and friction 0.8 |
| distal bone capsule (the fingertip end) | 3 | 0.86 mm | tips down, flexion 24 to 36 deg |
| through the distal pad | 2 | 4.09 mm | tips down, flexion 20 to 23 deg |

None is at the PIP. All are at the two ends of the pad chain: the object is closed in between the fully flexed
distal pad and the MCP housing, or it passes the distal pad's end.

**Hypotheses for a morphology better than the continuous pad** (from contact mechanics; to test, not results):

1. *Continuity over the whole loaded envelope.* An impossible state starts where the compliant surface ends while
   the object can still be loaded there, at a joint or not. The pad has to continue over the MCP servo housing and
   around the fingertip. Predicts: the 34 events above vanish, the PIP result is unchanged.
2. *A closing wedge that does not lock.* Two faces closing on an object hold it when tan(half angle) < mu; then the
   servo torque goes into the contact and the soft constraint's depth grows with it (H13). With pad friction 1.3 every
   included angle under about 105 deg locks. Predicts: a low-friction flexion crease (the bridge) lets the object be
   pushed out, removing the deep pad overlaps there, while the pad faces keep the grasp's friction.
3. *A floor on the closing clearance.* At full flexion the clearance between the distal face and the MCP side falls
   below the object's size and forces an overlap. Predicts: a flexion limit or a shape that keeps the clearance
   removes the events at 117 deg, at the cost of range.

## 29. V1E: the continuous pad with the pad chain's two ends closed (hypothesis 1 of §28) (2026-12-10)

The geometry behind V1C's remaining events (index finger, proximal pad frame, mm): the MCP flexion servo housing's
collider stands 1.5 mm proud of the proximal pad's face over the pad's first 9.5 mm, and the distal bone's capsule
passes the distal pad's end by 4 mm. V1E (`make_v1_hand.py: envelope`, `code_v1_env.json`, hand key `V1E`) is V1C
plus a 3 mm pad on each MCP housing's face (20 mm long, on the MCP body) and a 6 mm cap around each fingertip from
the pad's face to the bone's back. V1C's file is unchanged. Same runs as V1C's worst conditions, 64 episodes each;
share of episodes by deepest rigid overlap, and through a pad; data
`report/SiT/data/grasp_cycle_envelope_depth.json`:

| run | V1C > 0.2 mm | V1C > 0.5 mm | V1C deepest | V1E > 0.2 mm | V1E deepest | through a pad (V1C / V1E) |
|---|---|---|---|---|---|---|
| cylinder R 20 mm | 11% | 0% | 0.50 mm | 0% | 0.00 mm | 0% / 0% |
| cylinder R 15 mm, friction 0.8 | 23% | 5% | 0.97 mm | 0% | 0.00 mm | 0% / 0% |
| tips down, R 10 mm | 3% | 3% | 0.86 mm | 0% | 0.00 mm | 0% / 0% |
| tips down, R 15 mm | 2% | 2% | 0.62 mm | 0% | 0.00 mm | 3% / 3% |
| tips up, R 10 mm | 100% | 14% | 0.61 mm | 0% | 0.00 mm | 0% / 0% |
| tips up, R 15 mm | 69% | 2% | 0.54 mm | 0% | 0.00 mm | 0% / 0% |
| bar 10 mm over the joint | 0% | 0% | 0.00 mm | 0% | 0.00 mm | 0% / 0% |
| bar 20 mm over the joint | 0% | 0% | 0.10 mm | 0% | 0.09 mm | 2% / 2% |

- **Hypothesis 1 holds in these runs:** no rigid overlap over 0.1 mm in 512 episodes on V1E, in the conditions where
  V1C had it in 2 to 100% of the episodes at 0.2 mm; the result over the PIP is unchanged.
- **What is left is through-pad only, and the covers do not change it:** 3 episodes, 4.1 mm into the ring finger's
  distal pad at 21 to 31 deg of flexion (tips-down R 15 mm cylinder and the 20 mm bar). It is always the ring
  finger, where the object's end lies: the object's own end edge on a pad (H15), not the hand's rigid parts.
- Limits: MCP locked (the MCP cover sits on the MCP body and has not been moved against the proximal pad), one
  motion, eight conditions.

## 30. What the object rests on: pads alone, or a pad and a rigid part at once; full-torque squeeze (2026-12-10)

**Steps split by support** (user's question, 2026-12-10). Every live step of §25, the tilted runs, the bars and V1E's
runs is put in one of three classes by what the object overlaps by more than 0.02 mm: pads only, a pad and a rigid
part at once, a rigid part only. Data `report/SiT/data/grasp_cycle_support_classes.json` (the run sets differ per
hand there; the table below uses the seven runs every hand has).

Share of steps on a pad and a rigid part at once; in brackets the median of rigid depth / pad depth in those steps:

| run | V1 | V1C | V1E | V1R |
|---|---|---|---|---|
| cylinder R 20 mm | 0% | 1% (0.44) | 0% | 59% (1.23) |
| tips down, R 10 mm | 1% (0.04) | 0% | 0% | 96% (1.16) |
| tips down, R 15 mm | 0% | 0% | 0% | 93% (1.31) |
| tips up, R 10 mm | 81% (0.11) | 80% (0.11) | 0% | 81% (0.12) |
| tips up, R 15 mm | 94% (0.31) | 94% (0.29) | 0% | 96% (0.30) |
| bar 10 mm over the joint | 18% (0.53) | 0% | 0% | 27% (1.45) |
| bar 20 mm over the joint | 1% (0.18) | 0% | 0% | 75% (1.08) |

Over all runs of each hand: pads only / pad and rigid / rigid only = V1 68.5 / 19.6 / 1.9%, V1C 85.9 / 13.6 / 0.2%,
V1E 99.5 / 0.0 / 0%, V1R 32.0 / 64.5 / 3.1% of the steps (the rest: no contact).

- **The mixed support is a resting state, not a passing one.** Object speed p95 is 6 to 9 mm/s there against 20 to
  30 mm/s on pads alone; rigid-only steps are the fast ones (p95 100 to 215 mm/s: transits and hits). On V1R the
  object spends most of its time (59 to 96% of the steps) resting on a pad and the PIP servo housing together.
- **In that state the simulator loads the rigid part like a pad.** On V1R the object sits 1.1 to 1.5 times as deep
  in the housing as in the pad (both about 0.2 mm): the two share the load by the same contact stiffness. A real
  housing does not yield, so it would carry the load and set the object's height, and the friction would be the
  housing's (0.5 here) where the simulation still has the pad's 1.3 in the pair. The depth is small; what is wrong is
  which surface carries the load.
- Pad depth itself is not larger in the mixed state (p95 1.0 to 1.9 mm against 0.8 to 1.8 mm on pads alone).
- V1E has no mixed state at all in its runs; V1C's is the MCP housing alone (tips up); V1's adds the void.

**Full-torque squeeze** (`press_n=1000 close_max_s=3 hold_s=1 sync=1`: the fingers do not stop at touch; they close
for 3 s on an object started over the PIP joint and hold 1 s; distal touch forces p95 26 to 77 N). 64 episodes each;
share of episodes by deepest rigid overlap; data `report/SiT/data/grasp_squeeze_depth.json`. V1E-L is V1E with the
bridge pads' friction at 0.5 (`CODE_CONTACT_BRIDGE_MU`, hypothesis 2 of §28):

| object | hand | > 0.2 mm | > 0.5 mm | > 1 mm | deepest | through a pad | deepest pad overlap |
|---|---|---|---|---|---|---|---|
| bar 10 mm | V1 | 84% | 69% | 50% | 3.71 mm | 12% | 4.95 mm |
| | V1C | 0% | 0% | 0% | 0.00 mm | 0% | 2.61 mm |
| | V1E | 0% | 0% | 0% | 0.00 mm | 0% | 2.48 mm |
| | V1E-L | 0% | 0% | 0% | 0.00 mm | 0% | 2.41 mm |
| | V1R | 97% | 70% | 5% | 1.40 mm | 0% | 3.59 mm |
| bar 20 mm | V1 | 5% | 2% | 0% | 0.68 mm | 20% | 6.93 mm |
| | V1C | 0% | 0% | 0% | 0.00 mm | 2% | 4.08 mm |
| | V1E | 0% | 0% | 0% | 0.00 mm | 2% | 4.02 mm |
| | V1E-L | 0% | 0% | 0% | 0.00 mm | 2% | 4.11 mm |
| | V1R | 100% | 38% | 17% | 3.05 mm | 0% | 3.69 mm |
| cylinder R 10 mm | V1 | 98% | 81% | 19% | 1.47 mm | 3% | 4.89 mm |
| | V1C | 0% | 0% | 0% | 0.00 mm | 0% | 2.28 mm |
| | V1E | 0% | 0% | 0% | 0.00 mm | 0% | 2.47 mm |
| | V1E-L | 0% | 0% | 0% | 0.00 mm | 0% | 2.96 mm |
| | V1R | 100% | 50% | 2% | 1.03 mm | 3% (MCP) | 3.85 mm |

- **Under the largest load the continuous pad still has no rigid overlap** (V1C and V1E: 0 of 384 episodes), and
  through-pad stays at the one marginal case (20 mm bar, 2%, 4.0 to 4.1 mm).
- **The void is the worst under load**: half the episodes over 1 mm with the 10 mm bar, and through a pad in 12 to
  20% (up to 6.9 mm), a quarter of the 10 mm bar episodes ending early.
- **Hypothesis 2 is not supported here**: lowering the crease's friction changes nothing measurable (deepest pad
  overlap 2.4 to 4.1 mm with or without). The object is held between the two pad faces, not in the crease.

## 31. The learned policies recounted by depth: every hand is deep in impossible states on the walk (2026-12-10)

> **Set aside (user, 2026-12-10).** The learned-policy results (this section and §23) are left out of the evidence
> for now: it is not established that the RL works well, and the policy's influence is larger than the surface's.
> The scripted tests are the basis. Correction to the explanation below: the walk's deep pad overlaps are not a
> static load through a pad. A full-torque pinch on the proximal pad (§32) leaves V1C and V1E at 2.0 to 2.5 mm; in
> the walk they come with the cylinder tilted (median 12 to 24 deg against 1 to 11 deg otherwise) and on the outer
> fingers' pads (index and ring 61 to 71%, middle 6 to 9%): the cylinder's end digging into a pad. Not pursued.

§23's audits (seed 20, 64 episodes) recounted with §28's depths and §30's support classes; data
`report/SiT/data/rl_walk_ball_depth_recount.json`. Share of episodes by deepest overlap, and share of steps:

| task | hand (policy) | rigid > 1 mm (episodes) | deepest rigid | through a pad (episodes) | deepest pad | steps rigid > 1 mm | steps through a pad |
|---|---|---|---|---|---|---|---|
| walk | V1 (own) | 91% | 9.8 mm | 94% | 12.6 mm | 8.0% | 5.6% |
| walk | V1C (own) | 100% | 10.4 mm | 100% | 14.9 mm | 51.7% | 53.7% |
| walk | V1R (own) | 100% | 12.1 mm | 100% | 14.8 mm | 6.4% | 7.2% |
| walk | V1C (V1's policy) | 84% | 10.1 mm | 94% | 13.8 mm | 5.9% | 3.7% |
| ball | V1 (own) | 2% | 1.8 mm | 12% | 6.2 mm | 0.0% | 0.0% |
| ball | V1C (own) | 11% | 5.7 mm | 95% | 11.9 mm | 0.0% | 2.2% |
| ball | V1R (own) | 2% | 1.1 mm | 100% | 6.2 mm | 0.0% | 6.5% |
| ball | V1C (V1's policy) | 0% | 0.3 mm | 2% | 4.0 mm | 0.0% | 0.0% |

- **On the learned walk no hand is free of impossible states, and the continuous pad is not better.** Every policy
  drives the cylinder through a pad (12 to 15 mm, the cylinder's radius) and more than 1 mm into the rigid shapes
  behind the pads in 84 to 100% of the episodes. V1C's own policy spends half of every episode there.
- **It is the policy, not the surface**: V1's policy on V1C gives 5.9% of the steps against V1C's own 51.7%.
- **Why the scripted results and these differ.** The scripted tests load the object against the hand's surface
  from one side; the walk's mechanics is a pinch: the distal pad presses the cylinder onto the proximal pad to roll
  it. Both closing faces are pads already, so continuity has nothing to remove; the depth is the soft constraint's
  response to the load (H13, H16, H25) and passes the pad's thickness.
- Ball rolling is milder (rigid over 1 mm in 2 to 11% of the episodes) but through-pad reaches 95 to 100% of the
  episodes on V1C and V1R with their own policies, 12% on V1.

So two kinds of impossible state have to be kept apart. (A) Geometric access: the object reaches a rigid part that
is exposed. Continuity removes it (§28 to §30). (B) Load through a pad: the object is closed between two surfaces
and pushed through a pad into what is behind it. Continuity does not touch it, and learned policies find it.

## 32. Full-torque pinch on the proximal pad; pad face shapes (2026-12-10)

**Pinch** (`press_n=1000 close_max_s=3 hold_s=1 sync=1`, the cylinder started on the proximal pad: the distal pads
close on it with all the servos have, distal touch 25 to 49 N). 64 episodes; data
`report/SiT/data/grasp_pinch_depth.json`:

| cylinder | hand | rigid > 0.5 mm | deepest rigid | through a pad | deepest pad overlap |
|---|---|---|---|---|---|
| R 15 mm | V1 | 0% | 0.07 mm | 3% | 4.81 mm |
| | V1C | 0% | 0.00 mm | 0% | 2.49 mm |
| | V1E | 0% | 0.00 mm | 0% | 2.22 mm |
| | V1R | 52% | 0.79 mm | 0% | 2.99 mm |
| R 10 mm | V1 | 80% | 2.01 mm | 6% | 6.16 mm |
| | V1C | 0% | 0.00 mm | 0% | 2.15 mm |
| | V1E | 0% | 0.00 mm | 0% | 2.04 mm |
| | V1R | 100% | 0.92 mm | 0% | 3.47 mm |

A static load at the servos' limit does not pass a 4 mm pad on the continuous hands (2.0 to 2.5 mm).

**The two-way dome was the wrong pad** (user, 2026-12-10): a pad curves across the finger's width only; its height
along the finger is constant. Everything in §23 to §31 and the pinch above used the walk task's inherited
`PadProfile("dome1x1")` (1 mm crown along the length and across the width), which lowers the pad ends by 1 mm and
makes the bridge over the PIP a shallow trough. Figure: `report/SiT/figures/pad_shapes.png` (the six faces as
simulated).

**Pad face shapes on V1E's geometry**, the bridge flush with the pads for each (`make_v1_hand.py`; hand keys
`V1EF` flat, `V1EA1` / `V1EA3` arched 1 / 3 mm across the width only, `V1W` sine crests; `V1E` is the two-way 1 mm
dome). Same pinch and squeeze as above and §30; 64 episodes; data `report/SiT/data/pad_shape_depth.json`. No run
has a rigid overlap. Deepest pad overlap [mm] (share of episodes through a pad), and in brackets the median number
of pad pieces touched during the hold:

| run | V1E two-way dome | V1EF flat | V1EA1 arch 1 | V1EA3 arch 3 | V1W sine crests |
|---|---|---|---|---|---|
| pinch, cylinder R 15 mm | 2.22 (0%) [6] | 1.81 (0%) [6] | 1.89 (0%) [6] | 1.91 (0%) [6] | 1.38 (0%) [39] |
| pinch, cylinder R 10 mm | 2.04 (0%) [12] | 2.01 (0%) [6] | 2.00 (0%) [6] | 1.92 (0%) [6] | 1.18 (0%) [35] |
| squeeze, bar 20 mm | 4.02 (2%) [9] | 4.03 (2%) [11] | 4.25 (2%) [12] | running | 3.33 (0%) [64] |
| squeeze, bar 10 mm | 2.48 (0%) [12] | 2.82 (0%) [12] | 2.76 (0%) [12] | running | 2.72 (0%) [50] |

- **Flat and arched across the width behave alike**, and no worse than the two-way dome: the level face costs
  nothing here. The arch's height (1 or 3 mm) does not matter in the pinch.
- A 3 mm two-way dome cannot be built on a 4 mm pad (the two crowns leave no pad at its corners): `V1ED` did not run.
- **Sine crests** (`V1W`: z = 0.4 mm sin sin, wavelength 8 mm; every positive crest its own convex piece, 183 on the
  hand, flat between the crests because the simulator collides convex pieces only): the object touches 35 to 64
  pieces instead of 6 to 12 and sits 0.5 to 0.9 mm less deep in the pinch; the one through-pad case goes (3.33 mm).
  This is the point-contact model's stiffness per contact adding up (user, 2026-12-10), not a property a real wavy
  pad would have (it would be softer). It needs the contact buffer raised from 70 to 600 per world: with the default
  the contacts overflow (2,392 warnings in one run) and the dropped ones let the cylinder through a pad by 15 mm in
  16 to 19% of the episodes. Kept as a diagnostic of the contact model, not as a morphology.
- Side note on representation: every pad here is a convex mesh (the profile replaces the box), every object a
  primitive; contacts come from Newton's collision pipeline (`use_mujoco_contacts=False`) and are solved by MJWarp.

## 33. Set B: finger-like pads, the CAD fingertip, no MCP cover; the same battery (2026-12-10)

The pads of §23 to §32 were wrong in shape (user, 2026-12-10). Set B replaces them on the three joint surfaces:

- **pad section**: the whole half-ellipse across the width (19 x 4 mm, no flat), extruded along the finger, so the
  height along the finger is constant from the proximal pad over the bridge to the distal pad
  (`PadProfile(ellipse_mm=thickness, across_width=True)`; the bridge at the pads' height, `cover(base, crown=0)`);
- **fingertip**: a pad round the fingertip, as the Onshape v1 finger has (workspace "v1", the double-support linkage),
  here the front half of an ellipsoid whose first section is the pad's own (`make_v1_hand.py: tip_pad`, a convex
  `hulls` entry in the description);
- **no MCP cover** (user): V1E's cover is dropped. In the Onshape finger the proximal pad starts after the MCP servo
  housing's bracket and the housing is about 0.4 mm proud of the pad; in the simulated hand the pad overlaps the
  housing by 9.5 mm and the housing is 1.5 mm proud there. Not changed here (the pad's start comes from the design
  export); it is why the MCP events remain below.

Hand keys `V1B` (pad-void-pad), `V1RB` (pad-rigid-pad), `V1CB` (pad-pad-pad); figure
`report/SiT/figures/pad_section_setB.png`. 64 episodes per cell; data `report/SiT/data/setB_depth_support.json`.

A pad that is round is meant to be pressed in, so the pad's overlap is no longer judged against 4 mm (user,
2026-12-10): **reach** is the share of episodes in which a pad's overlap passes the pad's own thickness under its
deepest point (the object is at the mounting face). Cells: episodes with rigid overlap > 0.5 mm / deepest rigid
overlap [mm] / share of steps on a pad and a rigid part at once / reach.

| run | V1B (void) | V1RB (rigid joint) | V1CB (continuous) |
|---|---|---|---|
| grasp cycle, cylinder R 15 mm | 0% / 0.24 / 0% / 0% | 0% / 0.37 / 26% / 0% | 0% / 0.23 / 1% / 0% |
| grasp cycle, cylinder R 10 mm | 55% / 1.17 / 31% / 91% | 0% / 0.34 / 41% / 0% | 0% / 0.35 / 1% / 0% |
| bar 10 mm over the joint | 66% / 4.91 / 13% / 86% | 36% / 0.75 / 53% / 0% | 0% / 0.00 / 0% / 2% |
| bar 10 mm on its edge, over the joint | 48% / 2.61 / 8% / 77% | 36% / 1.29 / 65% / 0% | 0% / 0.00 / 0% / 0% |
| bar 20 mm over the joint | 0% / 0.00 / 0% / 5% | 45% / 3.13 / 80% / 2% | 0% / 0.00 / 0% / 2% |
| squeeze, bar 10 mm | 62% / 4.44 / 25% / 81% | 80% / 1.05 / 53% / 0% | 0% / 0.00 / 0% / 0% |
| squeeze, bar 20 mm | 0% / 0.00 / 0% / 14% | 44% / 3.08 / 79% / 3% | 0% / 0.02 / 0% / 2% |
| squeeze, cylinder R 10 mm | 86% / 1.34 / 50% / 91% | 2% / 0.53 / 24% / 0% | 0% / 0.15 / 0% / 0% |
| pinch, cylinder R 15 mm | 0% / 0.24 / 0% / 0% | 0% / 0.37 / 15% / 0% | 0% / 0.23 / 1% / 0% |
| pinch, cylinder R 10 mm | 67% / 1.58 / 38% / 70% | 0% / 0.30 / 25% / 0% | 0% / 0.28 / 1% / 0% |
| tips down, cylinder R 15 mm | 0% / 0.00 / 0% / 6% | 20% / 0.72 / 43% / 0% | 0% / 0.20 / 0% / 5% |
| tips up, cylinder R 10 mm | 23% / 0.61 / 81% / 0% | 9% / 0.57 / 82% / 0% | 17% / 0.59 / 81% / 0% |

- **The result of §28 to §32 holds with the corrected pads.** V1CB: no rigid overlap over 0.5 mm in the eleven runs
  that do not send the cylinder to the MCP (deepest 0.35 mm), 0 to 1% of the steps on a pad and a rigid part at once,
  and the mounting face reached in 0 to 5% of the episodes.
- **V1B (void)**: with the 10 mm objects the rigid overlap passes 0.5 mm in 48 to 86% of the episodes (up to 4.9 mm)
  and the object is past a pad's end, at or below its mounting face, in 70 to 91%.
- **V1RB (rigid joint)**: the object rests on a pad and the PIP servo housing together for 15 to 80% of the steps in
  every run, and overlaps the housing by more than 0.5 mm in 20 to 80% of the episodes with bars, the squeeze and the
  tips-down roll (up to 3.1 mm).
- **Tips up is the same on all three** (MCP servo housing: 9 to 23% over 0.5 mm, 81% of the steps mixed): the
  proximal pad's start, not the joint surface.
- What is left on V1CB: the 20 mm bar and the tips-down 15 mm cylinder at the mounting face in 2 to 5% of the
  episodes (overlap 1.1 to 1.2 times the local thickness, at the half-ellipse's thin sides).

## 34. Newton 1.9 hydroelastic contact: a pad press and a first joint press (2026-12-10, preliminary)

After tactilesim.github.io (NVIDIA and Sharpa: Newton 1.9 SDF hydroelastic contact solved by MuJoCo-Warp, fingertip
stiffness calibrated on 30,000 presses, zero-shot transfer reported; no paper yet), the user asked for the latest
Newton. Newton 1.9.0 is installed apart from the project (`/home/dk/workspace/newton_latest`, uv venv); Isaac Lab
stays on Newton 1.6.1, whose hydroelastic preset is not used. Standalone scenes, MuJoCo solver with Newton's
contacts, a 30 g object loaded by an external force (a load given as mass does not work: MuJoCo's contact stiffness
scales with mass). Scripts `sim/newton19/press.py`, `joint_press.py`.

**Pad press** (a 40 x 19 x 4 mm box pad; steady overlap, mm):

| object | force | point contact | hydroelastic 1e9 Pa/m | hydroelastic 1e10 Pa/m |
|---|---|---|---|---|
| sphere R 15 mm | 1 / 5 / 20 / 50 N | 0.50 / 1.28 / 4.90 / 12.15 | 0.24 / 0.48 / 0.95 / 1.50 | 0.08 / 0.15 / 0.30 / 0.47 |
| cylinder R 15 mm | 1 / 5 / 20 / 50 N | 0.31 / 0.74 / 2.45 / falls through | 0.08 / 0.20 / 0.46 / 0.84 | 0.03 / 0.05 / 0.11 / 0.19 |
| box | 1 / 5 / 20 / 50 N | 0.17 / 0.50 / 1.23 / 3.04 | 0.005 / 0.02 / 0.08 / 0.19 | 0.000 / 0.002 / 0.008 / 0.02 |

Point contact: depth proportional to the force, 1 to 4 contacts, through a 4 mm pad from 20 N with a sphere.
Hydroelastic: 17 to 103 contacts, depth growing as the square root of the force for a sphere (the patch widens),
nearly none for a flat face, inside the pad at 50 N. The stiffness is not calibrated for our pads (1e9 Pa/m is
inside the cited work's fitted range, 2.4e8 to 2.7e9).

**Joint press** (a straight section: pad | void over a rigid floor 8 mm down, or a rigid housing 3.1 mm proud, or a
bridge pad | pad; the object pushed down over the joint with 5 or 20 N). Steady overlap with rigid parts / with
pads, mm; data `report/SiT/data/newton19_joint_press.json`:

| surface | object | point, 5 N | point, 20 N | hydroelastic, 5 N | hydroelastic, 20 N |
|---|---|---|---|---|---|
| void | sphere R 10 mm | 1.28 / 0 | 4.90 / 0 | 0.41 / 0.25 | 0.83 / 0.56 |
| rigid joint | sphere R 10 mm | 1.28 / 0 | 4.90 / 0 | 0.42 / 0 | 0.83 / 0 |
| continuous | sphere R 10 mm | 0 / 1.28 | 0.54 / 3.88 | 0 / 0.59 | 0 / 1.17 |
| void | cylinder R 5 mm | 0.74 / 0 | 2.43 / 0 | 0.20 / 0 | 0.44 / 0 |
| rigid joint | cylinder R 5 mm | 0.74 / 0 | 2.45 / 0 | unstable | 0.44 / 0 |
| continuous | cylinder R 5 mm | 0 / 0.74 | 0 / 2.43 | 0 / 0.29 | 0 / 0.80 |
| void | bar 10 mm | 0.51 / 0 | 1.23 / 0 | 0.04 / 0 | 0.13 / 0 |
| rigid joint | bar 10 mm | 0.50 / 0 | 1.23 / 0 | 0.04 / 0 | 0.13 / 0 |
| continuous | bar 10 mm | 0 / 0.50 | 0 / 1.23 | unstable | 0 / 0.25 |

- **Which surface carries the load does not depend on the contact model.** On the void and on the rigid joint the
  object ends on a rigid part under either model; on the continuous surface it ends on a pad under either. The
  model changes how deep, not where.
- **Point contact sinks into a rigid part exactly as into a pad** (1.28 and 4.90 mm for the sphere on the housing,
  on the floor and on the pad alike): rigid and compliant are not told apart.
- **Hydroelastic contact keeps the continuous surface inside the pad** (1.17 mm at 20 N where point contact is
  through the pad, 3.88 mm plus 0.54 mm into the backing).
- **Not settled.** (i) The hydroelastic runs lose the object in several cases (the flat bar on the flat continuous
  pad at 5 N in all three solver variants tried, the small cylinder on the housing; a rigid stiffness of 1e10
  instead of 1e11 and 16 substeps instead of 4 do not cure it). (ii) The object was given the pad's stiffness, so
  the rigid overlaps under hydroelastic contact (0.04 to 0.83 mm) are the object's own softness, not a property of
  the housing; a rigid object needs the rigid stiffness. (iii) No calibration, a box section, no finger motion.

**Rerun with a rigid object** (the object at the rigid stiffness 1e11 Pa/m, pads 1e9; hydroelastic; steady overlap
with rigid parts / with pads, mm; data `report/SiT/data/newton19_joint_press_rigid_object.json`). This replaces
caveats (i) and (ii) above for a rigid stiffness of 1e11: all 18 runs are stable (one of 18 loses the object at 1e10).

| surface | sphere R 10 mm, 5 / 20 N | cylinder R 5 mm, 5 / 20 N | bar 10 mm, 5 / 20 N |
|---|---|---|---|
| void | 0.06 / 0 ; 0.11 / 0.39 | 0.04 / 0 ; 0.06 / 0 | 0.00 / 0 ; 0.01 / 0 |
| rigid joint | 0.06 / 0 ; 0.11 / 0 | 0.04 / 0 ; 0.06 / 0 | 0.00 / 0 ; 0.02 / 0 |
| continuous | 0 / 0.41 ; 0 / 0.82 | 0 / 0.19 ; 0 / 0.50 | 0 / 0.03 ; 0 / 0.12 |

- **With a contact model that tells rigid from compliant, the overlap with rigid parts all but vanishes on every
  surface** (0.11 mm at most at 20 N, against 1.2 to 4.9 mm with point contact): counted by depth, the void and the
  rigid joint would now look as clean as the continuous pad.
- **What stays is where the load goes**: on the void and the rigid joint the object is carried by a rigid part, on
  the continuous surface by a pad (0.03 to 0.82 mm of pad deformation). A depth criterion measures the contact
  model; the load path measures the morphology.

## 35. The load path from the solver's own contact forces (set B) (2026-12-10)

Until here the load path was read from overlaps. `audit_walk.py --contacts` records MJWarp's contacts with their
normal forces and now the map from solver geoms to hand shapes; `load_path.py` sums the normal force on the object
by what it comes from: pads, or rigid parts (MCP region, PIP region, palm, thumb). Set B, the twelve runs of §33
again, 64 episodes. Cells: share of the normal impulse on the object carried by rigid parts / share of the loaded
steps in which a pad and a rigid part each carry more than 5% of the load. Data
`report/SiT/data/setB_load_path.json`.

| run | V1B (void) | V1RB (rigid joint) | V1CB (continuous) |
|---|---|---|---|
| grasp cycle, cylinder R 15 mm | 0.0% / 0% | 0.1% / 1% | 0.0% / 0% |
| grasp cycle, cylinder R 10 mm | 18.8% / 32% | 0.3% / 33% | 0.0% / 0% |
| bar 10 mm over the joint | 2.5% / 5% | 5.6% / 52% | 0.0% / 0% |
| bar 10 mm on its edge, over the joint | 1.8% / 5% | 6.3% / 55% | 0.0% / 0% |
| bar 20 mm over the joint | 0.0% / 0% | 11.5% / 85% | 0.0% / 0% |
| squeeze, bar 10 mm | 0.7% / 4% | 3.6% / 28% | 0.0% / 0% |
| squeeze, bar 20 mm | 0.0% / 0% | 1.5% / 38% | 0.0% / 0% |
| squeeze, cylinder R 10 mm | 4.8% / 36% | 0.0% / 18% | 0.0% / 0% |
| pinch, cylinder R 15 mm | 0.0% / 0% | 0.0% / 1% | 0.0% / 0% |
| pinch, cylinder R 10 mm | 7.3% / 35% | 0.0% / 18% | 0.0% / 0% |
| tips down, cylinder R 15 mm | 0.0% / 0% | 1.8% / 44% | 0.0% / 0% |
| tips up, cylinder R 10 mm | 59.4% / 73% | 59.4% / 73% | 59.3% / 73% |

- **V1CB: no load leaves the pads.** 0.0% of the impulse on rigid parts and at most 0.4% of the loaded steps shared,
  in the eleven runs that do not send the cylinder to the MCP.
- **V1RB: the object leans on the PIP servo housing for 18 to 85% of the loaded time** in nine of those runs, and
  the housing carries 0 to 11.5% of the impulse. The share is small because the simulator gives a pad and a housing
  the same contact stiffness, so the pads keep most of the load after the object has met the housing; a rigid
  housing next to a compliant pad would take it (§34). The simulated split is itself the error.
- **V1B: up to 18.8% of the impulse on the rigid shapes in the void** (10 mm cylinder), shared in up to 36% of the
  loaded steps; none with the 20 mm bar and the 15 mm cylinder, which bridge the void.
- **Tips up is the MCP servo housing on every hand** (59% of the impulse, 73% of the loaded steps): the proximal
  pad's start in the simulated hand, not the joint surface (§33).
- The force count and the overlap count of §33 agree on the order of the three surfaces in every run.

**The proximal pad started as in the CAD** (`make_v1_hand.py: cad_start`, hand key `V1CB2`: V1CB with the proximal
pad shortened by 9.5 mm from its MCP end, so it starts after the MCP servo housing as the Onshape v1 finger's does; a
test variant, the description's pad is not changed). Share of the normal impulse on rigid parts / loaded steps
shared; data `report/SiT/data/setB_load_path_cad_start.json`:

| run | V1CB | V1CB2 |
|---|---|---|
| tips up, cylinder R 10 mm | 59.3% / 73% | 59.4% / 73% |
| grasp cycle, cylinder R 20 mm | 3.6% / 3% | 6.2% / 6% |
| grasp cycle, cylinder R 15 mm | 0.0% / 0% | 1.3% / 39% |

Starting the pad where the CAD starts it does not take the MCP servo housing out of the load path; it puts it in
more often (the 15 mm cylinder leans on it in 39% of the loaded steps, against 0%). The MCP events are therefore not
an artefact of the description's longer pad: the housing stands proud of the pad's face at the pad's proximal end
(1.5 mm in the simulated hand, about 0.4 mm in the CAD), and an object that gets there is carried by it. The proximal
end of the pad chain is a second place where the interface ends, on every hand.

**Set B under other contact parameters** (§26 again on the corrected hands: pad friction 0.8 and 1.8, contact time
constant 0.006 s (stiff) and 0.024 s (soft); grasp cycle with the 20 mm cylinder and with the 10 mm bar over the
joint; 64 episodes). Share of the normal impulse on rigid parts / loaded steps shared between a pad and a rigid
part, over the four parameter sets; data `report/SiT/data/setB_load_path_contact_parameters.json`:

| run | pad-void-pad | pad-joint-pad | continuous pad |
|---|---|---|---|
| cylinder Ø20 | 3.5 to 31.7% / 10 to 51% | 0.2 to 2.9% / 3 to 55% | 0.0% / 0.0 to 0.3% |
| bar 10 mm over the joint | 2.1 to 4.7% / 5 to 9% | 4.5 to 8.0% / 24 to 68% | 0.0% / 0.0 to 0.8% |

On the continuous pad the load path does not move with the contact parameters. On the other two it does, by a
factor of up to nine for the void (the contact stiffness sets how far the cylinder sinks into it) and from 3 to 55%
of the loaded time for the housing of the pad-joint-pad finger (the friction and the stiffness set whether the
cylinder stays against it).
