# SiT Study 2 evidence inventory

2026-12-11. Which existing records feed the 2 × 3 comparison of [formulation.md](formulation.md), how, and what must
still run. Records are not moved or rewritten; paths are their canonical locations. Provider: N = Newton collision +
MuJoCo solver (Newton 1.9 standalone), H = Newton hydroelastic, M = native MJWarp (Isaac Lab / Newton 1.6.1).

Categories: **Primary** feeds a cell of the 2 × 3 comparison directly; **Supporting** explains a mechanism;
**Exploratory** informed the choice of morphologies and needs further validation.

## 1. Existing records

Note (2026-12-11): A5–A7 and the angle sweep used Newton collision, the scenes' own contact parameters and free object rotation with the sphere's inertia for every object. Their failure counts on curved sections may include rig instability (an unheld cube or small cylinder tipping or rolling); they are kept as Newton-collision evidence and are not used as failure evidence until rerun with the held indenter.

| Record | Data / script | Provider | Morphologies | Category | Use in Study 2 | Status |
|---|---|---|---|---|---|---|
| A5 curvature sweep (14 sections, nominal and calibrated, 5 tests) | `data/newton19_curvature.json`, `sim/newton19/curvature.py` | N, H | C (half-ellipse 4), F (rounded flat 6), flat box, domes, crowns | Primary for E2.1–E2.2 (C, F) | nominal vs calibrated force–depth, held-out objects | reuse; read with A7's failure split; the off-centre column is invalid on curved sections |
| Constrained indentation across implementations (held indenter, training contact model) | `data/study2_held_indent_{mjw312,mjw41,newton}.json`, `sim/newton19/held_indent.py`; training model dump `data/study2_training_mjw_model_V1CB.json` | MuJoCo-Warp 3.12 (training), 4.1, N | C, F, W, flat box | Primary for E2.1–E2.2 | object dependence per implementation | done 2026-12-11 |
| A7 contact-level split (8 sections, stiffness × 0.5/1/2) | `data/newton19_contact_count.json`, `sim/newton19/contact_count.py`, `contact_count_table.py` | N, H | C, F, flat box, domes, crowns | Primary for E2.1–E2.2 (C, F); supporting for H2 | failure counts with denominators, conditional RMS, contact counts, stiffness sensitivity | reuse |
| A6 tilted-cylinder rim (minimal scene of the RL failure) | `data/newton19_rim.json`, `sim/newton19/rim.py`; mining `data/failure_states_walk_*` | N, H | C, F, flat 4/6/8 mm, two-way dome | Primary for E2.4 centre; exploratory for the edge | through-pad at the centre is load × stiffness; thickness removes backing contact | edge (2 mm) lost the object in point contact under weak support: rerun with the lateral position held |
| Load-angle sweep | `sim/newton19/angle_sweep.py` (`angle_sweep.json` when complete) | N, H | C, F, flat box (control) | Primary for E2.3 (C, F) | retention, sliding, momentum-balance force direction, per-substep measurands; free object, orientation held by inertia | running (2026-12-11); W to add |
| Track B texture (spherical caps on a base) | `data/newton19_texture.json`, `data/newton19_texture_calibration.json`, `sim/newton19/texture*.py` | N, H | flat + caps (h, p) | Supporting for H3 | multiplicity stiffens; calibration and torsion | calibration was against the smooth pad's hydroelastic: reanalyse against each texture's own hydroelastic (`texture.json` has it) |
| C2/C2b collider decomposition, static, traverse, roll, twist | `data/newton19_decomposition.json`, `data/newton19_dynamic_seams.json`, `sim/newton19/decomposition.py`, `dynamic_seams.py` | N, H | flat box split 1–8 | Supporting for H3 and E2.7b | decomposition alone changes stiffness, normals, motion in point contact; hydroelastic invariant statically | reuse as the decomposition-only reference for W |
| C3/C4 per-contact seam probe, neighbouring materials | `data/newton19_seam_probe.json`, `data/newton19_mixed_material.json` | N | flat boxes | Supporting | internal convex corners tilt normals | reuse |
| E1 isolated cost | `data/newton19_bench.json`, `sim/newton19/bench.py` | N, H | flat box, split 8, C (hull), caps texture | Primary for E2.9 (C); supporting for W (texture as a proxy) | CUDA-graph step time, memory, contacts; hydroelastic buffer failure | F and W to add |
| E3 timestep / iterations | `data/newton19_sensitivity.json`, `sim/newton19/sensitivity.py` | N, H | flat box, split, tilted cylinder on flat 4/6 mm | Supporting (sensitivity protocol) | static depth independent of dt; seam effects depend on dt | reuse; extend to C, F, W where a dynamic result is claimed |
| V1W full-hand sine crests (pinch, squeeze) | `experimental/findings.md` §8, `data/pad_shape_depth.json` | M | W (on a flat base, V1E envelope with MCP cover), flat, crowns, domes | Exploratory for W | crests touched 35–64 vs 6–12; overflow at 70 contacts (2,392 warnings, 15 mm through-pad); with larger buffers pad maximum 1.18–3.33 mm vs 1.81–4.03 (flat) | the only W data; different provider and envelope; no standalone coupon |
| E2 hand cost | `data/hand_cost.json` | M | C (B set) on three joint surfaces | Supporting for E2.9 | full-hand cost | reuse |
| phase1 §7–9 native probes (relaxation, object shape, approach, traverse) | `docs/experimental/stay_in_touch/phase1_contact_benchmark.md` | M | flat, dome | Supporting for H1/H2 provider check, E2.6 | contact counts per pair in native MJWarp; approach peak ≈ v·τ | reuse; C, F, W not covered |

## 2. Coverage of the 2 × 3 matrix

✓ complete and reusable, ◐ partial or needs reanalysis/rerun, ○ missing, ● running.

| Experiment | P-C | P-F | P-W | H-C | H-F | H-W |
|---|---|---|---|---|---|---|
| E2.1 Static indentation (nominal, calibrated) | ✓ A5/A7 | ✓ A5/A7 | ○ | ✓ A5/A7 | ✓ A5/A7 | ○ |
| E2.2 Object geometry | ✓ A7 | ✓ A7 | ○ | ✓ | ✓ | ○ |
| Calibration sensitivity (stiffness × 0.5, 2) | ✓ A7 | ✓ A7 | ○ | — | — | — |
| E2.3 Directional loading | ● | ● | ○ | ● | ● | ○ |
| E2.4 Contact location | ◐ A6 centre; off-centre invalid | ◐ | ○ | ◐ | ◐ | ○ |
| E2.5 Mass | ○ | ○ | ○ | ○ | ○ | ○ |
| E2.6 Transient | ○ | ○ | ○ | ○ | ○ | ○ |
| E2.7 Rolling and sliding | ○ | ○ | ○ | ○ | ○ | ○ |
| E2.8 Torsion | ○ | ○ | ◐ Track B caps (proxy) | ○ | ○ | ◐ |
| E2.9 Computation | ✓ E1 hull | ○ | ◐ E1 caps (proxy) | ◐ W128 only | ○ | ◐ |
| Native MJWarp cross-check (H1, H2) | ○ | ○ | ◐ full hand only | — | — | — |
| Physical coupon | ○ | ○ | ○ | — | — | — |

## 3. Minimum additional work to complete the comparison

In order; each step reuses the scenes above.

1. **W coupon in the standalone scene.** Done (2026-12-11): `sim/newton19/wave_pad.py`, 25 crest hulls of 29
   vertices (limit 64) on a 3.2 mm base, collider surface within RMS 0.043 mm (max 0.17 mm) of the intended face;
   point and hydroelastic use the same pieces. First press: 9 point contacts vs 182–242 hydroelastic at 1–5 N.
2. **E2.1–E2.2 for W**, nominal and calibrated against H-W, with stiffness × 0.5/2 (A5/A7 protocol, contact-level
   records).
3. **E2.3 for W** (add to the angle sweep); review C/F when the running sweep finishes.
4. **E2.4 contact location** for C, F, W with the lateral position held: centre, 6 mm off-centre, 2 mm from the edge
   (replaces A5's off-centre column and A6's lost edge cases).
5. **E2.5 mass** (10, 30, 100 g at matched load) and **E2.6 transient** (step load; approach 0.1, 0.3 m/s) for C, F, W.
6. **E2.7 rolling/sliding and E2.8 torsion** for C, F, W (C2b and Track B methods).
7. **E2.9** for F and W (CUDA graph, buffer utilization).
8. **Native MJWarp cross-check** of representative C failures (H2) and the F/C calibration ranking (H1).
9. **Track B reanalysis** against each texture's own hydroelastic (no new run).
10. **Coupons** (C, F, W): normal force–deformation first, then directional loading and location.

Steps 1–3 decide whether W needs the full suite (if W fails generation or only stiffens, H3 is answered early).

## 4. MultiCCD revision (2026-12-11)

All point-contact records listed above are **multi-CCD OFF**. Stage A screening is done (S2-15 to S2-17 in
`experimental/study2_controlled.md`):

| Item | Status |
|---|---|
| A1 contact generation and static indentation, ON vs OFF (C, F, flat, W, bump × 5 objects × 3 loads) | done |
| A2 cost, ON (sphere and cube, 128 and 4,096 worlds) and OFF cube | done |
| Prescribed-velocity sliding, plain MuJoCo 4.1 CPU vs MuJoCo-Warp, flat box; F and C hulls ON/OFF | done |
| Opposing contacts, OFF, MuJoCo-Warp 4.1 and 3.12 | done (S2-12) |
| Full-hand buffer, OFF (V1B, V1CB, V1W) | done (S2-13) |
| Training-engine reproduction, OFF (location, tilted cylinder, roll, transient, direction) | done (S2-14) |

Stage B (after the configuration decision): calibration generalization recalibrated under the selected setting;
tilted-cylinder state; rolling; transient; full-hand buffer with the setting verified in the hand; then opposing
contacts, prescribed-velocity sliding in the scene, torsion, mass.

## Representation refocus (2026-12-11)

The study report's §0 classifies every experiment by R1 (geometry), R2 (mechanics), R3 (time) and marks what is
supported, contradicted and missing. New records: S2-29 to S2-34 in `../experimental/study2_controlled.md`
(tilt wrench, contact geometry, single-feature hydroelastic reference, Drake calibration, rolling wrench); figures
`../figures/study2/fig1_contact_geometry.png`, `fig2_tilt_wrench.png`. Superseded: S2-17's multiplicity reading of the
sliding hop (S2-19); S2-20's W calibration against Newton (S2-32, S2-33: Newton's SDF too coarse for the crests).
