# Papers

`paper-rss/` (Keep in Touch, RSS 2027) and `paper-iros/` (Stay in Touch, IROS 2027); their claims are never mixed.

# Simulation workflow (sim/)

Environments (uv, each pinned by its `uv.lock`): `design/` (Python 3.11), `sim/` (Drake 1.58, Newton 1.9,
MuJoCo-Warp 4.1, MuJoCo 4.1, `design` editable), `sim/isaaclab/` (training: Newton 1.6.1, MuJoCo-Warp 3.12). CPU
diagnostics use MuJoCo 4.1 only; MuJoCo-Warp 3.12 is the training-engine check on representative conditions.

Understand on CPU, explore on GPU, verify on CPU (user, 2026-12-11):

1. **CPU (MuJoCo):** build the rig and validate the metrics on representative conditions, one world at a time.
2. **GPU (MuJoCo-Warp / Newton):** sweep many conditions as parallel worlds; reduce the metrics on the GPU (Warp
   kernels or array ops) and copy only the results at the end. Copying state to the host every physics step
   (`.numpy()`) synchronizes the device and forfeits the parallel speed-up.
3. **CPU:** analyse the instabilities and boundaries the sweep found, condition by condition.

A single world is about 40× faster on CPU MuJoCo than on MuJoCo-Warp (3–4 µs vs 130–160 µs per step); 4,096 parallel
worlds on the GPU are about 5–6× an estimated 8-core CPU (SiT Study 2, plain MJCF scene). CPU MuJoCo and MuJoCo-Warp
4.1 gave identical results on the same MJCF. No check enforces this; it is a planning rule.

## One physical design, several collision representations, independent engines

Pad geometry is a design element: `design/core/contact_surface` owns it (`PadGeometry`: the physical pad;
`CollisionSpec`: how a simulator represents it; `collision_shapes`: boxes, spheres, hulls in the pad frame).
Simulator contact parameters (stiffness, damping, solver friction, gap, margin, multi-CCD) live in `sim/`
(`sim/scenes/physics.py`). Exporters (`sim/scenes/mjcf.py`, `sim/scenes/newton_pad.py`) place those shapes and
generate no geometry; experiment scripts generate none either.

| Rule | Enforced by |
|---|---|
| Collision shapes stay inside the physical envelope and follow the intended face within a per-profile tolerance | `design/tests/test_contact_surface.py` |
| MJCF and Newton place exactly the spec's shapes (kind, size, placement, hull vertices, count) | `sim/scenes/tests/test_cross_engine.py` (`cd sim && uv run python -m pytest`: Newton 1.9 / MuJoCo 4.1; also passes in `sim/isaaclab`: Newton 1.6.1 / MuJoCo 3.12) |
| The spec reproduces the earlier generators (`contact_interface.pad_mesh`, `newton19/wave_pad.py`) | same file |

# Code rules (design/)

Rules live in structure. A rule appears here only with what enforces it, or with why nothing can.
When a correction repeats, add a check (architecture, then types, then a lint whose message names the fix, then a
test) and a row here; drop the row once the mistake cannot happen.
Run: `cd design && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run python -m pytest tests -q`.

## Enforced

All in `design/tests/test_code_rules.py` unless another file is named.

| Rule | Enforced by |
|---|---|
| A mechanism never computes a formulation quantity (coverage, reach, MA) itself; it calls `core.evaluation` | `test_a_mechanism_does_not_compute_the_formulations_quantities_itself` |
| One touching tolerance, `packaging.hardware.MARGIN_TOLERANCE_MM` | `test_a_mechanism_takes_the_touching_tolerance_from_the_packaging` |
| A constraint is named by its category: `bounds_*`, `static_*`, `motion_*`, or `f_motion_deg` / `gamma_range_deg` / `ma_min` | `test_a_constraint_is_named_by_its_category`, `test_an_evaluation_carries_exactly_its_mechanisms_constraints` |
| A design that fails a static constraint never passes a motion constraint | `test_a_design_that_fails_statically_never_passes_a_motion_constraint` |
| Every mechanism reports the same columns, in deg and mm, with `C_pad = 2c / L_f(q)` averaged over `Q_eval`; replaced column names do not return | `test_every_mechanism_reports_the_formulations_columns_in_degrees_and_mm` |
| An unknown config entry is an error in every table | `test_an_unknown_entry_in_any_table_is_an_error`; a missing one: `test_linkage_study.py::test_a_misspelt_or_missing_entry_is_an_error` |
| A held value is a range `[a, a]`; no new entry reads both a number and a list | `test_a_number_and_a_range_are_not_two_spellings_of_one_entry` (its `SHAPE_SWITCHES` are the entries that still do) |
| The evaluation quantities themselves (cylinder rule, `L_f(q)`, `Q_eval`, reach, gamma, MA, resampling between samples) | `tests/test_evaluation.py` |
| Research and prototype pads are flush on their link lines (depth held 0), a pad not checked against its own body's pins (`pads_and_own_pins: false`: cut away in hardware), the other body's pins still | `test_linkage_study.py::test_research_and_prototype_pads_sit_flush_and_are_cut_around_their_own_pins` |
| Runs of different configs or of an older formulation are not merged | `core/optimization/seeds.py` refuses them (`Run.current`); configs: `test_mechanism_plugin.py::test_complementary_runs_merge_into_one_verified_front` |

## Judgment calls

| Rule | Why no check |
|---|---|
| The formulation (`report/KiT/study0/formulation.md`) decides; when the code disagrees, change the code, or change the formulation on purpose | Needs reading both |
| A mechanism's code gives geometry (gaps, contact faces, phalanx ends) and motion samples only; what turns them into a formulation quantity goes in `core.evaluation` | The lint sees a copied name or `np.gradient`, not a quantity computed under a new name |
| A name follows the formulation's symbol and keeps one meaning (`c_pad_mean`, `ma_wc`, `q_max_deg`); a changed meaning gets a new name | Meaning is not checkable |
| rad inside, deg and mm in config files and outputs, the unit in the name's suffix | Checked for the shared columns only |
| Side view: `+x` distal, `+z` dorsal, flexion positive (turns `+x` toward `-z`), `q = (q_1, q_2)` with `q_1 = 0` | Each mechanism's geometry tests pin its own; a new mechanism has none yet |
| Change `Mechanism.formulation` when an evaluation's geometry or feasibility rule changes | Whether old runs stay comparable is a judgment |
| Solids on different lateral layers, and a pin with the bodies it joins, are not collision-checked | Two representations (the CFL's `Assembly` layers, the 2R family's pair lists); no single place to check |
