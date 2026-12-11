# code_formulation.md, retired 2026-12-10

`paper-rss/SSoT/code_formulation.md` (written 2026-11-19, last in commit 8545c18) was the prose rule book for how
`design/` implements the problem formulation: principles, shared conventions, a module map, constraint and column
names, numerical rules. On 2026-12-10 it was deleted. Its rules now live in checks
(`design/tests/test_code_rules.py`) and in the rule table of the root `CLAUDE.md`; its module map is the code's own
docstrings. This note keeps what was history, not rule.

## Migration record (the document's §8)

The 2026-11-19 alignment of the code with the formulation, as the document recorded it:

| # | Before | After |
|---|---|---|
| D1 | Geometry, collision, coverage and the transmission ratio in three copies | Evaluation quantities once, in `core/evaluation`. Two collision engines stay (the CFL's Assembly, the 2R family's `solids.margins`) |
| D2 | Per-pad intersection rule, normalised by `L_f(0)`, one pose | Cylinder rule, `L_f(q)`, mean over `Q_eval` |
| D3 | Three objectives | `c_pad_mean` alone, with a single-objective GA. The prototype added `ma_wc` as a second objective on 2026-11-19 and dropped it again on 2026-12-06 (MA is a hard constraint, `ma_min` 0.4) |
| D4 | A hyperextension requirement | Removed; an error in a config file |
| D5 | CFL sampled uniformly in servo angle | Every mechanism sampled uniformly in `q_2` |
| D6 | The transmission ratio computed in three places | MA in one shared function |
| D7 | The layer exception explicit for the CFL only | Unchanged (open, below) |
| D8 | `linkage/config.py` 862 lines; a value's shape changed its meaning | Split into `config.py`, `goal.py`, `record.py`; some shape switches stayed (open, below) |
| D9 | Longitudinal length or `|OC|` | Coverage's `L_f(q)` Euclidean; the size bound's `L_f` is `|OC|` (equal at the reference pose) |
| D10 | Old SSoT modules used by tests only | Deleted |
| D11 | Study 1 (module acceptance) and Study 2 (least-change landscape) as of 2026-11-20 | Out of the module map on 2026-11-22; the code stays to read old runs |
| D12 | Study 3 measurement code in `sim/isaaclab/scripts/experimental/` | Moved to `sim/isaaclab/scripts/study3_measurement/` on 2026-11-22; the first two experiments stay in `experimental/` |

Old output names (`pad_coverage`, `torque_ratio_max`, `curl_deg`, `phi_max_deg`, `safe_reach_deg`, `eps_E`,
`eps_Q`) belong to runs before this; `scripts/study/exploratory/` still reads them.

## Decisions (2026-11-19)

- Samples between two grid samples are re-checked for the CFL too.
- Study 2 runs every `q_req` in {90, 120, 150} deg.
- The alignment is two entries, `goal.alignment.joint_axes` and `contact_faces`; a goal whose alignments leave no
  design stops the run with a warning, not a config error.
- The 2R family's collision check is not moved to the Assembly: its pair lists are about 40 lines per mechanism and
  the move would add code. The shared MCP servo pairs went to `revolute.solids.with_mcp_pairs` instead.

## Still open

- **Grid placements.** No script in the repository writes `design/output/sim/study3/grid_grasps.json`.
- **Config schema.** The 2R family wraps `LinkageConfig` as its goal. Entries that still read a number as "held" and
  a list as "searched": the pads' `length_mm` and `mount_offset_mm`, and `goal.pads.extension_mm` (added 2026-12-06,
  after the document's list).
- **Layer rule.** The CFL expresses it with Assembly layers, the 2R family by leaving pairs out of a list.

## Where the document had drifted from the code (found on retiring it)

- It gave the prototype two objectives and a default `MA_min` of 0.2; since 2026-12-06 the prototype has one
  objective and `ma_min` 0.4, the research base 0.4, the study base none, and the entry has no default.
- Its constraint table lacked the CFL's `motion_driver_link_servo_mm`.
- "A removed config entry is an error" holds for some (`hyperextension_deg`, `torque_ratio_max`, `loss.fold`);
  `drop_mm` and the deprecated collision parameters and checks are dropped silently.
- "One tolerance constant": `packaging/shapes.py` has its own `_APART_MM = 1e-6`.
- An unknown entry inside `solver.optimizer.presets` is not rejected when the config is loaded.
- The 2R family lists an `ab_mm` objective whose column it does not report.
