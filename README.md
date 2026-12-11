# CoDe Hand

A research platform for Contact Morphology Design: a robotic hand designed around its contact interfaces. The project
goal is in [paper-rss/north-star.md](paper-rss/north-star.md); the claim discipline is in
[report/KiT/legacy/ssot_2026-12-10/research-objective.md](report/KiT/legacy/ssot_2026-12-10/research-objective.md) §7.

## Layout

```text
cmd_framework/
├── paper-rss/         Keep in Touch (RSS 2027). north-star.md: where the paper is going; SSoT.md: what the paper
│                      says (its mathematics and what is verified; only what is in the manuscript);
│                      writing-rules.md: how this manuscript is written; ~/workspace/claude-common: how any
│                      paper is written; figures/, lit_review/, orchestra/ (reviews). See paper-rss/README.md
├── paper-iros/        Stay in Touch (IROS 2027), the same layout
├── docs/              decision log (decisions.md), playground (experimental/), legacy archive
├── report/            what is not in a paper: KiT/ (Studies 0-4 with their formulations, PI report), SiT/,
│                      prototype/ and research/ (the hardware design track, shared by both)
├── design/            CMD-Framework: mechanism geometry, kinematics, optimization, studies
│   ├── core/          morphology, mechanisms (crossed four-bar FK), packaging, evaluators, optimizer
│   ├── scripts/       optimization runs and studies (scripts/study/…)
│   ├── visualize/     plotting
│   ├── tests/
│   └── output/        run outputs (not tracked)
└── sim/               standalone contact scenes (scenes/, newton19/) and Drake references (drake/), one environment
    └── isaaclab/      Isaac Lab external project (package code_isaaclab): the training environment
```

Three uv environments, each pinned by its `uv.lock` (`uv sync` in the folder). The training environment cannot share
one with the others: Isaac Lab needs Newton 1.6.1 and MuJoCo-Warp 3.12.

| | `design/` | `sim/` | `sim/isaaclab/` |
|---|---|---|---|
| Holds | mechanism design, optimization, the pad geometry SSoT | Drake 1.58, Newton 1.9, MuJoCo-Warp 4.1, MuJoCo 4.1; `design` (editable) | Isaac Lab 3.0 (checkout at `../IsaacLab`), Newton 1.6.1, MuJoCo-Warp 3.12, torch |
| Python | 3.11 (as the recorded runs) | 3.12 | 3.12 |
| Run | from `design/`: `uv run python scripts/study/...` | from `sim/` or below: `uv run python ...` | from `sim/isaaclab/`: `uv run ...` |
| Tests | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run python -m pytest tests -q` | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run python -m pytest -q` | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run pytest` |

Studies write figures and reports to the repository-level `report/`. Their run records stay under
`design/output/`.

**Figures: PNG only, no PDF.** Figure scripts save `.png` (plus `.csv` for the numbers). No script writes a `.pdf`
to `report/`, `design/output/` or anywhere else, and no PDF is committed. Do not add PDF output to a new script.
The one exception is the paper: `paper-rss/figures/` writes each figure as a `.pdf` (what Overleaf includes) and a
`.png` preview into the manuscript repo (paper-rss/writing-rules.md §6).

## Two optimizations: prototype and study

`design/` runs the same optimizer (`scripts/optimize/run.py`) for two different jobs. They have separate configs,
separate packaging assumptions and separate outputs. **Never mix them.**

| | Prototype optimization | Study optimization |
|---|---|---|
| Purpose | Design the CoDe finger that gets built (hardware workstream, `report/KiT/legacy/prototype_hardware.md`) | Answer the research objective's questions (`paper-rss/SSoT.md`): mechanism comparison, Studies 1-2 (`report/KiT/legacy/kinematic_study_freeze.md`) |
| Configs | `design/scripts/optimize/prototype/config.yaml` and any file extending it | `design/scripts/study/base.yaml` (the study's whole goal and solver, its own since 6ccab53), one file per mechanism (`cfl`, `cfl_ideal`, `2r_dd`, `2r_remote`, `rcj`, `rcj_ideal`) and tilt variants on them |
| Packaging | Follows the hardware as it is chosen (pivots A, A', B, B' 8 mm, 4 mm pads, since 2026-11-19); `profile: prototype` defaults `include_linkage_occlusion: true` | Fixed and shared by every mechanism: pivots A 6, A' 10, B 6, B' 6 mm, idealized planar envelopes; `profile: study` defaults `include_linkage_occlusion: false` |
| Outputs | `design/output/linkage/<config>/...`, hand variants such as `core/morphology/code_hand/pivot8_balanced.yaml`, sim exports | `design/output/study/...`, `report/` study reports |
| Code name | "production" | "study" |

Rules:
- **A study config never takes a prototype condition.** Do not change a packaging, bound or rule under
  `scripts/study/` because the prototype changed (for example, no pivot-8 study variant). The study's assumptions
  change only by a decision about the study itself, made in `base.yaml` for every mechanism at once.
- **The prototype config never reads study rules or outputs.** A change to the study's `base.yaml` does not reach
  `scripts/optimize/prototype/config.yaml`, and the reverse is also true.
- **Results are not compared across the two.** A prototype run's numbers (k_max, φ, pad lengths) and a study's numbers
  come from different packaging and goals; do not put them in one table or draw one conclusion from both.
- The one allowed crossing: a study may take a prototype **design vector** as a frozen reference input, copied into a
  tracked study file with its provenance (`scripts/study/study2_morphology_adaptation/references_nominal15.yaml`). It is
  then re-evaluated under the study's own rules and packaging, not the prototype's.
- Each report and each output says which of the two it belongs to.

The simulation side consumes geometry exports that carry their source commit. It does not reimplement or import
`design/core`. See `sim/isaaclab/README.md`.

The parametric hand model in `design/core/morphology/code_hand` (together with its tracked YAML parameter files)
is the **source of truth** for the 3D hand morphology and kinematics; the Onshape CAD connection (`design/core/cad/`,
`design/scripts/cad/`) is **not** a source of truth, but a downstream synchronization and verification tool (`push` /
`check`). Every joint coordinate is positive
by the right-hand rule about its local +Z axis (CCW when viewed from +Z toward the origin), and flexion is
positive on every digit: the thumb MCP and IP servos are mounted with their output on the side that makes it
so (the prototype CAD still has them the other way round, a declared deviation in `core/cad/code_hand.py`).
Joint zero is defined geometrically: fingers fully extended, and the thumb's CMC-RAA (CMC-FE), MCP and IP
centres collinear with MCP = IP = 0. The nominal axis-mounting transforms remain part of the geometry.
CAD observations (`cad_snapshot.json`, `cad_configuration`) are diagnostic records only; they are not a source of
truth and do not calibrate the model's zero.
Actuator coordinates (`CoDeHand.actuators`) are each servo's output angle from the CAD revolute mate's zero
(`*_actuator_zero_deg`); the PIP servo's is the direction of its link A'-B, not the distal segment's angle.
From `design/`, `python -m visualize.code_hand` draws the geometric zero; `--pose cad` selects the saved CAD pose.

The production PIP servo tilt is fixed at 15 degrees (`finger.pip_servo_tilt_deg` in the hand model,
`goal.hardware.pip_servo.tilt_angle_deg` in the production optimizer). Active Studies 1-2 use a separate
0-90 degree tilt sweep with a 15-degree nominal; earlier fixed-tilt references/results remain historical.
Planar collision checks use actual hardware envelopes with no universal body-clearance allowance.
