# SiT experiment queue (Studies 2 and 3, concurrent)

One row per experiment. Status: queued / running / done / blocked / dropped. A row is `done` only when its outputs
are verified. Findings go to [findings_log.md](findings_log.md); raw records to [experimental/](experimental/).

Resources (2026-12-11): 1 GPU (RTX 4070 Ti SUPER, 16 GB), 8 CPU cores. GPU priority: Study 3 training > Study 3
evaluation > Study 2 batched sweeps > benchmarks. CPU: native MuJoCo 4.1 (`sim/`), Drake (`sim/`), at most 4 workers,
`nice`, leaving cores for the training process.

| ID | Question | Study | Configuration | Resource | Depends on | Priority | Status | Result | Design implication |
|---|---|---|---|---|---|---|---|---|---|
| Q1 | Does the task cylinder's rolling or sliding suffer from multi-contact instability? (S2-A) | 2 | C, F, W, bump, flat; roll / slide; OFF / ON; 1, 2 N; 20 mm/s | CPU | – | high | done | [S2-18](experimental/study2_controlled.md), `data/study2_roll_slide_mj41.json` | rolling clean on every pad; sliding hops on every pad |
| Q2 | Is the sliding hop caused by contact count? | 2 | speed 3–30 mm/s x pads x cylinder/cube x OFF/ON x 1, 2 N; one-variable ablation | CPU | Q1 | high | done | [S2-19](experimental/study2_controlled.md), `data/study2_slide_speed_mj41.json` | no: speed and load; morphology cannot fix it |
| Q3 | Does multi-CCD's static fidelity survive calibration and held-out objects? (S2-B) | 2 | native CPU, ball @ 5 N calibration vs Newton hydro, 4 held-out objects x 3 loads | CPU | – | high | done | [S2-20](experimental/study2_controlled.md), `data/study2_calibration_native_mj41.json` | yes for C, F; W fails under ON |
| Q4 | When do flat faces lodge in W? | 2 | W x cube/bar x OFF/ON x timeconst 8–16 ms x start gap 0/0.3/1 mm | CPU | Q3 | high | done | [S2-21](experimental/study2_controlled.md), `data/study2_w_lodging_mj41.json` | ON + tc >= 12.5 ms + close start; OFF never |
| Q5 | Are the pilot hands' runtime settings what we think? (S2-F) | 2 | V1EC, V1EFR, V1W x OFF/ON: read-back opt, geoms, buffers under scripted walk | GPU (short) | – | high | done | [S2-22](experimental/study2_controlled.md), `data/study2_s2f_*.json` | flags as declared; no overflow |
| Q6 | Do C / F / W and multi-CCD change what the walk policy learns and how it uses contact? (pilot) | 3 | V1EC OFF, V1EC ON, V1EFR ON, V1W ON; seed 20; 200 iterations at 4,096 envs | GPU | Q5 | high | partial: V1EC OFF done; ON runs out of GPU memory | [S3-1](experimental/learning.md), `data/study3_pilot_*.json` | F11, F12 |
| Q6b | Matched pilot at a batch every condition fits | 3 | V1EC OFF, V1EC ON, V1EFR ON, V1W OFF at 2,048 envs; seed 20; 200 iterations | GPU | Q6 | – | stopped after V1EC OFF (user, 2026-12-11: RL suspended; cheaper experiments first) | `sim/isaaclab/logs/stay_in_touch/s3_pilot/` | – |
| Q13 | Same motion on every face: the trained C policy zero-shot and the scripted walk on V1EC / V1EFR / V1W, OFF / ON | 3 | eval 1,024, contact usage 64, audit 64 | GPU (short) | – | high | done (S3-2) | `data/study3_screen/` | C policy unchanged on F and multi-CCD on; fails zero-shot on W; scripted walk barely moves the cylinder |
| Q7 | Does the walk policy slide the cylinder on the pads, and how fast? (links Q1–Q2 to Study 3) | 3 → 2 | contact slip speed at pad contacts in pilot rollouts | GPU (eval) + CPU | Q6 | high | done for V1EC OFF | S3-1 | yes: 28% of touching steps > 5 mm/s; the hop is task-relevant |
| Q8 | Does W under ON lodge objects during learned manipulation? | 3 → 2 | audit of the V1W ON pilot for objects below crest level | GPU (eval) | Q6 | medium | queued | – | – |
| Q9 | Independent hydroelastic reference in Drake (S2-E) | 2 | Drake hydroelastic from the pad SSoT (`sim/scenes/drake_pad.py`): static indentation, 5 pads x 5 objects x 3 loads | CPU | – | medium | done | [S2-26](experimental/study2_controlled.md), `data/study2_drake_static.json` | C/F confirmed; W/bump reference unsettled |
| Q9b | Why do Drake and Newton hydro differ on W and bump? | 2 | one crest / one sphere vs analytic response; modulus mapping | CPU | Q9 | low | queued | – | only if W/bump fidelity becomes a claim |
| Q10 | Tilted cylinder and transient load under ON (S2-D) | 2 | native CPU re-run of S2-5/S2-9 conditions | CPU | – | medium | done | [S2-23](experimental/study2_controlled.md), `data/study2_tilt_transient_mj41.json` | bump holds the rim either way; W fails under ON |
| Q11 | Opposing contacts (S2-C) | 2 | two identical pads; close, hold, shear, release; ball / cylinder / cube; 2, 5 N; OFF / ON | CPU | – | medium | done | [S2-25](experimental/study2_controlled.md), `data/study2_opposing_native_mj41.json` | ON removes the squeeze failure of C, F; W, bump stable |
| Q11b | Is the sliding hop a drive artefact? | 2 | velocity vs position drives | CPU | Q2 | high | done | [S2-24](experimental/study2_controlled.md), `data/study2_slide_drive_mj41.json` | no: any drive that makes it slide shows it |
| Q12 | Bump in the full hand | 3 | builder support for sphere-primitive pads (Phase 5 infrastructure) | – | – | low | queued | – | only if the pilot shows a reason |

### Co-design extension (2026-12-11; experimental/study2_working.md)

| ID | Question | Track | Configuration | Resource | Depends on | Priority | Status | Result | Design implication |
|---|---|---|---|---|---|---|---|---|---|
| A1 | Where does Newton hydroelastic spend its time? | A | stage breakdown by source module, host overhead, CUDA-graph replay; C, W, bump with a cube | GPU | – | high | running (sparse) | `data/study2_hydro_profile.json` | – |
| A2 | How coarse can hydroelastic go before fidelity breaks? | A | SDF resolution 64/48/32/24, band, reduction, substeps 4/2/1 | GPU | A1 | high | sparse part in A1 | – | – |
| A3 | Drake resolution baseline | A | resolution hint 0.5/1/2 mm | CPU | – | high | done (S2-29): acts on spheres only | `data/study2_drake_restoring.json` | F16 |
| B1 | Force–displacement against fine/coarse hydro | B | existing indentation objects | CPU + GPU | A2 | high | queued | – | – |
| B2 | Restoring moment against tilt (R2) | B | block 16 mm, +-4 deg, both axes, 2 and 5 N; calibrated (Newton and Drake refs) and nominal; vs Drake | CPU | – | high | done (S2-29, S2-30, S2-33) | `data/study2_tilt_wrench_*` | F15, F17 |
| B3 | Contact transitions (R3) | B | rolling wrench vs Drake (S2-34); sliding at policy operating points (S2-27/28) | CPU | – | medium | partial: rolling done | `data/study2_roll_wrench.json` | smooth point loses rolling resistance; W/bump keep part |
| B4 | Feature pitch / radius | B | only if B1–B3 support the hypothesis | CPU | B1–B3 | low | queued | – | – |
| B5 | Settle the W / bump hydroelastic reference | B | one crest / one sphere vs analytic; Newton vs Drake | CPU + GPU | – | high | W done (S2-32: Drake right, Newton SDF too coarse); bump open | `data/study2_hydro_single_feature.json` | F10 |
| C1 | Joint comparison of the five strategies | C | fidelity, reliability, cost, memory, utility | CPU + GPU | A2, B1–B3 | medium | queued | – | – |

### Representation refocus (2026-12-11, experimental/study2_working.md §0)

| ID | Question | Aspect | Configuration | Resource | Priority | Status | Result |
|---|---|---|---|---|---|---|---|
| R1a | What contacts does the solver receive per object and pad? | R1 | ball, cylinder, cube at 5 N, calibrated | CPU | P0 | done (S2-31, Figure 1) | `data/study2_contact_geometry_mj41.json` |
| R2a | Calibration against the right W reference | R2 | S2-20 protocol vs Drake | CPU | P0 | done (S2-33) | `data/study2_calibration_native_drake_mj41.json` |
| R2b | W's usable load range at the Drake-calibrated stiffness | R2/R3 | block and cube, 1–5 N, staged and sudden | CPU | P1 | queued | – |
| R2c | Bump's reference (why Drake and Newton differ for the full pad when one sphere agrees) | R2 | sphere array vs one sphere; base box overlap | CPU + GPU | P1 | queued | – |
| R3a | Wrench continuity while rolling | R3 | point vs Drake hydro, 1–2 N, 20 mm/s | CPU | P0 | done (S2-34) | `data/study2_roll_wrench.json` |
| M1 | Cheaper hydroelastic baseline carrying the same wrench | model-side | Newton profile, SDF resolution/band, substeps | GPU | deferred | suspended 2026-12-11 (analytical-first; first profile kept: host overhead 70%, contact-surface generation 58% of GPU time) | – |

### Analytical-first stages (2026-12-11; the analytical results 2A–2C are Study 0 §7b, a design foundation, not a contribution; plan in `experimental/study2_working.md`, record `experimental/study0_analysis.md`)

| ID | Question | Stage | Status | Result |
|---|---|---|---|---|
| 2A-1 | Continuous Winkler reference with closed-form tests | 2A | done | `design/core/contact_mechanics/foundation.py`; lift-off 0.06–0.14 deg for a 16 mm block |
| 2A-2 | Winkler vs Drake vs point on the tilt test | 2A | done | C agrees; Drake 1–2 mm inward on flat faces (F19, open) |
| 2B-1 | Ideal sparse sets under preload (1, 2 Gauss, 2 edges, N uniform) | 2B | done | coverage of the potentially active area, CoP error ~N^-2 (F18) |
| 2B-2 | 2D: unequal stiffness, coupling between rotation axes | Study 0 | dropped (2026-12-11: analytical work only when a design decision needs it) | – |
| 2C-1 | Capability LP, generated and continuous sets | 2C | done | capability follows the hull; wedging on flanks (F20) |
| 2C-2 | Compliant (bounded) wedging capacity; preload sweep of capability | Study 0 | dropped unless a design decision needs it | – |
| 2D-1 | Morphology-constrained discrete sets for W and bump across positions relative to features | 2D | queued | – |
| 2E-1 | Static collision queries (no time integration) vs 2D predictions; force resolution separated | 2E | queued | – |
| 2F | Targeted simulator validation | 2F | only after 2D/2E predictions | – |

Suspended (2026-12-11): large RL; broad MuJoCo sweeps; hydroelastic performance optimisation; unstructured morphology
sweeps; general sliding investigation. Low-cost Study 3 screening (Q13) is finishing (existing-policy evaluation).

### Paper figure (2026-12-11)

| ID | Question | Status |
|---|---|---|
| FIG-C | The central figure: real pad morphologies (C, F, W, bump), the contacts the solver generates on them, and the wrench response that follows (CoP / moment against tilt, opposing-contact outcome) — from S2-30/S2-31/S2-35 and S2-25 data; not the quadrature convergence plot | queued |

### Experiments A–C (2026-12-11)

| ID | Question | Status | Result |
|---|---|---|---|
| P0 | One set of wrench measurands; conventions frozen | done (S2-36) | `data/study2_tilt_measurands*.json` |
| A | Morphology–representation screen; candidates | done | `experimental/study2_expA.md`; candidates: staggered p6, curved-base p6, grid p8 |
| B | Candidates through MuJoCo: calibration vs own Drake reference, tilt wrench, reliability | done (B2, B3, B5; B1 static contact overlay and B4 rolling pending) | `experimental/study2_expB.md`: bump_s6 selected |
| C | Against model-side alternatives (stiffness sensitivity, multi-CCD, hydroelastic), cost | done (C1, C3/C4 coupon level) | `experimental/study2_expC.md` |
| D | Full-hand bump_s6: builder support for sphere-primitive pads, reliability and throughput in the training pipeline | done (first pass) | `experimental/study2_expD.md`: builds and runs; memory = C hand with default buffers, 2x with buffers sized for the gap's candidates |
| D2 | Smaller gap for pad spheres: 4,096 envs without dropped contacts | done | 2 mm sphere-pad gap (default now): candidates 196–221, 13.6 GB at 4,096 envs, rollouts unchanged |
| E | Master comparison: directional MCCD OFF/ON, matched S6 sphere vs mesh, S6 positional robustness, missing reliability, coupon and full-hand cost | in progress | – |
| F | Nonlinear FEA reference (Drake FEM, Neo-Hookean): verification, convergence, normal and tilt wrench, material sensitivity, FEA calibration | in progress (P1 feasibility) | – |
| G-R | Hydroelastic re-calibrated per resolution (Drake resolution hint 0.25/0.5/1/2 mm: k refitted to the FEA at each; Newton: one reachable stiff target at each SDF resolution) — separates the resolution effect from the stiffness change it causes | queued (researcher, 2026-12-12) | – |
| G | Reviewer follow-up: tuned hydroelastic (SDF resolution, narrow band, reduction, buffers, substeps; limited sweep) on C/F vs S6 point, S6 + hydro; fidelity vs FEA, reliability, cost, Pareto under matched workloads | queued, starts only after E and F are complete | – |

## Studies 3-5 (overnight, researcher's additions 2026-12-12 01:30)

| ID | Item | Status |
|---|---|---|
| S3 | Arrangement: 6 matched arrangements (SSoT `s3_*`), MuJoCo vs Drake at the E4 positions, FEA for selected | queued after Study 2 |
| S4A | Observe: ordinary task training (V1EC OFF exists; V1S6 OFF 4096; V1EC/V1EFR ON 2048), audits, contact usage | queued |
| S4B-1 | Baseline morphology, nominal contact model | queued |
| S4B-2 | Adversarial failure discovery (simplified environment first) | queued |
| S4B-2c | Control: adversarial RL vs random and scripted search at a matched sample budget (first-failure samples, distinct mechanisms, severity) | queued (researcher) |
| S4B-3 | Mechanics-based diagnosis of each discovered failure with Study 0-2 tools (minimal reproduction) | queued |
| S4B-4 | Morphology redesign (geometry, material, arrangement) | queued |
| S4B-5 | Independent adversarial validation: a new adversary trained from scratch (new seeds) on the redesigned morphology, never the old policy | queued (researcher) |
| S4B-6 | Ordinary manipulation validation of the redesign (task policy, learning efficiency) | queued |
| S5 | Validate: utility, learning curves, equal-step and equal-wall-clock comparisons, counterfactual contact settings | queued |
