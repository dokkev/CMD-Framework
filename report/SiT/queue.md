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
| Q6b | Matched pilot at a batch every condition fits | 3 | V1EC OFF, V1EC ON, V1EFR ON, V1W OFF at 2,048 envs; seed 20; 200 iterations; same evaluation | GPU | Q6 | high | running | – | – |
| Q7 | Does the walk policy slide the cylinder on the pads, and how fast? (links Q1–Q2 to Study 3) | 3 → 2 | contact slip speed at pad contacts in pilot rollouts | GPU (eval) + CPU | Q6 | high | done for V1EC OFF | S3-1 | yes: 28% of touching steps > 5 mm/s; the hop is task-relevant |
| Q8 | Does W under ON lodge objects during learned manipulation? | 3 → 2 | audit of the V1W ON pilot for objects below crest level | GPU (eval) | Q6 | medium | queued | – | – |
| Q9 | Independent hydroelastic reference in Drake (S2-E) | 2 | Drake hydroelastic from the pad SSoT (`sim/scenes/drake_pad.py`): static indentation, 5 pads x 5 objects x 3 loads | CPU | – | medium | done | [S2-26](experimental/study2_controlled.md), `data/study2_drake_static.json` | C/F confirmed; W/bump reference unsettled |
| Q9b | Why do Drake and Newton hydro differ on W and bump? | 2 | one crest / one sphere vs analytic response; modulus mapping | CPU | Q9 | low | queued | – | only if W/bump fidelity becomes a claim |
| Q10 | Tilted cylinder and transient load under ON (S2-D) | 2 | native CPU re-run of S2-5/S2-9 conditions | CPU | – | medium | done | [S2-23](experimental/study2_controlled.md), `data/study2_tilt_transient_mj41.json` | bump holds the rim either way; W fails under ON |
| Q11 | Opposing contacts (S2-C) | 2 | two identical pads; close, hold, shear, release; ball / cylinder / cube; 2, 5 N; OFF / ON | CPU | – | medium | done | [S2-25](experimental/study2_controlled.md), `data/study2_opposing_native_mj41.json` | ON removes the squeeze failure of C, F; W, bump stable |
| Q11b | Is the sliding hop a drive artefact? | 2 | velocity vs position drives | CPU | Q2 | high | done | [S2-24](experimental/study2_controlled.md), `data/study2_slide_drive_mj41.json` | no: any drive that makes it slide shows it |
| Q12 | Bump in the full hand | 3 | builder support for sphere-primitive pads (Phase 5 infrastructure) | – | – | low | queued | – | only if the pilot shows a reason |
