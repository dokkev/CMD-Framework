# Numbers audit: RSS 2027 manuscript vs repository data (2026-12-03)

Manuscript: `/home/dk/workspace/ContactCentricDesign-RSS2027/sections/`. Abbreviations: S3 = `/home/dk/workspace/cmd_framework/report/KiT/study3/data/`, RO = `paper-rss/SSoT/research-objective.md`. Hand keys: C = CoDe (MO-Pad, `mrmid_free`/`MRM`), S = Skeleton (`conv_e25`/`SK`), U = Coverage.
Table I was rebuilt from the JSON with the same code as `fig_paper.py:table()`, and every cell matches `table_robust.tex`. The Fig. 4 ρ values were recomputed with the `fig4()` code, the Study 1/2 values from the CSVs `fig3()` reads, and the Fig. 5 values from `rl_transfer.json`, `rl_drake_transfer.json` and `rl_task_rho.json`.

## Table

| Number as written | Where (file:line) | Source (file and key/row) | Source value | Status |
|---|---|---|---|---|
| 10% (CoDe, 7 mm) | 00_abstract:7; 04:84; table_robust:18 | S3/table_signed.json settings["friction, Isaac point"].C.E | 0.0952 | OK (rounding) |
| 222% (Skeleton) | 00_abstract:7-8; 04:78; table_robust:18 | same, .S.E | 2.2225 | OK |
| 124% (Coverage) | 00_abstract:8; 04:78; table_robust:18 | same, .U.E | 1.2359 | OK |
| "lowest distortion in both simulators and every contact model" | 00_abstract:8-9 | all E rows of Table I (table_signed + drake_fem_pad) | C lowest in all 10 E rows | OK |
| 120° (Fig. 2a range q∈[0,120°]) | 03:8 | fig2 npz (not checked numerically) | -- | not audited (figure parameter) |
| 7 mm, q_req=120° (Fig. 3a) | 03:70 | fig_paper.py fig3: `q_req, h_rep = 120.0, 7.0` | 120, 7 | OK |
| 3, 5, 7, 9 mm; q_req ∈ {90,120,150}° | 03:124-125 | design/output/study/study1_thickness_coverage/summary.csv | the same grid | OK |
| 2.4–14.6 pp, "all ten conditions where both are feasible" | 03:134-135 | summary.csv, c_pad_mean CFL − 2R-DD | 10 conditions (2R-DD infeasible at 150°/7, 9 mm); min 2.44 (90°/9 mm), max 14.56 (150°/5 mm) | OK |
| "remote matches or exceeds CFL only at smaller flexion and thickness" | 03:132 | summary.csv, 2R-remote vs CFL | remote > CFL at 90° for all of 3/5/7/9 mm and at 120° for 3/5 mm | OK with note: at 90° it holds even at 9 mm |
| "RCJ covers less than the CFL wherever feasible" | 03:133 | summary.csv | RCJ < CFL in all 11 feasible conditions | OK |
| "RCJ's Δ_prox below the bound in most conditions" | 03:145 | report/KiT/study2/data/study2_redesign_eq9_summary.csv, change_at_most_c_pad_mm vs 90·fixed_axis_change | below in 7 of 8 feasible (above only at 90°/5 mm: 3.04 vs 2.83) | OK |
| "CFL lowest Δ_prox in all nine redesign conditions" | 03:145-146 | same CSV, 3 q_req × 5/7/9 mm | CFL lowest in all 9 | OK |
| 3 mm (O's interface); 5, 7, 9 mm at q_req=120° | 04:13-15 | isaac_dose_A_all.json hands[*].thickness_mm | 5, 7, 9 | OK |
| Δ_prox "from 0.4 to 5.5 mm" (correlation set) | 04:17-18 | isaac_dose_A_all / fig4_sync.json tasks[*].hands[*].d_contact; isaac_dose_E_all | min 0.35 (`h3to5_hr`); max 5.08 (`h3to9_d5_minDs_s0`, MJWarp friction set) or 5.40 (`d5p5_s0`, Drake acquire/dial/pivot and MJWarp touch set) | **MISMATCH** (upper end) |
| friction 1.3 → 2.0 | 04:23; Fig. 4 caption 04:53; table | isaac_dose_A_all.mu; study3.md:36 | [1.3, 2.0] | OK |
| E ≤ 6% (O under a perturbed command) | 04:28 | RO R3 (noise floor 0.05° command change): ≤1.24% Drake point, ≤5.8% Drake hydro (acquisition), 4.6% shape, 2.4% soft pads; MJWarp 2.2% | max 5.8% | OK (no noise run for the FEM pad, per RO) |
| ρ, *p<0.05 (Fig. 4 caption: "over the correlation set's 7 mm members", "every 7 mm redesign") | 04:52-53 | fig_paper.py fig4 uses every hand in fig4_sync.json tasks[key].hands except C, S | grey points include 5 and 9 mm hands (`h3to5_*`, `h3to9_*`: 8 of 16–18) | **MISMATCH** (wording; see list) |
| "not significantly in the pivot and the hydroelastic dial" | 04:83 | fig4 recomputation (two-sided spearmanr, 16–18 hands) | pull 0.67* / 0.86*; acquire 0.87* / 0.85*; dial 0.69* / 0.44 (p 0.068); pivot 0.44 (p 0.068) / 0.42 (p 0.082) | OK for the plotted set |
| five training seeds (Fig. 5) | 04:65 | report/KiT/study4/data/rl_transfer.json ratio[MRM/SK/U] and rl_drake_transfer.json | 5 seeds per hand, task and simulator | OK |
| ρ, n = 9–11 (Fig. 5) | 04:66 | S3/rl_task_rho.json tasks.{walk,relay,cube}.hands | 11, 9, 11 | OK |
| −41% (O) | 04:73 | S3/isaac_conclusion_study3.json outside.mrmid_free.true_change_pct; hands.U.true_change_pct | −41.38; −41.10 | OK (soft pad 2.5×3/h kN/m, conclusion_analysis.py) |
| −39% (CoDe) | 04:73 | same, outside.mrmid_free.measured_change_pct | −39.31 | OK |
| +48% (Coverage) | 04:74 | same, hands.U.measured_change_pct | +47.95 | OK |
| 0.3 mm (Skeleton tip path) | 04:77; table_robust:14 | S3/fig4_sync.json tasks.pull.hands.S.d_skel | 0.34 | OK |
| 6.6 mm (Skeleton contact motion) | 04:77; table_robust:12 | same, .S.d_contact | 6.61 | OK |
| partial ρ = 0.88 over 15 redesigns (friction) | 04:81 | S3/isaac_dose_A_all.json tests.partial_E_Dc_given_Ds, n_hands | 0.882, 15 | OK |
| 0.91 over 14 (stiffness) | 04:81 | S3/isaac_comp.json partial_E_Dc_given_Ds, n_hands | 0.906, 14 | OK |
| p < 0.001 | 04:81 | isaac_dose_A_all tests.p_one_sided 0.0001; isaac_comp p_one_sided 0.00044 | both < 0.001 | OK with note: the stored p is the one-sided permutation p of the plain ρ(E, Δ_prox) (dose_analysis.py:195), not of the partial. A t-approximation for the partials (df 12 and 11) also gives p < 0.001. |
| torque replay: skeleton change also correlates | 04:81-82 | S3/isaac_dose_C_all.json tests.partial_E_Ds_given_Dc 0.65, CI [0.10, 0.90]; rho_E_Dc 0.75 (n=16) | positive | OK (no number in text) |
| 4% at 5 mm | 04:84 | docs/experimental/pr_mr.md "S2F and MO-Pad in Isaac Lab, Study 3 reruns", condition A, MO-Pad 5 mm | 3.5% (56 pairs) | OK (no JSON; doc table only) |
| 10% at 7 mm | 04:84 | same table (9.5%), table_signed C | 9.52% | OK |
| 38% at 9 mm | 04:84; 05_conclusion:11 | same table, MO-Pad 9 mm | 38.1% (48 pairs) | OK (doc only) |
| 2–10% (oracle) | 04:89 | table_signed.json protocols.force.{C,S,U}.E | 1.97, 10.0, 6.84 | OK |
| "lowest median distortion across interface properties, contact models and commands" without force feedback | 04:97-98 | Table I non-oracle rows + protocols["contact setpoint"] (C 8.3, S 33.3, U 25.9) | C lowest in every row | OK |
| 5° past detected contact | 04:101 | report/KiT/study3/study3.md:52 (condition E: q_touch at 0.05 N, then +5°) | 5° | OK |
| 14–20% (touch) | 04:102; table_robust:28 | table_signed.json protocols.touch | C 14.12, S 15.76, U 20.0 | OK |
| ρ = 0.88 (touch, Δ_skel) | 04:103 | S3/isaac_dose_E_all.json tests.rho_E_Ds | 0.878 (n=18) | OK (n not stated; 18 hands incl. d4p5/d5p5) |
| partial ρ = 0.68 (Δ_MCP, palm-fixed) | 04:107 | docs/experimental/pr_mr.md:265-268; study3.md:152; RO R3.1 | 0.68 (p < 1e-4, 29 hands, pivot, Drake point, anchor f1) | OK with note: this is the pivot only. In the dial y, Δ_MCP's partial is 0.71 but Δ_skel's is 0.72 too. |
| 98% (Skeleton, rolling) | 04:115 | rl_transfer.json tasks.walk.ratio.SK, mean |r−1| (fig5 formula); rl_task_rho walk.hands.SK | 0.978; 0.983 | OK |
| fingertip dial: Skeleton least, CoDe most | 04:116-117 | rl_transfer relay (fig5 formula) | SK 0.21, U 0.29, MRM 0.43 | OK |
| cube: CoDe least | 04:117-118 | rl_transfer cube | MRM 0.25, U 0.48, SK 0.53 | OK |
| Δt 1 mm vs others 4 mm | 04:118 | rl_task_rho.json metrics.{MRM,SK,U}.dt; fig_paper.py fig5 gov["cube"] | 1, 4, 4 | OK |
| ρ = 0.85–0.90 | 04:121 | rl_task_rho.json walk.prox / relay.skel / cube.dt | 0.845, 0.867, 0.905 | OK (0.905 shows as 0.90 in Fig. 5 via :.2f) |
| "other two measures correlate more weakly or negatively" | 04:121 | rl_task_rho.json | walk: base 0.14, skel −0.67; relay: prox −0.70, base −0.35; cube: prox 0.36, base 0.58 | OK |
| least-deviating redesign unchanged in Drake (both models) | 04:121-122 | rl_drake_transfer.json hydro/point (fig5 formula) | walk MRM (0.14 / 0.63); relay SK (0.05 / 0.16); cube MRM (0.20 / 0.28) | OK |
| 9 mm (38%) | 05_conclusion:11 | as 04:84 | 38.1% | OK; agrees with Results |
| Δ_prox 1.1 / 6.6 / 3.9 | table_robust:12 | fig4_sync.json tasks.pull.hands.{C,S,U}.d_contact | 1.07, 6.61, 3.91 | OK |
| Δ_MCP 1.1 / 4.0 / 4.3 | table_robust:13 | hard-coded in fig_paper.py:1201 `dmcp = {"C": 1.06, "S": 4.05, "U": 4.26}`; pr_mr.md:19,100 (U 4.26, MR-mid 1.06) | 1.06, 4.05, 4.26 | OK with note: rl_task_rho.json metrics.*.base (anchor_f1 recomputation) gives 1.063, 4.054, **4.216** for U, which shows as 4.2. |
| Δ_skel 4.8 / 0.3 / 3.4 | table_robust:14 | fig4_sync.json tasks.pull.hands.*.d_skel | 4.78, 0.34, 3.38 | OK |
| MJWarp μ: 10 / 222 / 124 | table_robust:18 | table_signed settings["friction, Isaac point"] | 9.52 / 222.25 / 123.59 | OK |
| MJWarp k 2.5→1 kN/m: 8 / 239 / 173 | table_robust:19 | settings["stiffness, Isaac point"]; study3.md:63 (2.5e3 → 1e3 N/m) | 7.60 / 238.75 / 172.5 | OK |
| MJWarp μ soft: 10 / 208 / 129 | table_robust:20 | settings["friction softer pad, Isaac point"] | 10.26 / 207.64 / 128.57 | OK |
| Drake point: 8 / 86 / 72 | table_robust:22 | settings["friction, Drake point"] | 8.45 / 86.06 / 71.67 | OK |
| Drake hydro: 13 / 388 / 254 | table_robust:23 | settings["friction, Drake hydro"] | 12.82 / 387.72 / 253.82 | OK |
| Drake soft hydro: 17 / 490 (n=3) / 347 | table_robust:24 | settings["friction softer pad, Drake hydro"] (pairs 51 / 3 / 22) | 16.67 / 490.0 / 347.22 | OK |
| Deformable pad: 21 / 159 / 103 | table_robust:25 | S3/drake_fem_pad.json hands.{mrmid_free,conv_e25,U}.E (pairs 34/31/31) | 20.73 / 158.59 / 102.99 | OK |
| joint torque: 11 / 37 / 28 | table_robust:27 | protocols.torque | 11.15 / 37.17 / 27.61 | OK |
| touch: 14 / 16 / 20 | table_robust:28 | protocols.touch | 14.12 / 15.76 / 20.0 | OK |
| oracle: 2 / 10 / 7 | table_robust:29 | protocols.force | 1.97 / 10.0 / 6.84 | OK |
| Hold dev 8 (17) / 113 (239) / 92 (174) | table_robust:32 | S3/outcome_dev.json tasks.pull / hydro.pull | 8.37 (16.64) / 113.32 (239.47) / 92.31 (173.51) | OK |
| Acquisition 15 (15) / 65 (67) / 71 (64) | table_robust:33 | outcome_dev acquire | 14.83 (15.34) / 65.16 (66.96) / 70.83 (64.12) | OK |
| Dial 11 (6) / 31 (22) / 33 (18) | table_robust:34 | outcome_dev dial | 11.33 (5.79) / 31.2 (22.13) / 33.02 (18.34) | OK |
| Pivot 4 (4) / 13 (12) / 10 (11) | table_robust:35 | outcome_dev pivot | 4.32 (4.38) / 12.79 (12.49) / 10.1 (10.66) | OK |
| bold = CoDe lowest in every row | table_robust | all rows above | true in all 10 E rows and all 8 deviation cells | OK |
| 0.05 N | not in the manuscript | (study3.md:52 touch threshold) | -- | not present |

## Internal consistency

- **10 / 222 / 124%.** The abstract (7-8), Results (04:78, 04:84) and Table I row 1 all agree.
- **38% at 9 mm.** Results (04:84) and Conclusion (05:11) agree.
- **0.3 / 6.6 mm.** The text (04:77) and Table I agree. "Skeleton keeps the path within 0.3 mm" equals Δ_skel = 0.34, which rounds to 0.3.
- **2–10% and 14–20%.** Both match Table I's oracle and touch rows.
- **"Lowest in every condition."** The abstract and 04:97 hold over all Table I rows. They also hold for the retargeted setpoint, which is not in the table: C 8.3, S 33.3, U 25.9.
- **Fig. 4 (CoDe lowest in each panel).** This holds in all eight task × model panels: C is 8.5 / 12.8, 10.4 / 13.5, 18.0 / 5.9 and 6.7 / 6.3 against S and U.

## MISMATCH / NOT FOUND

1. **"Δ_prox from 0.4 to 5.5 mm"** (04:17-18). No member of the correlation set reaches 5.5 mm.
   - The largest Δ_prox is 5.40 mm (`d5p5_s0`, in fig4_sync acquire/dial/pivot and isaac_dose_E_all), or 5.08 mm in the 15-hand MJWarp friction set (isaac_dose_A_all).
   - The value 5.5 seems to come from the hand's name (`d5p5` = target 5.5), not its measured Δ_prox.
   - Correct range: **0.4 to 5.4 mm**, or 0.4–5.1 mm if the set means the 15 MJWarp hands. paper-rss/SSoT.md:209 records the same 5.5 and needs the same fix.
2. **Fig. 4 caption: "every 7 mm redesign" / "the correlation set's 7 mm members"** (04:52-53). `fig_paper.py:fig4` plots and correlates every hand in `fig4_sync.json`, and these include the 5 mm (`h3to5_*`) and 9 mm (`h3to9_*`) members: 8 of the 16–18 grey points.
   - The plotted ρ values (pull 0.67/0.86, acquire 0.87/0.85, dial 0.69/0.44, pivot 0.44/0.42) are therefore over 5–9 mm members.
   - Restricted to the 7 mm members (n = 8–10), the values become: pull 0.74 (p 0.037) / 0.81, acquire 0.92 / 0.84, dial 0.68 / −0.02, pivot −0.04 / −0.05.
   - Either the caption should say "the correlation set's members (5–9 mm)", or the figure should be filtered to 7 mm, which would change ρ and weaken the "relationship holds in the four Drake tasks" sentence (04:82-83).
   - I inferred the thickness of the `h3to5_*` / `h3to9_*` keys from `thickness_mm` in isaac_dose_A_all.json. They have the same keys and the same Δ values in fig4_sync, but fig4_sync has no thickness field.

Minor notes, not mismatches:

- Table I Δ_MCP for Coverage is 4.26, hard-coded in fig_paper.py. anchor_f1/rl_task_rho gives 4.22 (4.2) for the same hand.
- The "p < 0.001" at 04:81 comes from the plain-ρ permutation test, not from the partial ρ it is attached to. The partial would also be < 0.001.
- 4% (5 mm) and 38% (9 mm) exist only in docs/experimental/pr_mr.md, with no data JSON in report/KiT/study3/data. memory "paper data in report" requires paper inputs in report/studyN/data.
- Partial ρ 0.68 is from the pivot only, over 29 hands, with the object anchored to the palm (f1).
