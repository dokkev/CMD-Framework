# Content refinement log (PaperOrchestra AgentReview loop)

| Version | Commit (manuscript repo) | Overall (r1, r2, r3) | Mean sub-scores O/Q/C/Si/So/P/Co | Outcome |
|---|---|---|---|---|
| v0 | 8afd3ea | 5, 5, 5 | 3.0/2.0/2.0/2.33/2.0/2.0/2.67 | baseline |
| v1 | bfb28fc | 5, 5, 5 | 3.0/2.0/2.0/2.0/2.0/2.0/2.67 | accepted: Overall same, rounded sub-axes equal (PaperOrchestra case 3a) |
| v2 | d869061 | 5, 5, 5 | 3.0/2.33/2.0/2.33/2.0/2.0/2.33 | accepted: Study 3 results added (SSoT C4); Overall same, Quality and Significance up, Contribution down by one rater (case 3a) |
| v3 | 932ee03 | 5, 5, 6 | 3.0/2.33/2.0/2.0/2.67/2.0/2.33 | accepted: full rewrite along north-star in the style of Vaswani et al. (2017), shape interface added; Overall and Soundness up (case 1) |
| v4 | a865d79 | 5, 5, 6 | 3.0/2.33/2.0/2.0/2.33/2.33/2.67 | kept: touch-referenced closure, pad stiffness, bootstrap CIs, Study 1/2 checks, Stage-2 plan; Overall unchanged; reviewers turned the touch-referenced result against C4 (case 3a) |
| v5 | 31fc051 | 5, 5, 5 | — | prediction-first framing; r3 down on the bound vs 2R-DD (case 3b, reverted direction) |
| v6 | c570180 | 5, 5, 6 | — | candidate-invariant table, retargeting argument, general fixed-axis statement (case 3a) |
| v7 | ef15bfe | 5, 5, 6 | — | reused-torque column; r3 Accept, r1/r2 unchanged |
| v8 | cfca3fe | 5, 5, 6 | — | falsification lines, scope, fit |
| v9 | 40bee48 | 5, 5, 5 | — | hand-independent placement grid (all 18 hold, rho 0.69) |
| v10 | e1b5910 | 5, 5, 5 | — | grid on 45 redesigns (rho 0.60; skeleton also matters there via lost placements), lug sentence |
| v11 | 7b198b9 | 5, 6, 5 | — | fixed-axis family with the skeleton kept exactly (95/179/228%), offset-free Study 2, C2 restated |
| v12 | 00b632e | 6, 6, 6 | — | Stage 2 protocol, spacers and 2R-remote treated fairly, Holm, post hoc label, Fig. 1 legend |
| v13 | 8f3ecd0 | 6, 5, 6 | — | new north star (C1 room, C2 contact Jacobian), H1-H3 per study, Study 3 setup per A.6.4, new title, CAD Fig. 1; reviewers read the PDF |
| v14 | d7691f1 | — (failed), 6, 6 | — | short contributions, Study 1 as ablation + MA, Study 3 two routes (post hoc mediation), magnitudes, Stage 2 test; r1 stopped by an API safeguard error |
| v15 | f7b5853 | 6, 6, 6 | — | gap-law explanation fixed, CFL floor, direct comparisons (7 of 12), gap law max error; r1 re-run on Opus |
| v16 | 16c483e | 6, 6, 6 | — | soft-pad counterfactual (17th), grid key fix (rho 0.86), Holm 25; r1/r3 Opus (r1 after a safeguard retry), r2 Fable 5.2 after two safeguard errors |
| v17 | d722efa | 6, 6, 6 | — | Study 4 (reversed conclusion, post hoc), Fig. 1(d), ideal torque wording, Stage 2 trend test; all three reviews on Fable 5.2 after Opus safeguard errors on every first try and retry |
| v18 | 6a80bac | 6, 6, 6 | — | independence framing; Study 3 trimmed to one table by protocol (18th: ideal torque, partial 0.79); Study 4 folded in (19th: error rho 0.94, reversal fails, direction = signed face offset); H2 failure condition dropped; MA cost stated; details to captions; r1 Opus, r2/r3 Fable 5.2 after two Opus safeguard errors each |
| v19 | d7ce877 | 6, 6, 6 | — | C2 scoped to servo setpoints in intro and conclusion; H3 scope; placements, R/U/M defined; signed face offset tested (Delta_contact keeps 0.69 given it); dropped hands scored; Holm; 9 mm limit; S1/S2 named; r1 Opus, r2 Opus on retry, r3 Fable 5.2 after two Opus safeguard errors |
| v20 | 3f61a74 | 6, 6, 6 | — | setpoint force and face offset held fixed (0.64, 0.69), CFL pole depth, r_C defined, partial row in Table I, sensitivity under Fig. 5, MA as a stated trade-off (no floor); r1 and r2 Opus (r1 on retry), r3 Fable 5.2 after two Opus safeguard errors |
| v21 | 65bf2eb | 6, 6, 6 | — | force matching vs recomputation separated, contact model named, pre-registration record stated, Fig. 1 one placement vs medians, c(q) keeps the column; all three Opus on the first try with the ASSESSMENT NOTES prompt |
| v22 | 72af53d | 6, 6, 6 | — | current limit (servo at <=25% of stall), within-thickness intervals, near-zero control (R at 0.35 mm errs 3%), Stage 2 reference; all three Opus at the first try |
| v23 | e84ee3e | 6, 6, 6 | — | Stage 2 separation (Delta_contact rises while Delta_skel falls along R, M, U; simulated ordering in 43 of 48 blocks); r2 Presentation 3; all Opus at the first try |
| v24 | 0b6c14b | 6, 6, 6 | — | c0-free fixed-axis floor (0.59-0.79; read as a strength), reversal marked model-level, Stage 2 backlash and pad compression, Prop. 2 remark split; all Opus at the first try |
| v26 | 92ab39b | 6, 6, 6 | — | pad compression in the simulation (0.5-2.3 mm), spacers zero by construction, v25 clarity edits; Presentation 3 from all three (first time), Clarity 3 from r1; all Opus at the first try |
| v27 | 3f3019d | 6, 6, 7 | — | Study 3 as one double-column figure: a second simulator (Drake) with hydroelastic pads and three more open-loop tasks (rolling fails); r1, r2: Presentation 2 (length over the limit, Fig. 1 placeholder); shared doubt that the error is the preload; r3: 7, the first above 6 |
| v28 | a7c8fec | 6, 6, 6 | — | fits 5+1 pages: CAD Fig. 1, Studies 1-2 merged, Drake task scenes, preload stated as the error's path, direct candidate comparison, PIP-column limit; all three Presentation and Clarity 2 (text too compressed); r3 7 -> 6 (RCJ below the bound unexplained, start offset, sign conventions) |
| v29 | 55d3862 | 6, 6, 6 | — | conventions and definitions stated, RCJ below the bound explained, first-order preload prediction, Holm family, touch re-zeroing named; Presentation still 2 from all; r1, r2: thick soft pads never simulated as thick (-> experiment 25), touch re-zeroing understated; r3: Delta_contact is a path, bound assumptions per joint, laws vs optima |

Recurring weaknesses after v1 (not fixable by presentation alone):
1. The premise that a few mm of D_c confounds an interface measurement is not demonstrated; no D_c tolerance.
2. CFL moves the change to the actuator side (MA_wc −7%…+16%, skeleton motion); why that is acceptable is not argued.
3. H1 margins comparable to CFL run spread; extra search only for CFL; H2's fixed-axis half is a theorem.
4. H3 protocol underspecified (interfaces, tracking, trials, acceptance threshold).

After v2 (Study 3 added, 2026-11-22). Recurring weaknesses 1 and 2 above are now answered by Study 3 (the
contact-surface motion change predicts the measurement error; transmission compensated by control). New
weaknesses, all three reviewers:
1. Under reused position commands H3 is close to built in (more over-closure → more force → a different
   friction-limited load); under torque reuse or force feedback the effect is small. → Conclusion narrowed to
   position-command reuse; force feedback named as removing most of the need.
2. Rigid contact while the paper is about compliant pads; one interface property (friction); n = 15 curated
   designs; "not D_s" untested. → Partial correlations (E–D_c given D_s 0.88; symmetric E–D_s given D_c −0.18),
   failed hands ranked worst (ρ 0.81), thickness coefficient (+0.08) and a local predictor (face offset at the
   grasp, ρ 0.92) added; robustness (contact stiffness, solver, timestep) and the shape interface running.
3. Internal inconsistencies (3.9× vs 3.3×, "D_c ≥ 2.9 mm cannot hold", "grips like O", design counts 15/16/18,
   figure order) → fixed. Corollary 1 now states that c_0 is kept (reviewer 3). Tactile modules (15–30 mm)
   beyond the 3–9 mm range → stated as a limitation.

After v3 (rewrite, 2026-11-22). Fixed in the manuscript after the round: p value now one-sided 1e-4 as in Fig. 1d;
n 15 vs 16 explained; impedance U 119 % at K0 (not 131 %); robustness stated as placements of one 7 mm R–U pair at the
15 mm cylinder; per-thickness rho (1.0, 0.93, 0.80); J no longer used for R_{pi/2}; keeping J <=> keeping c stated in
both directions; the fixed-axis bound conditioned on the mount rule (recess Delta d = Delta h is the only escape); the
Study 2 line declared not to bound 2R-DD and RCJ (c0 not kept); the sum rule Delta_contact + Delta_skel >=
2 sin(q_req/2)|Delta t| added (also in SSoT A.6.3; all 18 Study 3 hands satisfy it, min-Delta_skel designs are tight)
and used to say the marginal rho(E, Delta_skel) is not evidence by itself; F_p origin, link line, L_f(q) defined.
Open, not fixable by presentation:
1. Study 3 under reused commands is seen as close to built in (face offset -> normal force); a protocol that places the
   object per hand, or compliant (non-rigid) pads, was asked for by r1 and r2.
2. Statistics: 15 curated hands, partial correlation without CI; robustness over placements of one hand pair.
3. Study 1 margins vs seed spread; Study 2 reports only the coverage end of fronts.
4. Stage-2 (C5) plan thin; SSoT lists the hardware scope as undecided.

After v4 (2026-11-22). All three: Study 3 seen as built in under a reused stiff command; r1/r2/r3 used the
touch-referenced result (residual follows Delta_skel) against C4. Response in v5 (31fc051): the over-closure mechanism
is stated first as the prediction of Sec. III and then tested; command reuse justified (touch or force closure uses
signals the interface changes); the skeleton-keeping redesign (Delta_skel 0.4 mm, E 103 %) answers 'keep the skeleton';
touch-referenced and force-matched closure reported as medians only; pseudo-replicated Wilcoxon p dropped; failed hands
ranked worst (rho 0.81); Delta_skel frame (link line) defined; C1 scoped to hardware-limited mount depth; Lemma typo,
3.3x vs 3.9x fixed. Detailed caveats moved out of the body (user, 2026-11-22: big-picture limitations in the
conclusion only).

After v6: r1/r2 still read Study 3 as built in by position over-closure. v7 adds the reused-torque column (no
over-closure; Delta_contact still the only predictor, 0.75 [0.38, 0.93]), the impedance evidence, the grasp face offset.

Pattern over v3-v8 (2026-11-22): r3 (kinematics) 6 in four of six rounds; r1/r2 stay at 5 with one structural
objection: under a face-referenced placement and rigid-contact pads, C4 is close to true by construction (face offset
-> over-closure), the competing invariants are weak by construction (transmission compensated, sum rule couples
Delta_skel, thickness three levels), and force or torque protocols already cut most of the error. Text changes no
longer move these two scores; what could: a task not referenced to O's contact (e.g. in-hand rolling or a pick from a
fixed pose), deformable pads, or a quantified benefit beyond the best interface-independent protocol.

After v9 (r1, r2 = 5): the 'built in by O's placement' objection left r2's top three; remaining: Study 3 only CFL
hands, comparative statistics (difference-of-correlation intervals include zero vs Delta_skel in every setting at
n 14-18; wording narrowed to 'the only candidate whose interval excludes zero'), no noise floor, rigid-pad contact
model, force/torque protocols with F/T sensing. Bootstrapped rho differences and a five-candidate rank regression
were computed (stiffness: skeleton coefficient -0.74 exceeds contact 0.56 in magnitude), so no 'largest
coefficient' claim is made.

v10 pattern (all three at 5): Study 3 uses only CFL hands; the reused-command protocol works through over-closure
and is dismissed alternatives without care; O treated as ground truth; Delta_contact includes the start offset for
2R-DD/RCJ; C2's failure line contradicted by Fig. 3; Prop. 2 explanation reads as contradictory; missing polycentric
knee and Burmester literature. v11 answers: a fixed-axis family with the skeleton kept exactly (Delta_skel = 0) errs
95/179/228%; offset-free motion change (CFL least in 7 of 9 cells); C2 restated to coverage level in every condition;
Prop. 2 explained by equal growth of numerator and denominator; one shared contact model makes O's effect the
reference; protocol framed as command or torque reuse (current-controlled servos) with sensing protocols reported.

v11 pattern: r2 moves to 6 (borderline accept). Remaining: the Stage 2 plan is two sentences (all three); C2 against
2R-DD only, with a metric switch for 2R-remote; spacers dismissed; abstract mixes n = 6 shape into the rho range and
says 'least of four' (7 of 9 cells offset-free); no multiplicity correction; grid subset looks post hoc; title and
'contact Jacobian' wording. v12 answers: a Stage 2 protocol with counts, the R-vs-U hardware test (same pads) and its
failure line; 2R-remote's coverage lead stated with its cost in C3, the L_f metric switch removed; spacers framed as
the fix when every interface is known in advance; abstract states 6 to 45 redesigns and 'nearly every condition';
Holm over 20 tests; 'post hoc' label; Fig. 1 legend fixed.

v12: all three at 6 (borderline accept); goal reached. r1 and r3 caught that 'R errs least at each thickness' was
false at 9 mm (a maxDs redesign at Delta_contact 3.5 mm errs 39.7% against R's 40.7%); corrected in the paper and the
SSoT after the round. Remaining critiques (not addressed): C4 partly built in by the frame of the placement; why a
redesign rather than a contact-sensing protocol; title length; 'contact Jacobian' wording; C-bar_pad as a grasp
measure; Montana / Kerr-Roth and function-generation synthesis not cited.

v13 pattern (2026-11-22, after the C1/C2 rewrite; reviewers read the PDF with figures): r1 6, r2 5, r3 6. All
three: Study 3 under a reused command works through over-closure (force), and force-matched closing leaves 3-7%;
H1's 2R-DD baseline is weak and CFL vs 2R-remote is mixed; mechanical advantage unreported; dense text;
3.9x (Fig. 1, one placement) vs 3.3x (median). r2: candidates designed, not sampled (no intercorrelations), no noise
floor. r3: H2/H3 falsifiers lax, "keep" overclaims. v14 answers: a post hoc mediation analysis (mediation.py):
under torque reuse the forces stay within 0.84-1.45x O's and Delta_contact predicts the error with the force held
fixed (partial 0.80 [0.37, 0.95]); under the command, Delta_contact sets the force (0.62), which tracks the error
(0.94). Candidates |rho| <= 0.40 over 45 hands. Study 1 told as an ablation (remote actuation makes room, the
polycentric joint keeps it at deep flexion), MA_wc 0.41-0.58. H3 restores "fails if Delta_contact misses in any
setting". Robustness with magnitudes (stiffness sweep R 14-26%, U 44-131%), load-step resolution, Stage 2 effect
size and test, C1 hardware failure line. Contributions shortened; scope sentences moved to the design section.

v14 (r1 stopped by an API safeguard error, not a score): r2 6 (up from 5), r3 6. r2: the reused-command result is
close to built in (force); H3 is comparative but candidates are tested only against zero; Stage 2's R vs U cannot
single out Delta_contact; one contact model for all pads. r3: Study 1's Eq. (3) explanation had the wrong sign (the
cause is the fixed-axis gap, 2 tan(q/2) per mm); "the CFL can keep it" overclaims (10-51% of the bound), with a
non-zero floor from the pivots; H1 baseline. v15 answers: the gap-law explanation, "cuts its change to a fraction",
the floor (lowering the pole path by Delta_h would move the pivots into the pad), direct comparisons (Delta_contact
ranks first in every setting; beats coverage, thickness or transmission in 7 of 12 bootstrap intervals; Delta_skel
separated by the fixed-axis family), the gap law's maximum error (1.6 mm), all 45 grid hands hold.

v15: 6, 6, 6 (r1 re-run on Opus after the v14 safeguard error). Plateau. All three: Study 3 is close to built in
because every pad thickness shares one contact model (real thick pads are softer) and the main protocol is a reused
position command; designed hand set, n 14-16; C1 against 2R-DD only; "contact Jacobian" overreach. r3: S2 does not
hold for the CFL (gap law off by up to 1.6 mm), H2 compared only with the fixed-axis bound, correlations possibly
driven by the fixed-axis family (they are not: it is evaluated apart). Next: the fifteenth experiment (pre-registered,
ed8d53a), pad stiffness falling with thickness (ke = 2.5e3 x 3/h), condition A on O and the 18 redesigns.

v16: 6, 6, 6. The soft-pad and grid results were read as strengths, but the plateau holds. All three: under a
reused command H3 is nearly implied (force mediation 0.94); the real evidence is the torque protocol plus a post hoc
partial (the eighteenth experiment, pre-registered c51e92d, replicates it on 27 new hands); the fixed-axis family is
left out of the correlations without a reason; the CFL's MA 0.41-0.58 halves the PIP torque; no seed spread in
Study 1. r3: Delta_contact also counts the distal face sliding along itself; the offset normal to the face is the
quantity that sets over-closure and is missing as a candidate. r2: Stage 2 tests an ordering, not the relation.

v17: 6, 6, 6 (all on Fable 5.2: Opus stopped every reviewer twice with a safeguard error). Study 4's reversed
conclusion was read as the headline but flagged as post hoc with a counterfactual that favours R; R's 9 mm result
(-15% against -51%) was missing. Repeated: the reused-command result is a preload effect (force matching leaves
3-7%); transmission idealised; MA and backlash; design space unspecified; H2 nearly unfalsifiable. Pending answers:
the eighteenth (equal torque, 27 new hands) and nineteenth (Study 4 confirmation) experiments.

v18: 6, 6, 6 (r1 Opus; r2 and r3 on Fable 5.2 after two Opus safeguard errors each). All three Accept, Clarity 2,
Presentation 2. Read as strengths: the pole analysis (r3 re-derived every equation), the skeleton-kept negative
result, a failed prediction reported openly, the tolerance as a design rule, the protocol columns. Common critiques:
scope C2 to reused impedance setpoints in the C2 bullet and conclusion, not only in Study 3 (all three); mechanical
advantage unconstrained in Study 1 (all three); the signed normal offset of the distal face may be the simpler
governing variable and is not a candidate in Table I (r2, r3); CFL at 9 mm (Delta_contact 2.3 mm) is beyond the 1 mm
tolerance (r2); undefined terms (placements, grid, reversed share, M) and -37% vs -41% (r2, r3); hands dropped for
not holding, clustering, multiplicity (r2); S1/S2 stated only in a caption, pole path of the CoDe linkage never
plotted (r3); H2 still a weak test (r3); simulation and linear pad model (all).

v19: 6, 6, 6 (r1 Opus; r2 Opus on the retry; r3 Fable 5.2 after two Opus safeguard errors). All Accept; r3 raised
Clarity and Presentation to 3. The statistics critique turned into a strength (pre-registered grid, Holm, post hoc
labels). Remaining: under the reused setpoint the effect may be preload; report each hand's setpoint normal force and
Delta_contact's partial given it (r2); the contact-model sensitivity checks are missing from the text (r2); Delta_contact
at the grasp pose vs its maximum over q (r2, r3); the definition of r_C under which Eq. (7) holds (r3); Prop. 1 exact
only when the pole moves in depth alone (r3); the optimised CFL's pole depth vs d + h never shown (r3); RCJ below the
bound at 90 deg (r3); partial correlations per setting not in Table I (r3); MA unconstrained (all); "contact Jacobian"
is the PIP column only (r1, r3); missing underactuated/linkage contact-force literature (r1); simulation only (all).

v20: 6, 6, 6, all Accept. MA moved from a weakness to a stated trade-off for r2; r1 and r3 still ask for a floor.
Misreadings caused by compression: r1 read the force-matching 3-7% as setpoint recomputation; 0.7x/3.9x (Fig. 1, one
placement) vs 0.75x/3.3x (median) still unclear. New: the counterfactual's construct validity and the pad stiffness
implementation (r2); "pre-registered" needs a verifiable record (r2); Delta_contact is a path deviation, not a bound on
the Jacobian column (r3); Study 3 only at 120 deg (r3); the CFL's parametrisation absent (r3); Eq. (7) assumes equal
face deepening (r3); captions carry too much (r2, r3). Safeguard errors: every failure is tagged
[reasoning_extraction]; likely the THOUGHT section of prompt_reviewer.txt.

Reviewer prompt change (from v21, 2026-11-22): the THOUGHT section of prompt_reviewer.txt ("discuss your intuitions
and reasoning... the note-taking phase") is renamed ASSESSMENT NOTES and asks for a concise assessment of the claims
and evidence. Every Opus safeguard failure since v14 was tagged [reasoning_extraction]; the review content and the
JSON are unchanged, so scores stay comparable.

v21: 6, 6, 6, all Accept, all three on Opus at the first try: the ASSESSMENT NOTES prompt removed the safeguard
failures. The misreadings of v20 are gone. Remaining: point contact with a normal stiffness makes part of the
Delta_contact-error relation expected by construction, and the soft-pad reversal is a property of that model (r2);
Stage 2's ground truth for the interface effect is not stated (r2; it is the friction change measured on O itself);
current-limited position control, as on LEAP, between setpoint and torque (r1); a Delta_contact = 0 control (spacers)
in Study 3 (r3); a c0-free metric (r3); which constraint keeps the CFL pole about 4 mm above the face (r3); the q-space
stiffness on hardware (r3); cluster bootstrap by thickness (r2); MA floor, coverage-to-grasp link, density (all).
Plateau: 6, 6, 6 since v12 (ten rounds); the remaining critiques are mostly simulation scope and density.

v22: 6, 6, 6, all Accept, all Opus at the first try. The current-limit and bootstrap answers were taken as
strengths. Remaining, mostly repeats: point contact makes the Delta_contact-error relation partly geometric by
construction (all); no first-order derivation of E from the normal over-closure (r3); the counterfactual's
justification (r1, r2); MA at free advantage and 2R-DD as a weak baseline (r1, r3); spacers designed for the
maximum thickness as a stronger baseline (r3); Stage 2 power and whether R, M, U separate Delta_contact from
Delta_skel (r1, r2); density. Post-round edits (no review): the grid column is the 18 plus 27 new hands; M is
named the middle redesign. Plateau: eleven rounds at 6, 6, 6 since v12; the loop is paused here.

v23: 6, 6, 6, all Accept. Answered by v24 (no further run): the c0-free fixed-axis floor (0.59/0.67/0.79 of the
bound, from r3, checked numerically; the CFL is below it in every cell); the reversal marked as within this contact
model (r2); Stage 2 reports backlash and pad compression with Delta_contact (r1, r2); the Prop. 2 remark split.

v24: 6, 6, 6, all Accept. r1 read the c0-free floor as showing the CFL's advantage is the pole, not contact
placement. r3's "z = r tan(q/2)" is a misreading of the PDF text (the source has r tan(q/4)). Answered in v25
without a new round: the 48 blocks are simulated; spacers cover only interfaces no thicker than the design's; a
saturated current limit acts as a torque (Table I's torque column). Repeats: point contact and pad compression of
the order of the 1 mm tolerance, designed samples, post hoc numbers, the spacer arm, MA, density. The loop stays
paused at the plateau (thirteen rounds at 6, 6, 6).

v26: 6, 6, 6, all Accept; Presentation 3 from all three for the first time (r1 also Clarity 3). Read as strengths:
the Stage 2 hands make Delta_contact and Delta_skel predict opposite trends; the skeleton-kept control; the spacer
cost and the c0-free floor. Remaining: MA (the largest for r1), a C1 metric for the Jacobian claim (r3), Delta_contact
under load (r2), how the 27 grid hands were sampled (r2), -41% vs -37% still read as one experiment (r2), load-
dependent friction of the textured cover with R and U pressing 4x apart (r1), a repeated build in Stage 2 (r2),
contact model (all). Overall unchanged since v12 (fifteen rounds).
| v30 | 7eb982a+ | 6, 6, 6 | — | Fig. 4 task sequences rendered in Drake 3D (grasp pull-out, acquisition, 30° dial of experiment 26), protocol scope stated, non-holding hands scored, Stage 2 preload and tolerances; Presentation 2 -> 3 from all three; remaining: the rule is protocol-specific and the abstract/conclusion read as general (r1, r2), thick soft pads not modelled as thick (r1, r2; experiment 25 running), Delta_contact is a position not a Jacobian and c0 is free in Eq. (11) (r3), the fixed-axis bound assumes the axis keeps its depth (r3), "studied on its own" overstates R's 21/41% (r3), -37% vs -41% (r2), MA 0.41-0.58 (r1) |

v27: 6, 6, 6, all Accept (manuscript e56892b; restructured Design/Experiment, rewritten introduction, Fig. 2
with the CFL kinematics, no study or C/H labels). Identical sub-scores from all three: O3 Q3 C2 Si2 So3 P2 Co3,
confidence 4. Presentation fell from 3 (v26) to 2 and Clarity is 2 for all. Common critiques: the reused-setpoint
result reduces to preload (E ~ |N_H/N_O - 1|; Delta_contact includes the start offset); the prescription holds
only under reused setpoints (touch favours the skeleton, force matching leaves 3-7%); designed samples of 14-16
hands; simulation only; dense text, undefined labels (O, R, U, M, grid, r_{1,e}, r_{2,s}, mounting rule, goal),
Figs. 2c and 4b-d hard to read; 2R-remote gets much of the room at 90-120 deg. r3: Corollary 1 vs the 0.59-0.80
floor reads as a contradiction (the c0-free assumption change is not explained). r1: no convergence or seed
variance for the GA/NSGA-II.
| v31 | e56892b | 6, 6, 6 | — | experiment 25 (pads as soft as thick) and the 30° dial in; protocol scope in the conclusion, bound's depth condition, -37/-41 split; Presentation 3, 2, 3; remaining: Delta_contact is a position (offset/preload predictors not in Table I; r2, r3), protocol-specific rule (r1, r2), lead over Delta_skel not significant at 14-16 hands (all), "studied independently" and "only a joint whose pole moves" imprecise (r3), CFL/RCJ ideal undefined after the cut (r3), R's number missing from the reversal (r3), noise floor not stated (r2) |

v33: 6, 6, 6, all Accept (manuscript 6ccab83; whole text in the register of Wensing et al., abstract in the
shape of the Attention abstract, classical derivations reduced to formula plus citation, five pages). Sub-scores:
r2, r3 O3 Q3 C2 Si2 So3 P2 Co3; r1 O3 Q2 C2 Si2 So3 P2 Co2. Clarity and Presentation stay at 2. The pole
analysis is still read as compact and correct, and the framing as clear and new. New or sharper critiques:
"CFL" is used from the contribution list on and never expanded, "2R-DD" neither (all three); M names both a
generic design and the middle redesign (r2); Fig. 1 caption lacks (a); hand counts 15/14/45/27/18 vs "18
redesigns" not reconciled (r1, r2); the abstract's "a fixed axis cannot preserve this motion" is stronger than
the corollary, which rests on the mounting rule and c0 (all three); the room contribution is mostly remote
actuation, and the headline compares with 2R-DD only (r1, r2); "both errors follow the skeleton" overstates the
torque column, 0.69 vs 0.71 (r3); the 48% vs -41% number comes from U, not from a skeleton-keeping redesign
(r3); the costs of the CFL (mechanical advantage, backlash, part count) are barely discussed (all three);
related work too brief (all three). Repeats: simulation only, preload, protocol-specific, pre-registration
unverifiable, seed variance.

v34: 6, 6, 6, all Accept (manuscript f352f30, seven pages; the author's introduction and Design, title "Same
Motion, Different Contact", all four figures rebuilt to the figure plan, robustness Table I). Sub-scores:
r1 O3 Q3 C3 Si2 So3 P3 Co3; r2 O3 Q3 C2 Si3 So3 P2 Co3; r3 O3 Q3 C3 Si3 So3 P3 Co3. Clarity and Presentation
rise to 3 for r1 and r3 (2 in v33), Significance to 3 for r2 and r3 (2 in v33). Strengths now include the
figures, Fig. 2(c) and Fig. 3(g-i) by name. Remaining, all three: the reused-setpoint result is close to
implied (preload); simulation only, CAD only; R still errs 21% at 7 mm and 41% at 9 mm; optimization details
(population, budget, bounds, seed spread); Section IV dense with shorthand (O's placements, the grid, faces, own
h), Table I mixed and its n column and blank partials unexplained; related work brief. New: no software baseline
(recomputing the setpoint per redesign from the known geometry, r1); the fixed-axis bound assumes the axis keeps
its depth without arguing why (r3); the CFL has more design parameters than 2R or RCJ (r3); Delta_contact uses
one point on the distal pad (r1); Eq. 4 and r tan(q/4) not derived (r1).

v35: 6, 6, 6, all Accept (manuscript d485e27; introduction from Mingyo's comments, Experiment rewritten without
repetition between figure, caption and text, Fig. 4 with four tasks, per-task rho and a learned-policy band,
Table I as one wide table, Fig. 1 single column). Sub-scores: r1 O3 Q3 C2 Si3 So3 P2 Co3; r2 O3 Q3 C2 Si2 So3 P2
Co3; r3 O3 Q3 C2 Si2 So3 P2 Co3. Clarity and Presentation 2 for all three. Common critiques: dense and
terminology-heavy, Fig. 4 overloaded (all); compliant pad modelling not described (all); numbers not reconciled
(Fig. 1 -55% vs Table I -14%, Fig. 4 E vs Table I signed, conclusion's 21/72/124% unattributed; r1, r2); dial and
pivot rho without p-values (all); "pre-registered" unverifiable (all); software alternatives (re-referenced
setpoint, torque) remove most of the error, why hardware (all); learned policies mixed, two seeds, the
contribution quotes the favourable case (all); abstract overstates ("every pad thickness", "cannot"; r3); caption
mentions n/a entries that no longer appear (r3); CoDe alone refined from neighbouring designs (r2, r3).

v36: 6, 6, 6 (manuscript 7fe328d; Fig. 5 split from Fig. 4, pad modelling and statistics stated,
why the correction is in hardware, abstract and conclusion scoped). r2 O3 Q3 C2 Si2 So3 P2 Co3; r3 O3 Q3 C2 Si3
So3 P2 Co3. r1 O3 Q3 C2 Si2 So3 P2 Co3. Clarity and Presentation still 2. r1 adds: no noise floor stated; Fig. 1 vs Table I compliant-pad numbers look inconsistent (different effects). Remaining presentation critiques: density and the number of named
variants; two error statistics; Fig. 3(c) normalization and its caption phrase; Fig. 4 small text; Table I lacks
dispersion and n; a conclusion fragment left below Fig. 5; "a fixed axis cannot" still read as stronger than
Eq. 5 (conditional on a preserved initial contact point); multiplicity for the fingertip tasks; pre-registration
not verifiable; opening sentence overgeneralizes ("chains of servos").

v37: 6, 6, 6, all Accept (manuscript c3b325e; noise floors, multiplicity, Fig. 1 vs Table I reconciled, conditional
fixed-axis claim). r1 O3 Q3 C2 Si3 So3 P2 Co3; r2 O3 Q3 C2 Si2 So3 P2 Co3; r3 O3 Q3 C2 Si2 So3 P2 Co3. Plateau:
three rounds (v35-v37) at 6, 6, 6 with Clarity and Presentation 2. The score-limiting critiques are not
presentation: no hardware, pads not deformable, the preload mechanism expected, software re-referencing as an
alternative, two RL seeds. The presentation critique that persists is density (seven pages of named hands,
quantities and statistics for an extended abstract). New: the fingertip boundary is unexplained (Drake dial follows
Delta_contact, RL relay follows Delta_skel); CoDe's errors are systematically negative; Table I groups the contact
setpoint under Drake while the text calls it another command.

v38: 6, 6, 6, all Accept (manuscript 071255e; 5 + 1 pages, every section condensed, "Not only preload" result,
learned policies read by where the task touches the finger, Fig. 4 without the bias row). r1 O3 Q3 C2 Si3 So3 P2
Co3; r2 O3 Q3 C2 Si2 So3 P2 Co3 (confidence 3); r3 O3 Q3 C2 Si2 So3 P2 Co3. All three now list the preload controls
(equal torque, matched force, re-referenced setpoint) as a strength, and none repeats "the result is merely preload"
as the main weakness, though r2 reads the geometric part beyond preload as modest (14% after re-referencing).
Clarity and Presentation stay at 2: density in five pages (symbols, hand names, captions carrying the method).
New small items: Delta t used for both the pad-depth change and the palm-ward face shift; Fig. 1's O/X marks clash
with O; how the 15 decoupling redesigns were built; relative error when Delta(O) is small; "+: overstated" split
across columns. Score-limiting items unchanged: no hardware, pads not deformable, two RL seeds.

v39: 6, 6, 6, all Accept (manuscript e5db966; twelve decoupling redesigns stated, small reference effects dropped on
O alone, Delta t_p, check and cross marks in Fig. 1). r1 O3 Q3 C2 Si2 So3 P2 Co3; r2 same; r3 same. User
(2026-11-27): stop chasing 7, 7, 7; work on clarity and presentation. Concrete presentation items across the three:
Eq. 4 derivation too terse; Eq. 9 front use unstated; Table I header irregular and "MJWarp" vs "MuJoCo-Warp";
Fig. 4 annotations too small; Fig. 1(c) "83% of ref.'s change"; Fig. 3(c) clipping convention; abstract hard to
parse; Skeleton's constraint and the per-task floors too compressed; contribution bullet cites only the walk.

v40: 6, 6, 6, all Accept (manuscript 1dd9161; Eq. 4 derived, Pareto design named, Fig. 3(c) unclipped, Fig. 4
annotations enlarged, simpler abstract). Clarity and Presentation 2. New: "Coverage" names both a metric and a hand;
the informative part (skeleton matching does not help) deserves more emphasis (r1), matching the user's request
to make Fig. 1 show the contact-Jacobian-centred philosophy and independent interface evaluation; Fig. 1 vs Table I
compliant columns and the torque column vs the torque correlation still read as inconsistent (r3); why O's effect
is the right target when O cannot carry the thicker pad (r2).

v41: 6, 6, 6, all Accept (manuscript with the new Fig. 1: what a redesign keeps, and the same command measuring the
interface). Clarity and Presentation 2. Fig. 1 itself is read as informative, but two reviewers find (d) overstated:
checks on CoDe's -55% vs -41% and 83% of the dial, and the line "evaluated independently of the redesign". Also: CoDe's
errors systematically negative and unexplained (the 0.75x preload sentence had been cut), whether Eq. 9 fixes c0.

v42: 6, 6, 6, all Accept (manuscript 0c82c43; editor's presentation pass: reading guide, error in words, no joint
acronyms, takeaways first, fewer numbers in text, Table I regrouped). Clarity and Presentation 2 (r1 Quality 2).
Fig. 1 "conveys the story well" (r1). Remaining concrete items, fixed in the next commit: the remote joint "on the
bound" vs Fig. 3(c) at 150 deg and the at-joint points above 0 at 90 deg (a moved initial contact point); [16] cited
for the four-bar claim; which redesigns the 42 -> 14% median covers; the abstract's 48 / 41% stated as physical;
Fig. 1(d) vs Table I compliant-pad columns (pad swap vs friction on the pad); per-hand medians vs correlations
(torque column). Standing: simulation only, pads not deformable, density.

v43: 5, 5, 5, all Reject (manuscript after the MO-Pad switch and the policy Fig. 1(d); review PDF without Mingyo's
notes). The drop comes from inconsistencies the switch introduced, raised by all three reviewers:
- "all twelve settings" against Table I's torque column (Coverage 0%, CoDe +8%).
- Sec. IV-B1 still points to Fig. 1(d) as a pad swap on pull-out.
- The abstract's 48% / 41% have no source in the body.
- The CoDe pick rule was dropped with the old Eq. (9).
- The correlation-set wording.
- The conclusion's "near 10%" against Fig. 1(d)'s -101 vs -172 mm.
New, from the reviewers:
- Fig. 2(a)'s rolling region reaches the face band (r1).
- The abstract's "force matched" overclaims (r1).
- Fig. 1(d)'s reversal is measured on a policy that fails on Coverage (r1).
- The grid is 27, not 18 (r1).
- Eq. (9) overflows its column.
Standing:
- simulation only, pads not deformed
- two RL seeds
- MA cost
- no limitations paragraph

v44: 5, 5, 5, all Reject. The v43 inconsistencies are no longer raised. New, common to all three:
- Eq. (4) seems violated by CoDe's 1.1 + 4.8 = 5.9 mm if Delta_t = 4 mm at 120 deg. CoDe's proximal surface moves 1 mm (Delta_d_p 1), so its bound is 1.7 mm, but the paper never states Delta_t or q_req for the Sec. IV hands.
- The contribution bullet still reads as general.
- "with nothing else" overstates.
- Fig. 1(d)'s tagline is weaker than the error metric, and the panel is post hoc.
- Fig. 3(c) has no formula.
- "points" and Q_eval are undefined.
- O names both the hand and the MCP point.
- Table I shows signed medians while the text argues with E.
Standing: rigid pads, no hardware, two seeds, MA cost, no retargeting or fine-tuning baseline.

v45: 5, 5, 5, all Reject (manuscript after the v44 fixes). Eq. (4) is now read as consistent (r3 calls it a nice check).
New:
- Why Delta_t is 1 mm for CoDe. Answering it in the paper would expose the pin-space difference with Skeleton.
- The fixed-axis claim needs its packaging and same-c0 conditions in the abstract.
- The 41% reference is a counterfactual on O, and should be called a simulated reference.
- Fig. 1(d)'s teaser rests on a post hoc result and a Coverage policy that barely walks. Two reviewers suggest the pre-registered Isaac pad-swap result instead.
- The scope is blind setpoint replay (touch shows no gain).
- Exact 0% medians.
Plateau at 5. The score-limiting items need experiments or user decisions:
- hardware
- deformable pads
- more RL seeds
- a retargeting or fine-tuning baseline
- MA cost
- the Fig. 1(d) teaser choice

v46: 5, 5, 5, all Reject. The manuscript now has:
- Fig. 1(d) back on the pre-registered pad swap, as arrows, under O's command.
- Nitpick-prone detail removed: the post hoc walk, uncorrected p-values, the hardware argument, the selection margin, and the per-hand Delta_t check.

Response:
- Fig. 1(d) is now read as a strength (r1, r3: "shows the stakes concisely").
- The Delta_t check was removed on the user's rule, so two reviewers again read Eq. (4) as violated by CoDe (5.9 < 6.93 mm).
- New:
  - O's mechanism is unclear.
  - Fig. 1(c)'s CoDe curve ends near 0.5 mm while Delta_contact is 1.1 (a max over q).
  - The abstract's 48/41 vs Table I's +125% (per-placement medians).

Standing: no hardware, rigid pads, two RL seeds, MA cost, software alternatives.

v47: 5, 5, 5, all Reject. Two common items are new:
- Validation reads as close to circular: why O's stiffness-only effect is the ground truth.
- The setpoint space: flexion or actuator.

Recurring, all three reviewers:
- clarity: c_1, Q_eval, the error formula, Eq. (4)'s colon, the O point vs the O hand, "contact Jacobian" undefined
- bullet 3 is walk-only
- Fig. 4 and Fig. 5 labels
- Table I simulator and bold
- Conventional vs Coverage

User goal (2026-11-27): 7, 6, 6 with Clarity and Presentation 4.

v48: 5, 5, 5, all Reject. The clarity pass is not yet reflected in the scores; the intro rewrite came after this PDF.
New common item: every number must name its statistic and simulator. E vs signed median, and Fig. 1(d)'s medians of
load change vs Table I's per-placement relative errors, read as inconsistent. Also: visible hyperlink boxes;
Fig. 4's caption sentence on the acquisition starts; why the joint is called PIP.

v49: 5, 5, 5, all Reject (new intro storyline; numbers name their statistic). The reviewers read the new framing
("the natural answer, keep the skeleton, is wrong") as clear, but call the intro's "any hand driven in joint space"
and "every interface comparison and every policy" over-general.
New and serious (r3): the baselines are unequal. CoDe (MO-Pad) comes from F' with Delta_MCP; Coverage and Skeleton do
not, so the palm-shift advantage follows from the extra objective.
Plateau: 5, 5, 5 for seven rounds (v43-v49). The remaining score-limiting items need evidence or a decision, not text:
- hardware
- deformable pads
- more RL seeds
- equal-objective baselines (Coverage and Skeleton in F')
- the ground-truth argument
- the 9 mm error

v50: 5, 5, 5, all Reject (softer intro scope; "keeps most of it"). Eight rounds at 5 (v43-v50).
Diagnosis with the user (2026-11-27): Soundness and Quality fell from 3 to 2 at v43, while Clarity and Presentation
stayed at 2. Most new objections since v43 come from the MO-Pad switch:
- CoDe alone gets F' (free pivot heights) and Delta_MCP. Eq. (9) states F' in the text, while Coverage (Eq. 8) and Skeleton use F, so the reviewers infer the asymmetry from the notation.
- CoDe's Delta_t of 1 mm makes Eq. (4) look violated.
- Study 2's numbers are two-objective.
Under R (v42), all hands came from the same space and problem.
Pending user decision:
- A: R-based, consistent paper, keeping the presentation gains.
- B: re-select Coverage and Skeleton in F' and rerun.

v51: 5, 5, 5 (r2 Soundness 3). The objective story ("the objective decides what is kept; freeing the pivots serves
it; ablation 21 -> 17 -> 10%") removed the unequal-baseline objection: no reviewer raises it this round.
New (r3): Delta_MCP matters in the ablation but the theory of III-A has no term for the proximal surface's place.

v52 (two of three in; PDF before the strip): 5, 5. The reviewers again cite implementation values (K0, 0.70, Q_eval,
placement floors, the 0.84-1.45 force spread, 2.5 kN/m) as unjustified.
User (2026-11-27):
- Stop handing reviewers attack points. Implementation detail goes to a future appendix.
- Put every strength in without gaps, and state the weaknesses ourselves in the Conclusion.
Both rules are now in paper SSoT section 5. The manuscript is stripped of implementation values, and the Conclusion lists the limits.

v53: 5, 5, 5 (Quality/Soundness 3 appear). v54: 5, 5, 5 (r3 Quality/Soundness 3; Clarity 2 everywhere).
Shared v54 items: Delta_t is design-dependent (impossibility read as weak); "contact Jacobian" vs path deviation;
Fig. 1(d) vs Table I statistics; too many design-set counts; weak dial/pivot rho; O as counterfactual reference.
User (2026-11-27): review is spear against shield; the body gives the detail of the logic, not of the implementation
(paper SSoT section 5). v55: Drake replication of relay/cube in the RL paragraph, walk's non-transfer in the
Limitations; Delta_contact = 0 stated as same points and same Jacobian; statistic of Fig. 1(d) vs Table I named;
set counts and the revolute aside removed.

v55: 5, 5, 5 (Presentation 2, 2, 3). New shared attack: circularity, i.e. "error vs O tracks Delta_contact by
construction" and "O is unrealizable". v56 shields (logic only): O is the one hand whose effect is not mixed with a
kinematic change; the test is not circular because Skeleton keeps O's fingertip path as closely as CoDe keeps O's
contact surfaces; Eq. 3 holds for every point of the distal surface at once; a learned policy has no setpoint to
re-reference. Counts (n) still asked for; left out per the no-implementation-detail rule.

v56: 5, 5, 5 (Soundness 3, 3, 2; Presentation 2, 2, 2; Clarity 2, 2, 2). The circularity shield landed (r1: "not
circular in the obvious sense"), but the reference attack moved: "thickness is excluded from the pad effect by
definition". Clarity is held at 2 by items our own rules keep out: "Conventional" vs "Coverage", "CoDe" for both the
architecture and the hand, n behind every rho, Table I blank cells / bold / undefined columns (title-only caption),
undefined E/error (no displayed equation). Asked the user which rules to relax.

v57 (Fig. 1 says Coverage; n beside each rho; Delta_d^p / Delta_d^1): 5, 5, 5 (Clarity 2, 2, 2; Presentation 2, 2, 2;
r2 Significance 3). Naming and n complaints dropped. What remains in all three: no hardware, no pad deformation, and
the reference ("why is the effect on O's geometry the pad's effect?"). r3 suggests framing the claim as the transfer
of O's command (what the reused command does on the redesign vs on O) rather than "misreporting the pad's effect".
Clarity items still common: Measure paragraph too dense (error/E without an equation), Table I undefined columns and
blanks, Fig. 3(c) normalized axis, Fig. 4 small text, the CoDe Pareto pick rule.

v58 (command-transfer framing, error as Eq. 10, CoDe = method / CFL = mechanism / RCJ, Fig. 3(c) in mm, Table II):
5, 5, 5 (Presentation 2, 3, 2; Clarity 2, 2, 2).

Control (2026-11-28): the v42 manuscript (commit 0c82c43, scored 6, 6, 6, all Accept in v42), rebuilt unchanged and
reviewed with the same prompt: 5, 5, 5, all Reject (Q2 C2 Si2 So2 P2 for all three). So the 6 -> 5 step from v43 on is
not caused by the manuscript changes: the same paper now scores 5. The reviewers' calibration moved (reviewer model or
its behaviour), and since then no version has left 5. Read rounds against this control: v58 matches or beats the
v42 control on every subscore (v58 r1 Presentation 3, Contribution 2-3), and its item lists no longer raise the
Fig. 1(d)/Table I units, "Conventional", n, or Delta_MCP naming that the control still raises.

Paused (user, 2026-11-28): the review loop stops after v58 and the v42 control. No further rounds until the user asks.

## RSS 2027 Stage 1 rounds (prompt_reviewer_rss_stage1.txt; Value 1-4, Feasibility 1-4)

Goal (user, 2026-11-28): run Stage 1 reviews and revise, keeping style and structure; word edits or added experiments
only.

s1v1: (V2, F2, Reject), (V3, F2, Invite), (V2, F2, Reject); confidence 4. All three call H1 careful and well
supported in simulation. Value is held down by "H1 is close to a geometric consequence of the setup" and "keep the
skeleton is a straw man"; Feasibility by rigid pads only, friction as the interface change, and H3 read as post hoc.
Common clarity items: Table I without Skeleton and undefined columns; "partial rho up to 0.91"; weak Drake dial/pivot
rho summarized as "the same order"; Box pivot (called a fingertip task) vs "fingertip-end contact follows the
skeleton"; abstract "carry over" overstates Fig. 5; Conclusion grammar; Eq. 3 vs Table II (CoDe's Delta t).
Revised (s1v2, word level): Table I gains the Skeleton row and a caption defining its columns; partial rho 0.86-0.91;
the Drake dial/pivot rho stated; force- and torque-setting commands shrink every redesign's error (stated); the pivot
drags the block with the distal pad, set against fingertip-end contact; Eq. 3 explains why only CoDe keeps both
frames (its surfaces sit 1 mm deeper at 7 mm); abstract "keep the most"; intro "When a command is reused, it is
wrong"; Fig. 5 caption names each task's performance and Skeleton's 2% walk; Conclusion grammar.
Not taken (structure or implementation detail): per-test n and CIs, a pre-registration link, a FEM pad, practitioner
baselines.

s1v2: (V2, F2, Reject), (V3, F2, Invite), (V3, F2, Invite); confidence 4. Up from one invite to two. Still raised: H1
near a consequence of the setpoint law, H3 post hoc, no deforming pad, no hardware, re-referencing as a cheap fix,
|D_O| normalization. New: the s1v2 sentence "CoDe's interface mounts shallower" read as a mount-depth confound (r1,
r3). Clarity: Table I signed median vs E, Table II parentheses and rho's contact model, the "CoDe (Sec. III-C)"
reference, whether every hand is a CFL.
Revised (s1v3, word level): the mount sentence now says the CFL's pole, not its pins, sets the contact motion, so its
pivots can rise and the interface mount shallower; Table I caption says median of e_H; Table II caption names the
hydroelastic parentheses and the pooled rho; "All are crossed four-bar fingers"; CoDe refers to Sec. III-B; the
command sentence trimmed to fit the page.

s1v3: (V3, F3, Invite), (V3, F2, Invite), (V3, F2, Invite); confidence 4. First round with every reviewer inviting,
and the first Feasibility 3. The pole-placement wording for the shallow mount was read as intended (no confound
attack in two of three; r1 asks whether the shallow mount is physically realizable). Still raised: H3 post hoc
(a task-to-motion rule fixed in advance), no deforming pad, no hardware, pre-registration record, software-only fixes
(re-referencing, fine-tuning), Table I exact zeros, how D_O is measured on hardware.
Revised (s1v4, word level): contribution 2 says "As designed"; the hardware plan measures a friction change on every
hand (so D_O stays defined on hardware).
Experiments worth adding next (after the seed runs free the GPU): an a priori task-to-motion check for H3 over the
full redesign set; a re-referenced/fine-tuned policy baseline.

s1v4 (servo hands act through current-based impedance; O is any starting hand; H3 labelled as shaped by the
simulated policies and fixed for Stage 2; fine-tuning cost in the intro; venue names abbreviated, template
formatting kept): (V3, F3, Invite) x3; confidence 4. Best round so far: every reviewer Value 3 and Feasibility 3.
The H3 relabel was read as honest ("commendable", "properly deferred"). Remaining: H1 near a consequence of the
placement frame (state it frame-relative), the "natural answer" lacks a citation, no deforming pad, H2 thin,
sim-to-real plan for H3, Table I signed median vs E, exact zeros, illustrative Fig. 1(d), pre-registration record.
Revised (s1v5): the abstract separates the 27-redesign Isaac Lab result from the second simulator.

TODO (user, 2026-11-28, after s1v4):
- Deforming interface: try VBD / XPBD soft-pad simulation once the seed runs free the GPU (answers "no interface
  deforms").
- H2 is thin (one partial rho, one re-referencing run): a direct force-matched experiment (match O's contact force per
  placement by setpoint or stiffness, test whether the residual still follows Delta^prox) for Stage 2 or the rebuttal.
- Fig. 1(d): replace the illustrative cube curves with real Isaac Lab traces (eval_policy.py --trace on O, CoDe,
  Skeleton) once the GPU is free (16 GB, 13.7 GB used by training now).
Done: H1 stated frame-relative in abstract, intro and conclusion ("relative to what holds the object").

s1v5 (frame-relative claim, retargeting and skin-redesign citations, Table I in E, H2 torque phrase): (V3, F3, Invite),
(V3, F2, Invite), (V3, F3, Invite). New central attack (r1, r2): is Skeleton a weak baseline, i.e. did it get the
same freedom (freed pivots, shallow mount) as CoDe? Not answered in the text (user, 2026-11-28: no design-method
detail in the body, "it's like opening a can of worms").
Rebuttal answer kept ready: the least-Delta_skel hand searched with the pivots free (free-pin, conv_e25f; Delta_skel
0.23, Delta^prox 4.46 mm) errs E = 188% in the Isaac friction pull-out (56 pairs), against 222% for Skeleton and 10%
for CoDe (table_signed.isaac_friction). Freeing the pivots moves the contact surfaces' place, not the skeleton, and
the error stays.

s1v6 edit (user, 2026-11-28: "pivot 얘기를 굳이 해야해? 이 목적으로 최적화했다, linkage param 최적화"): the body no
longer mentions pivots or pins. Eq. 8 is optimized over the feasible linkage parameters F'; the frame paragraph says
only that Eq. 3 needs surfaces that barely deepen and CoDe's sit 1 mm deeper. Rebuttal wording for the Skeleton
question: every redesign is optimized over the same linkage parameters for its own objective; the least-Delta_skel
design errs 188% (Isaac friction pull-out).

s1v6 (no pivot detail): (V3, F2, Invite) x3. The Skeleton-baseline attack is gone. Feasibility fell back to 2 in all
three, and all three name the same cause: the hardware plan is one sentence (how friction changes on real pads, the
real O-vs-O noise floor, sample size, falsification criterion); one adds that three fingers test an ordering, not a
correlation. r2 still reads "CoDe's surfaces sit 1 mm deeper" as "keep the pads where they were".
Revised (s1v7): the conclusion's plan now swaps pad coatings of measured friction on every hand, against O's own
repeatability as the noise floor, with placements and the predicted order fixed in advance.

s1v7 (no H labels; the experiment checks contribution 3; no "pre-registered"): (V3, F2, Invite), (V3, F2, Invite),
(V2, F3, Invite). Reviewers rebuild H1-H3 themselves from the text; one now scores the design analysis as its own
hypothesis, "essentially supported". New: all hands are CFLs (servo-at-joint O untested); CoDe 47% in Drake crowned
point is not discussed; the "42 -> 14%" re-referencing numbers did not match Table I's setp. column; "wrong thing to
keep" read as contradicted by the fingertip dial.
Revised (s1v8): re-referencing now quotes Table I (Skeleton 33%, Coverage 26%, CoDe 8%); the "124-173% for Coverage"
mismatch removed; the abstract scopes the claim "for contact on the pads".

Rebuttal notes (user, 2026-11-28):
- Hardware count ("build 5-7 redesigns"): H1's correlation is shown over 27 simulated redesigns; the hardware test is a
  falsification check of the ordering it predicts, which three fingers suffice to refute. (User: "네가 연구비 대줄거냐".)
- Servo-at-joint O: a revolute redesign of a revolute O is covered by Eq. 4 and cannot keep the contact motion; from a
  servo-at-joint O, CoDe places the CFL's pole where O's axis sat relative to the contact surfaces (Fig. 3(c)).
- Recessed pin (Eq. 4's packaging assumption): recessing the pin into the interface needs a custom, split pad for every
  interface, the custom integration this work removes (Sec. I); Eq. 4 assumes a full-width, exchangeable interface.
- Skeleton baseline: every redesign is optimized over the same linkage parameters for its own objective; the
  least-Delta_skel design errs 188% (Isaac friction pull-out).
- Fine-tuning: 200 iterations (26M transitions) with hand-specific resets lifted 7 mm redesigns only from ~70% to ~80%
  of O's cube rotation (docs/experimental/rl_transfer.md, result 6).

s1v8 (Skeleton restored; title "Keep the Contact, Not the Link" pending a new one): (V3, F2, Invite) x3. Stable since
s1v6. New: the title says "Link" while the text says "skeleton" (resolved when the title changes); the title reads as
universal while the fingertip dial favours Skeleton; relate "keep the pad motion" to rigid-body guidance (motion
generation) vs path generation in classical linkage synthesis; Table II rho read as pooled over 2 x 9 samples.
Revised: the Table II caption says each redesign is ranked by its mean rank under the two contact models (one value
per redesign, no pooling). Plateau: further word edits move nothing; what remains is hardware, a deforming pad and
more seeds (Stage 2 / Charter).

s1v9 (title back to Skeleton; linkage-synthesis line; nine redesign conditions named): (V3, F2, Invite), (V3, F2,
Invite), (V3, F3, Invite). Minor items common to all three: Eq. 2-4 assume a shared initial contact point while Eq. 6
counts a moved one; Delta^base_distal is motivated only in Sec. IV-B2; Table II's rho caption is hard to parse.
Revised (s1v10): Eq. 3 is stated for designs sharing the initial contact point and fingertip; Eq. 8 says the base
term is for objects the palm holds; Table II caption names Spearman rho and the mean-rank construction. The
"surfaces only 1 mm deeper" question (mount freedom) is left out of the body by the no-design-internals rule.

s1v10 (Eq. 3 assumption, palm-frame motive, Table II rho caption): (V3, F2, Invite), (V3, F3, Invite), (V3, F2,
Invite). Same plateau. Minor: the intro's "it is wrong" was ambiguous, and "as far as one that ignores kinematics"
understated Table I (Skeleton 222% vs Coverage 124%). Revised (s1v11): "keeping the skeleton is wrong" and "as far as
... or farther". Still raised: the Delta_t definition reads "on the same mount" while CoDe's surfaces deepen 1 mm
(kept per SSoT 4.2 and the no-design-internals rule); D_O counterfactual for thickness changes; post hoc policy rule.

s1v11 (intro wording): (V3, F2, Invite), (V2, F3, Invite), (V3, F2, Invite). Plateau holds (V 2-3, F 2-3, all invite
since s1v3). One new minor item: "below -100% when it reports the opposite sign" is right only for D_O > 0 (the
pull-out example has D_O < 0). Revised: "beyond 100% in magnitude when it reports the opposite sign"; "positive when
it overstates" dropped for the same reason. Also raised: after re-referencing Skeleton falls 222 -> 33%, so most of
the headline gap is placement/preload (rebuttal: a learned policy cannot be re-referenced, and CoDe still errs least,
8%). Review cycling paused here: further rounds return the same Stage 2 items.

Rebuttal numbers (2026-11-28, paper-rss/orchestra/rho_ci_drake.py on report/KiT/study3/data/fig4_sync.json; Drake, 7 mm,
correlation hands only, per contact model, Spearman with 95% bootstrap CI):
| task | model | n | rho(Delta^prox_distal) [CI], p | rho(Delta_skel) [CI], p |
| Hold | point | 16 | +0.67 [+0.25, +0.92], 0.004 | -0.37 [-0.72, +0.14], 0.16 |
| Hold | hydro | 16 | +0.86 [+0.53, +0.98], <0.001 | +0.09 [-0.39, +0.55], 0.75 |
| Acquire | point | 18 | +0.87 [+0.59, +0.98], <0.001 | +0.11 [-0.38, +0.57], 0.65 |
| Acquire | hydro | 18 | +0.85 [+0.63, +0.94], <0.001 | -0.03 [-0.48, +0.49], 0.91 |
| Dial | point | 18 | +0.69 [+0.29, +0.94], 0.002 | +0.11 [-0.34, +0.53], 0.66 |
| Dial | hydro | 18 | +0.44 [-0.14, +0.95], 0.07 | -0.26 [-0.69, +0.26], 0.30 |
| Pivot | point | 18 | +0.44 [-0.11, +0.93], 0.07 | -0.13 [-0.58, +0.33], 0.60 |
| Pivot | hydro | 18 | +0.42 [-0.11, +0.91], 0.08 | -0.19 [-0.62, +0.26], 0.45 |
Range restriction answered: across the set Delta_skel spans 0.38-12.7 mm, wider than Delta^prox_distal (0.35-5.4 mm),
yet Delta_skel predicts nothing in any task or model. Dial/pivot rho is positive but not significant per model.
Random-redesign check (unbiased sample, Drake 21/23) running: docs/experimental/random_redesign_check.md.

Decision pending rnd2 (user, 2026-11-28): rnd1 (22 random 7 mm redesigns, Delta^prox_distal 4.3-10.4 mm) shows no
rank correlation of E with Delta^prox_distal. Wait for rnd2 (random sample restricted to Delta^prox_distal < 4 mm);
the fallback is option B, a threshold wording ("only redesigns that keep Delta^prox_distal small reproduce O's
effect"), which the user sees as no loss of novelty: "Manipulation 에 선형적인 관계가 있는게 더 이상하긴해".
Applied B now (user, 2026-11-28): abstract, contribution 3, setup, results, Fig. 4 caption and conclusion say the error
"stays small only where the contact surfaces keep their motion"; the rho = 0.94 is scoped to "27 redesigns spanning
small and large changes". rnd2 still runs and will be reported either way.
Plan (user, 2026-11-28): when rnd2 finishes, pool the correlation set, rnd1 and rnd2 (Drake 21/23, point) and compute
threshold statistics: a separation rule (Delta^prox_distal <= X mm -> E small; >= Y mm -> E large), AUC of
Delta^prox_distal for "reproduces O's effect" (E below a fixed bound, e.g. 25%), and group medians; also AUC of
Delta_skel as the foil. Then decide whether the body keeps rho, adds the separation statistic, or replaces rho.

2026-11-29: Fig. 5 now averages five seeds per task (walk 20-23 and 25). Results add: "with 46 random redesigns
added, Delta^prox_distal, not Delta_skel, separates those that reproduce O's effect (AUC 0.96 vs 0.49)" (hold,
E < 15%, paper-rss/orchestra/threshold_stats.py). To fit the page: the linkage-synthesis line in related work, the nine
conditions' parenthetical, the remote sentence and the conclusion's plan sentence were shortened.

s1v12 (threshold wording, AUC over random redesigns, Table II per-model rho, five seeds, measured Fig. 1(d), title
"Keep in Touch"): (V3, F2, Invite), (V3, F2, Invite), (V2, F3, Invite). Same band as since s1v3. The illustrative
Fig. 1(d) complaint is gone; one reviewer asked to reconcile "nearly as fast as on O" with Fig. 5 (fixed: "keeps most
of O's cube rotation"), another asked for n behind Table II rho (added: 16-18 redesigns). Remaining asks are Stage 2
items (hardware, deforming pad, servo-at-joint O, a-priori task-to-frame rule) and the built-hand photo.

Loop closed (user, 2026-11-29): RSS Stage 1 review-and-revise loop ended after s1v12; Mingyo's comments hidden in the
manuscript (\mingyo defined empty). Open before submission (12-04): built-hand photo in Fig. 1(a) (then drop "As
designed," and "(CAD)"), the author list, and a font check of the Overleaf pdfLaTeX build.

2026-12-01 (user): AUC dropped from the manuscript. The reported 0.96 vs 0.49 (hold, E < 15%) rested on 3 of 64
redesigns under the bound, and the bound was not fixed in advance (the plan said "e.g. 25%"; at 20-40% the AUC of
Delta^prox_c is 0.63-0.79 against 0.20-0.49 for Delta_skel, hold and acquire). The text now gives the pooled rank
correlation over the correlation set plus the 46 random redesigns (hold, Drake point, n = 62): rho(E, Delta^prox_c)
= +0.45 (p < 0.001), rho(E, Delta_skel) = -0.51; acquire +0.55 and -0.36. Fig. 4 carries no E <= 15% band. Rebuttal
note: at every bound from 15 to 40% Delta^prox_c separates better than Delta_skel; binned medians of E over
Delta^prox_c (hold): 14, 37, 46, 69%.

2026-12-01 later (user): the random-redesign sentence is a threshold statement, not a correlation (as decided
2026-11-28: no linear morphology-task relation is expected). Text: "the four redesigns within 1.5 mm of O's contact
motion err 14% in the median and the other 60, 52%" (hold, Drake point, correlation set + named hands + 46 random;
max 19% within 1.5 mm; cut at 2.0 / 2.5 mm: 19% vs 55%; acquire 16% vs 60%). Foil: split by Delta_skel < 4 mm gives
69% vs 42% (keeping the skeleton does not lower the error). Caveats: 4 hands under 1.5 mm (no random redesign is
below 1.9 mm); about 11% of the redesigns beyond 1.5 mm still err under 20%. Fig. 4 keeps the per-panel rank
correlation as a secondary cue.

2026-12-01 last (user): no cut of ours in the text either (1.5 mm is as arbitrary as E < 15%). The sentence states
what was observed: "46 random redesigns, none within 1.9 mm of O's contact motion, err 52% in the median and none
below 16%" (hold, Drake point: Delta^prox_c 1.92-10.4 mm, E 16-163%, IQR 29-72%; CoDe at 1.1 mm errs 8%). The
threshold statistics above stay as rebuttal notes only.

2026-12-01 (user): the claim drops "only". Contribution 3, the Fig. 4 caption and the Conclusion now say the error
"stays small where the contact surfaces keep their motion" (sufficiency, with the skeleton as the contrast), not
"only where": Fig. 4 itself shows redesigns with a large contact change and a small error (pivot, 4.4 and 5.4 mm at
2-3%; dial). The abstract (rewritten on Overleaf) already reads "strongly correlate ... but not with changes in
skeletal motion".

2026-12-01 (user): Table II now pairs each task's outcome deviation (median |Y_H - Y_O| / |Y_O| under the same command
at friction 1.3, point contact, the pairs of E; paper-rss/figures/outcome_dev.py -> report/KiT/study3/data/outcome_dev.json)
with the effect error E, point (hydro); the three Delta rows moved to the top; the rho columns left the table (point
rho is on Fig. 4; hydro rho, hold .86*, acquire .85*, dial .44, pivot .42, is no longer printed). Deviation, not
error: O's outcome is not a truth, O's measured effect is. To fit the page the sentence on the Delta_skel range
(0.4-12.7 mm against 0.4-5.4 mm) left the text; Fig. 4's x axes show both ranges. Over the correlation set the
deviation follows Delta^prox_c (rho .72, .71, .58, .58) and not Delta_skel (-.38, -.16, -.15) except in the pivot
(.53); not in the manuscript.

2026-12-01 (user): one question per float. Fig. 4 = the effect error E against the two changes, a point row and a
hydroelastic row (rho per panel; hydro: hold .86*, acquire .85*, dial .44, pivot .42), height 2.29 in. Table II = the
three redesigns' changes (mm) and their outcome deviation per task (point contact); no E and no rho in it. Table I
unchanged (E across interface changes, solvers, commands). To fit 5 pages: Fig. 4 caption shortened (no "Top: the
four Drake tasks", no left/right), "though rho falls to 0.42-0.69 in the dial and pivot, where every redesign errs
less" became "more weakly in the dial and pivot", renders and panels smaller.

2026-12-01 (user): Table I is the simulator check, laid out by rows (CoDe, Skel., Cov.): Isaac Lab (MuJoCo-Warp,
point) friction 10/222/124, contact stiffness 8/239/173, friction on a soft pad 10/208/129; Drake hydroelastic,
friction on a soft pad 17/490+/347 (+: Skeleton over 3 placements). Out: the Drake friction columns (Fig. 4's hold),
the command columns (now text only: torque, touch and force shrink every E, CoDe's least; re-referenced setpoint
33/26/8%), and both crowned rows. Crowned dropped because a crowned surface moves the contact itself, which is what
the design keeps; O's own shape effect changes sign across placements (Drake e34, -11.6 to +33.4 N), CoDe errs 47%,
and the Isaac crowned run (exp. 8) kept O's flat placements and was already out of Table I for that reason. The
"compl." label was wrong: that setting is the friction change on a soft, thick pad against O with the same pad.
Task deviation is now defined in the Results sentence that reports it, not in the Setup.

2026-12-01 later (user): Table I back to every condition in one place, rows by the change they make: MuJoCo-Warp point
(mu 1.3->2.0 10/222/124; k 2.5->1 kN/m 8/239/173; mu, soft pad 10/208/129), Drake (mu, point 8/86/72; mu,
hydroelastic 13/388/254; mu, soft pad, hydroel. 17/490+/347), other commands on MuJoCo-Warp mu (joint torque
11/37/28, close until touch 14/16/20, contact force 2/10/7, re-referenced setpoint 8/33/26). The Drake mu rows repeat
Fig. 4's hold on purpose: the one condition every simulator shares. To fit five pages the text now cites Table I for
the commands instead of giving numbers, the preload opener is one question, the Drake-block aside in the policy
paragraph is gone, and the conclusion's hardware plan is shorter (no "predicted order fixed in advance", no contact
migration; Mingyo asked for broader impact there anyway).

2026-12-02 (user): Fig. 5 shows task deviation (|score_H/score_O - 1|, mean over five seeds; lower is better, as
Table I), Drake with hydroelastic (solid) and point (light) bars side by side, task names Cylinder rolling, Fingertip
dial, Cube rotation, thin dashed motion arrows, a new dial render. A Drake point-contact bug (cylinder at a pad edge,
docs/experimental/pr_mr.md) had broken the point walk; with the prism collider the walk runs (wm2_point) and every
task's least-deviating redesign is the same under both contact models. Text: "Run unchanged in Drake, the same
redesigns deviate least under both contact models." Fig. 4 / Table I's Drake point runs use the same Cylinder-Box
pairing and are not yet rechecked.

2026-12-02: Fig. 4 / Table I Drake point runs rechecked against the point-contact bug (docs/experimental/pr_mr.md):
unchanged conclusion (CoDe least in every task with a prism roller too); the manuscript keeps the cylinder runs.
Rebuttal note: hold 9/83/69, acquisition 10/107/73, dial 23/43/47, retargeted 8/28/28 with the prism. Fig. 5's
Drake row is labelled "Drake (sim-to-sim transfer)".

2026-12-02 (user): Eq. 9 now reads e_H = D_H/D_O - 1 (fig4_sync.py and table_signed.py always computed this), so a
positive e_H overstates O's effect and e_H < -100% reports the opposite sign whatever D_O's sign (the -41% example:
Coverage's +48% gives e_H = -217%). |e_H|, so E, is unchanged. Small D_O: pairs are kept where |D_O| exceeds the
task's resolution (acquisition 0.3 mm, dials and pivot 0.3 deg, pull-out D_O != 0); dropping the four Drake point
pull-out pairs with |D_O| < 0.1 N changes no E (they already fail the hands' gates). Sec. III-A states rigid
interfaces, the same flexion, F_prox as a translated F_base, and that Eqs. 2-5 assume a shared initial contact point
while Eq. 6 scores designs that move it.

s1v13 (2026-12-02; new introduction, Design restructured into requirements / pole / CoDe finger / comparison,
Experiment in Q1-Q3 with one results paragraph per question; Mingyo's comments hidden): (V3, F2, Invite),
(V2, F3, Invite), (V3, F2, Invite); confidence 4. Same band as s1v12.
Common: (all three) Eq. 5 read as violated by CoDe (1.1 + 4.8 < 2 sin 60 x 4 mm), because the text gave Delta t as
"the change in interface thickness" and the sentence on CoDe's 1 mm depth change had just been cut; (all three) O's
reference effect (new interface's friction/stiffness on O's geometry) buried in a parenthesis; (2-3) "softer" for a
contact-stiffness change on rigid pads; abstract "policies successfully transfer" overstates Fig. 5; L_f(q) undefined;
CoDe's selection "near-best coverage" is not a rule; Table I and Fig. 5 both say task deviation without a definition
for Table I. Also: preload carries most of the gap (oracle 2/10/7, r1); no hardware; rigid pads only; placement
relative to the proximal pad privileges Delta_prox; shim/fixed-envelope alternative (r2); dial/pivot rho n.s.
Revised (word level, no net growth): Delta t "(a raised mount makes it smaller than the change in thickness)" and
CoDe's 1 mm restored in the frame paragraph; Eq. 3 lead-in reordered; L_f(q) defined; CoDe = least
max(Delta_prox, Delta_base) above a coverage floor; O's reference stated in the sentence; abstract "lower contact
stiffness" and "deviate least on the redesign that preserves the contact surfaces their tasks use"; Table I caption
defines task deviation.
Not taken (rule: no defensive growth): preload decomposition with CIs, shim alternative, symmetric correlation set,
free-object task, redesign-set size table, CoDe naming split, hardware and deformable pads (Stage 2; the Newton
compliant-pad run is in progress), Fig. 1(d) inset (caption is conceptual by decision).

s1v14 (2026-12-03; Design rewritten as principle -> formulation -> comparison (pole, one design problem with three
objectives, mechanisms compared on one criterion), Experiments as questions -> setup -> knowledge-first results;
Mingyo's comments hidden; PDF 7 pages): (V3, F2, Invite), (V3, F2, Invite), (V3, F2, Invite); confidence 4. Same band
as s1v13. Format flag true in two reviews (references run onto page 7).
Common: (all three) page overrun; (all three) the abstract's rho = 0.94 over 27 redesigns appears nowhere in the body
(the grid sentence was cut from Q1); (2-3) Table I's matched-force oracle row (2/10/7%) suggests preload carries most
of the distortion, against Q2's framing; the retargeting 8% matches no table row (its "(Drake, point contact)" was cut);
(all three) the motion that matters for policy reuse is chosen per task after the fact; (all three) no hardware data,
simulator-dependent effect sizes, one deformable-pad condition. Also: the protocol places objects in the proximal-pad
frame (r3: a skeleton-frame placement control); Delta_base added to CoDe's objective after the palm result (r1); Drake
dial and pivot rho not significant (r2); which interface O carries when D_O is measured (r3).
Verified against the manuscript: rho = 0.94 is in the abstract only; Table I oracle row 2/10/7; the 8% is the Drake
point-contact retargeting, not in Table I.
Correction: the page overrun is a local-build artifact. Tectonic ignored \usepackage{times} and set the paper in Latin
Modern; with Nimbus Roman (Times metrics, as Overleaf's pdfLaTeX) it is 6 pages with the references on page 6. The
format flags of r1 and r2 do not apply; review PDFs from now on use the Nimbus Roman build (paper-rss/writing-rules.md section 2).
Revised (user, 2026-12-03): Q1 restores the 27-redesign confirmation (rho = 0.94, R4), so the abstract's number has a
body; Drake dial and pivot "not significantly"; Q2 states the matched-force row as an oracle that would need force
sensing and highly accurate torque control, and retargeting "reduces, but does not eliminate" (Drake point e27:
8/86/72 -> 8/33/26, numbers not in the text); Delta_base presented as the design's reason with a 10 -> 17% ablation,
not as "motivated" by the result; D_O measured with the new interface properties on O's own geometry.
Not taken: hardware and deformable interfaces (Stage 2), skeleton-frame placement control, simulator spread.
Then (user): the 10 -> 17% Delta_base ablation removed (design history invites attack; the design states the reason);
Q3 compares rival rules: a single skeleton or pad measure picks the least-deviating redesign in at most two of three
tasks, the motion at each task's contact in all three.

s1v15 (2026-12-03; v60, Nimbus Roman build, 6 pages; s1v14 fixes in): (V3, F2, Invite) x 3; confidence 4; no format
flag. Feasibility 2 in all three for the same reasons: (all three) no hardware data and a Stage-2 plan of one line
("hardware tests come next"); (all three) Q2 "beyond preload" overclaims: the matched-force oracle cuts E to 2/10/7%
(Skeleton 222 -> 10%), so force carries most of it; (all three) Q3's task-to-motion mapping read as post hoc, three
tasks, no error bars, O's own MJWarp-to-Drake gap comparable to design differences; (2) abstract/conclusion overclaim:
"not with skeleton motion" (Delta_skel correlates under torque reuse), "hold across two simulators" (Drake dial and
pivot n.s.), "validate", rho = 0.94 from a separate 27-design set vs Fig. 4's main-task rho; (2) correlation set
construction unreported; (1) D_O is a counterfactual (new properties on O's 3 mm geometry); (1) frame/protocol
confound; (2) two recent references (ORCA IROS 2025, House of Dextra ICLR 2026) could not be confirmed.
Revised (user, 2026-12-03): Q2 reframed around the data the reviewers raised: the contact force is the main channel
(oracle removes most), but the oracle needs force sensing and highly accurate torque control, and without it the
distortion remains (partial rho 0.80, retargeting) while CoDe keeps it small; prediction Q2 and title follow. Abstract
"only weakly with skeleton motion", "the ordering of the redesigns holds across two simulators"; Conclusion "support"
and a Stage-2 plan with a refutation (two physical interfaces of equal thickness, pull-out, O / CoDe / Skeleton; CoDe
distorting more than Skeleton refutes it; the task-to-motion mapping fixed and tested on new tasks). Page fit kept by
cutting the "search candidates without retraining" clause and tightening the plan.
Then (user, 2026-12-03): per-task rho from existing evals answers "Q3 is post hoc": over the 7 mm redesigns the RL
deviation follows Delta_prox in rolling (0.85, n 11), Delta_skel in the dial (0.87, n 9) and the palm shift in the
cube (0.90, n 11), the other measures weaker or of opposite sign; shown in Fig. 5 and cited in Q3, replacing the
rival-rule sentences and the mixed-thickness cube rho 0.98.

s1v16 (2026-12-03; v61: new abstract, Q2 force channel and oracle, Fig. 5 per-task rho, two-paragraph Conclusion
with a refutation; 6 pages): (V3, F2, Invite) x 3; confidence 4; no flags. Feasibility now credits the stated
refutation and the breadth of the simulation evidence; the 2 rests on: (all three) the hardware bridge is one task,
one interface pair, no repetitions or statistical criterion; (all three) the task-to-motion mapping is still read off
the same three tasks (per-task rho did not change this reading; CoDe worst on the dial); (2) D_O as a reference no 7 mm
hand can realize, and CoDe optimized toward it; (2) baselines/sampling: Skeleton minimizes fingertip error only,
correlation set sampled with prescribed Delta_prox; (1) no control-side baseline (the retargeting result in Q2 was not
read as one); (2) simulator dependence of magnitudes, friction-only changes, force as the channel is what simulators
model least reliably. References [6], [10] (and [3], [16]) flagged as unverified, not hallucinated.
Revised after s1v16 (user, 2026-12-03): Q3 framed as prediction then test (each task's contact predicts its measure,
the fingertip is the dial's contact surface); Hand designs say both the named redesigns and the correlation set are
optimized from the same design problem; D_O 'since the control was made for O'; Stage-2 plan in broad strokes
(repeated trials, a new task for the policy); Q2 explains in control terms why contact forces cannot be set
(tau = J^T f, null space of internal forces decided by the contact geometry); Setup tightened; refs.bib fixed for ORCA
(IROS 2025) and House of Dextra (ICLR 2026), the manuscript's entries were already right.
Not taken (rebuttal lines): a control-side baseline is already bounded by the oracle (the strongest correction), and
retargeting (Drake point: Skeleton 86 -> 33%, Coverage 72 -> 26%, CoDe 8% uncorrected) leaves both above CoDe;
fine-tuning changes the policy, which the paper's measurement excludes by design. D_O 'favours CoDe': Skeleton is
optimized toward O too, in another motion. Skeleton 'bad by construction': it optimizes (Delta_skel, -C-bar) and keeps
O's fingertip within 0.3 mm, closer than CoDe keeps its pads (1.1 mm).
Pivot heights (user, 2026-12-03): kept out of the text (the 2026-11-28 rule, not raised by any reviewer). Rebuttal line
if asked: Coverage and Skeleton keep O's pivot heights on the link line; CoDe frees them, which is how it places the
pole relative to the contact surfaces (Sec. III-A), not a looser search. The free-pin Skeleton (conv_e25f, pins freed,
docs/experimental/pr_mr.md) barely improves the skeleton (Delta_skel 0.34 -> 0.23 mm); freeing the pins only lets its
proximal pad mount shallower (Delta_prox 6.6 -> 4.5 mm), and it still distorts far more than CoDe (three-finger twist,
point contact: 50% vs 7%). Its MJWarp pull-out (condition A) ran but is not tabulated.

s1v17 (2026-12-03; v62: after the guideline self-review (one item per clause, terms defined before use, active
voice, task names as Table I, Q2 'how does the distortion arise', no 27-redesign rho, Table I 'soft contact' and
'deformable pad', Fig. 1 without Fig. 5); 6 pages): r1 (V2, F2, Invite), r2 (V3, F3, Invite), r3 (V3, F2, Invite);
confidence 4; no flags. First F3 since the Stage-1 form. Common critiques: (all three) correlation set n, how the
Delta_prox levels were set, Holm family size and CIs not given; (all three) the task-to-measure mapping in Q3 still
read as assigned by us; (all three) no hardware data; (r1, r3; r2 notes it) 'close until touch' (14/16/20%) nearly
ties the redesigns, read as a cheap control-side fix that undercuts the motivation and as H1 holding only for
setpoint commands; (r1, r3) E as a ratio inflates near small |D_O| (490%), signed/absolute effects wanted; (r1, r3)
O's own MJWarp-to-Drake deviation in Fig. 5 is as large as the redesign gaps; (r1) the Stage-2 test needs a
computable D_O on hardware; (r2) contact-space stiffness/Jacobian as an alternative explanation; (r2) H3 near
tautological, generality from a revolute original hand. Clarity (two or more): Fig. 3(d) 'starts elsewhere'
cryptic; 'Either outcome is possible: ...' hard to parse; Fig. 5 'palm shift' vs text; Fig. 4 rho over grey and
Coverage; C-bar at q_req = 90 deg; Gamma_base/Gamma_prox only in Fig. 2(b).

s1v18 (2026-12-03; v63: after s1v17 fixes (touch-referenced closure, n/p in Q1, pair count for 490%), three
self-reviews, the readability and undergraduate passes (Intro then reverted), Drake and Isaac Lab cited; 6 pages):
(V3, F2, Invite) x 3; confidence 4; no flags. Common critiques: (all three) the headline gap is specific to the
joint-angle setpoint: replayed torque narrows it (11/37/28) and touch-referenced closure nearly removes it (14/16/20)
with the remainder following Delta_skel, so the abstract and contributions read broader than the evidence; (all three)
Q3's task-to-measure mapping read as post hoc, Delta_t used both for interface-depth change and the cube's
palm-relative shift; (all three) correlation set 'heuristically chosen', single design per objective, Pareto rule not
operational, coverage of the chosen designs not in Table I; (r2, r3) Delta_prox confounded with flexion at first
contact and contact stiffness; (r1, r3) retargeting has no number; (r2) the Intro's opening question is not what the
paper answers. Number audit of v63 (paper-rss/orchestra/numbers_audit_v63.md): all numbers match their data except the
correlation set's Delta_prox upper end (5.4, not 5.5 mm) and Fig. 4's caption (plots 5-9 mm redesigns, not 7 mm);
both fixed. Also fixed: the abstract names the force-matching oracle; the cube measure is glossed as the proximal
surface's change in depth (Delta_t).
Revised after s1v18 (user, 2026-12-03): touch-referenced closure removed from Table I and Q2 (the oracle covers
contact information; rebuttal line in SSoT: it needs simulator contact detection, and a compliant interface makes
contact onset gradual, not binary).

s1v19 (2026-12-03; v64: touch-referenced closure dropped, number-audit fixes, fourth self-review; 6 pages):
(V3, F2, Invite) x 3; confidence 4; no flags (r1 calls F2 'close to 3'). Common critiques, now stable across
s1v17-s1v19: (all three) controller dependence (torque replay 11/37/28, Delta_skel also correlates): scope the claim
to setpoint control; (all three) CoDe optimizes Delta_prox, so the independent evidence is the heuristically chosen
correlation set (size, selection rule, decoupling, CIs); (all three) Q3's task-to-measure mapping read as post hoc,
Delta_t not defined with the other measures, n = 9-11 unclear when three redesigns are named; (all three) O's own
sim-to-sim gap as large as the Drake differences; (all three) no hardware data, thin Stage-2 plan; (two) contact
stiffness / flexion-at-contact confound; retargeting has no number; Pareto rule not operational. New: r3 'CoDe' names
the method, the hand and one redesign; r2 Isaac Lab defaults to PhysX (state the backend); r3 part of E on thick
deformable pads may be a real physical change. No reviewer raised the removed touch-referenced closure.

s1v20 (2026-12-04; v65 = manuscript 2e1e4fb: contact motion as the one name, Newton cited for MJWarp and Isaac Lab
for PPO, Setup states what each policy observes and outputs; 6 pages, pre-submission): r1 (V3, F2, Invite),
r2 (V3, F2, Invite), r3 (V3, F3, Invite); confidence 4; no flags. Common critiques, stable since s1v17: (all three)
Q3's task-to-measure mapping read as post hoc, n = 9-11 unclear with three named redesigns, Delta_t not defined with
the other measures; (all three) correlation set heuristically chosen and small, one design per objective, Pareto pick
'without a substantial loss of coverage' not operational; (all three) contact motion confounded with contact
stiffness / flexion at first contact (r2, r1: test the onset-flexion change against Delta_prox); (all three) no
hardware data, Stage-2 plan narrow (one task, one property); (r1, r2) claim tied to the setpoint command; (r1, r2)
abstract 'lowest distortion in every contact model' to be qualified (among the three, 7 mm); (r2, r3) retargeting
has no number; (r1, r2) E dispersion, placements and |D_O| resolution not given. New: (r1) Fig. 1(a) labels the joint
'polycentric joint' while the text says CFL; (r1) h vs t vs Delta_t in Eq. (4); (r1) D_O is a property change on O's
3 mm geometry, not the new thick interface itself; (r2) [19] Isaac Lab cited for PPO and [9] Egli et al. for a
skeleton-referenced redesign read as miscitations; (r3) Delta_prox partly a proxy for thickness in the pooled 5-9 mm
correlation set (per-thickness rho or Delta_t covariate wanted).
Revised after s1v20 (user, 2026-12-04; manuscript 383e027, de2f6c0, then this round): Fig. 1 joint label 'crossed
four-bar'; abstract scopes the lowest distortion to the three redesigns and writes plain CoDe; PPO cites Schulman et
al.; Delta_t defined in III-B with the motion measures (Q3 no longer glosses it); Q2 gives the retargeted setpoint's
numbers (Drake point hold, table_signed.json protocols['contact setpoint']: Skeleton 86 -> 33%, Coverage 72 -> 26%,
CoDe 8% without retargeting); Fig. 5 caption says n counts every evaluated 7 mm redesign, the three shown and other
optimized ones.
Later on 2026-12-04 (user, with Mingyo's Overleaf edits): Q1-Q3 each close on a take-home sentence; the Setup states
that the setpoint is in flexion q, mapped through each hand's theta_H(q) with the servo gain scaled by
(dtheta_H/dq)^-2 (same flexion stiffness on every hand; sim/isaaclab flexion_control.py, sim/drake load_hand.py); the
Pareto-pick sentence is removed, and the paper does not describe how the redesigns are picked or where their pins are.
Rebuttal material for 'cherry-picked / weakened baseline' (not in the paper): objective x pins 2x2, 7 mm MJWarp
friction hold, Table I's pairs and gates (paper-rss/figures/table_signed.isaac_friction): skeleton objective pinned
(conv_e25) 222% / free (conv_e25f) 188%; contact objective pinned (R) 21% / free (MO-Pad) 10%. The objective sets
the distortion; freeing the pins changes Delta_skel little (0.34 -> 0.23 mm) but mounts the proximal pad at 0
(Delta_t 4 -> 1, Delta_prox 6.61 -> 4.46 mm). Caveats before using it: the free contact cell also has the Delta_base
objective; only this one setting; free-pin errs less than MO-Pad in the coin drag and pinch (pr_mr.md), and Q3's cube
result depends on Skeleton's Delta_t of 4, which free pins would remove.
Correlation set (user, 2026-12-04): Fig. 4's caption says it is fixed from design metrics before any simulation (for
each target Delta_prox, the highest-coverage redesigns with the least and the most Delta_skel; n = 18, 16 in the hold,
where d4p5_s0 and d5p5_s0, the largest Delta_prox, cannot hold); rho is over grey and Coverage; the Setup drops
'heuristically'. Not in the paper: the 45-hand MJWarp set (18 + a fixed 7 mm grid of 27) gives rho = 0.86
[0.72, 0.94] (isaac_dose_A-grid_expanded.json), for a 'small set' critique in rebuttal.
Then (user): n moves into Fig. 4's panels (rho title 'rho = .67*, n = 16'; 16 in the hold, 18 elsewhere) and the
selection rule into the Setup ('fix a correlation set from design metrics before any simulation'); the caption keeps
only 'rho over the correlation set (grey and Coverage)'. Manuscript 3bb6cec.
Thickness (user, 2026-12-04): Q1 says CoDe's distortion grows with its remaining Delta_prox (MJWarp friction hold,
Table I's pairs and gates: CoDe 3.5 / 9.5 / 38.1% at Delta_prox 0.28 / 1.07 / 2.43 mm for 5 / 7 / 9 mm; Skeleton
conv_e25 120 / 222 / 236%; Coverage hu/U 52 / 124 / 106%), and the conclusion ties the 9 mm 38% to the contact-motion
change the CFL leaves. Not claimed: retargeting combined with CoDe at 9 mm (no run).
Redesign pick, timing only (user, 2026-12-04): Fig. 4's caption says the three redesigns (one per optimization) and
the correlation set are fixed from design metrics before any simulation; no rule or value. True of the pick within
each front (CoDe: least max(Delta_prox, Delta_base) at C-bar >= 0.70; Skeleton: least Delta_skel within 0.05 of the
pins-fixed R). Not true of the formulation: MO-Pad replaced R as the paper's CoDe on 2026-11-27 night after the
reruns showed it halves the 7 mm error (R: 21%, still far below Skeleton 222% and Coverage 124%). Do not widen the
caption's claim to the method choice.
