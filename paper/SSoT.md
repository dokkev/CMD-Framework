# Paper SSoT — how the manuscript is written

This file fixes how the RSS 2027 manuscript is written: its format, its words, its figures and how it is
revised. It does not decide what the paper claims. The problem, the contributions, what is not claimed and
the evidence are in `design/SSoT/` and are not repeated here.

## 1. Precedence and sync

| Order | Source | Decides |
|---|---|---|
| 1 | `design/SSoT/north-star.md` | the story, the contributions, what is not claimed |
| 2 | `design/SSoT/research-objective.md`, `problem_formulation.md` | the evidence each claim needs, the mathematics, the results' status |
| 3 | this file | how the manuscript says it |
| 4 | the manuscript (`../ContactCentricDesign-RSS2027`) | — |
| 5 | `paper/orchestra/` inputs (`idea.md`, `experimental_log.md`) | — |

- When a higher source changes, the lower ones are fixed to match, in this order. The manuscript always
  follows `design/SSoT`.
- If `design/SSoT` contradicts itself, flag it; do not pick one reading silently.
- A rule in this file overrides any note, memory or session that says otherwise. Change this file first,
  then the manuscript.

## 2. Format and build

- RSS 2027 extended abstract, Stage 1: at most 5 pages of content and 1 page of references (6 pages in all).
  Nothing beyond the 6 pages is reviewed.
  Length (user, 2026-11-27, replacing the 2026-11-24 deferral): fit 5 pages of content and 1 page of references
  now. Keep the main result and the evidence that answers the reviewers' standing critiques (beyond preload: at
  matched force and after re-referencing, Delta_prox still predicts the distortion; what to preserve depends on where
  the task touches the finger); move detail to one table or drop it. Due 2026-12-04; re-check the dates on roboticsconference.org.
- Template: RSS (IEEEtran, natbib `plainnat`). Anonymous review.
- Manuscript repo: private `dokkev/ContactCentricDesign-RSS2027`, synced with Overleaf, cloned at
  `../ContactCentricDesign-RSS2027`. It is the only LaTeX copy: pull before editing.
- Local build: `conda run -n tex tectonic -X compile main.tex --outdir <scratch dir>`. For page counts and review PDFs, build a copy with `\usepackage{times}` replaced by `\usepackage{fontspec}\setmainfont{Nimbus Roman}` (and `\mingyo` emptied): tectonic ignores `times` and falls back to the wider Latin Modern, which adds about a page (2026-12-03: 7 pages locally, 6 on Overleaf and with Nimbus Roman). Tectonic falls back to Latin Modern;
  the submission PDF is the Overleaf (pdfLaTeX) build, which gives the template's Times.
- `references.bib` in the manuscript carries no URL or DOI fields (page limit); the verified entries with
  URLs are in `paper/lit_review/refs.bib`. Cite only entries in that file.

## 3. Where the story goes

The story is north-star's "How the paper tells it". The manuscript places it as follows.

| Manuscript | North-star |
|---|---|
| Abstract | (user, 2026-12-03, after the full read) the problem; CoDe places the finger joint's center of rotation relative to the contact surfaces (no 'pole'); the CoDe Hand (CFL, off-joint servo); results in order, each from its own experiment and not run together: contact motion predicts the distortion more strongly than skeleton motion; 10 vs 222 / 124% at 7 mm and the ordering across two simulators and contact models; matching contact forces removes most of it, CoDe reduces it without contact-force feedback; policies: the deviation depends on the motion at each task's contact |
| Introduction ¶1 | the motivating question (which interfaces suit a set of tasks); interface integration -> finger redesign -> effect distortion: interfaces are the last physical layer through which a policy acts (how every contact deforms, sticks, slips and rolls); integrating one means customizing it for the finger or redesigning the finger around it; the finger is usually redesigned, since rigid links tend to be easier to change than a sensorized or compliant interface (hedged, no cost claim); the redesign often changes the finger's kinematics and with them how a learned policy acts on an object (not 'existing commands') (user, 2026-12-02: no separate 'constrains the design space' claim; no 'kinematic morphology') |
| Introduction ¶2 | control-side methods compensate for the kinematic changes, but the policy then changes with the interface and the measured effect no longer belongs to it; in hardware a choice is forced: contact motion and skeleton motion cannot both be kept when the interface depth changes; practice keeps the skeleton; which motion should a redesign preserve so that, without adapting the policy, the effect is measured with minimal distortion? (not 'undistorted') (user, 2026-12-02; 'compensate for', not 'absorb') |
| Introduction ¶3 | opens with the insight answering ¶2's question (user, 2026-12-02, sentence-by-sentence pass): a redesign that frees the joint from a fixed pin can keep the finger's contact motion under a thicker interface (redesign as subject, answering ¶2's question), reducing the burden of retargeting and policy adaptation. Not 'contact matters' (trivial), not 'pole' (unknown to the reader; Design names it), not 'polycentric' (weak novelty), no geometric arc sentence. Then CoDe designs the articulation around the contact surfaces rather than the links; the CoDe Hand. Servo room goes to Design III-B, not here |
| Introduction ¶4 | the three contributions as a list (design method; the built hand, no 'as designed'; 'Contact motion as the redesign criterion', evidence without adapting the control, no 'simulation' or 'setpoints' in the list since the Conclusion states the scope). The design method places a finger joint's center of rotation with respect to its contact surfaces, grounded in the conflict between contact and skeleton motion; no 'pole' (user, 2026-12-02) |
| III opening | two sentences (user, 2026-12-02): the goal (CoDe redesigns the finger to accommodate a new contact interface with the goal of reusing the policy trained on the original hand) and the requirements (sufficient clearance while minimizing changes in the motion of the contact surfaces; 'minimizing', as the optimization does). The center of rotation is not announced here: III-A's first paragraph leads the reader to it |
| III-A Contact-Centric Articulation Design | physical problem to design principle (user, 2026-12-02), each paragraph closing its own story: (1) for a fixed joint axis, thicker interfaces need a larger gap, which costs phalanx length for contact; the gap also depends on where the center of rotation lies; (2) the finite-displacement pole, 'not the instantaneous center of rotation' (cited; 'can be represented as'; q defined as the distal phalanx's flexion relative to the proximal one in the planar model): in a revolute joint it coincides with the axis and stays fixed, in rolling-contact joints and linkages it can move without coinciding with a pivot; (3) the gap equation 'as a simple model' (two surfaces at depth t below the link line, defined there as the line through the joints of the extended finger; the pole horizontally centered between the facing ends of the surfaces; only its depth p_z varies), and its meaning (a closer pole lets the interfaces extend closer to the joint); (4) the same pole sets the contact motion: c(q) (c_0 the initial contact point, R_q the planar rotation, p(q) in the same frame), the identity for designs with the same finger length and initial contact point; contact motion can be preserved by maintaining the pole relative to the proximal contact surface, even if the articulation geometry changes; (5) a thicker interface shifts the contact surface relative to the hand, so maintaining the pole moves it relative to the hand and changes the skeleton motion; 'CoDe prioritizes contact motion over skeleton motion'; (6) mechanism by where the pole can be placed: in a revolute joint the physical pivot limits it (not 'cannot'), an RCJ is constrained by the rolling geometry, a linkage can place it near the contact surfaces with pivots outside, so the CFL. No sum rule and no Delta definitions here: all three Deltas are defined in III-B before the design problem, the revolute bound (Eq. bound) in III-C beside Fig. 3(d). Fig. 2 caption: 'Pole placement governs interface clearance and contact motion'; the revolute pole on the link line is this design space's condition; the RCJ bound is below the rollers' contact point at q = 0; the pole drawn at q = 0 is the limit q -> 0. C2.1 |
| III-B Finger Design and Optimization | (user, 2026-12-02) starts from the CFL finger, then a formulation not tied to one mechanism: (1) architecture: CFL at the PIP, PIP servo relocated to the dorsal side of the proximal phalanx, crossed links by loop closure, MCP direct; B opens by recalling the two requirements of Sec. III (clearance, contact motion); M is parameterized by its articulation geometry (pivot positions and link lengths, or roller radii); (2) contact coverage (Eq. coverage) defined through X, (no 'unobstructed': the study profile does not subtract occlusion) the intersection of the extended contact surfaces: an inscribed cylinder touches both at the same distance s from X, T_1 and T_2 are each surface's available ranges of s, the factor 2 counts both surfaces; C-bar is the mean at 90 deg, q_req and their midpoint (as the code's Q_eval), not a continuous average; (3) motion preservation: maximum difference in point position at matched flexion angles over 0 <= q <= q_req, the maximum distance between corresponding points at matched flexion angles; Delta_skel (fingertip relative to the hand), Delta_prox (contact point relative to the proximal contact surface), Delta_base (relative to the hand, for objects the palm supports); all three defined here; (4) one design problem (Eq. design_problem: fixed finger length, fixed servo, collision-free to q_req, mechanism-specific constraints) with three objectives (Eq. design_objectives): Coverage -C-bar, Skeleton (Delta_skel, -C-bar), CoDe (Delta_prox, Delta_base, -C-bar), as implemented (e25_skeleton_min.py runs NSGA-II on Delta_skel and -C_pad); (5) NSGA-II; the objectives are described as aims ('differ in the motion they seek to preserve'), not results; one selection rule for both (user, 2026-12-03; the Pareto search is a heuristic): 'From each front, we select the design that best preserves its target motion without a substantial loss of coverage.' (CoDe: least max(Delta_prox, Delta_base) with at least the Coverage design's coverage; Skeleton: least Delta_skel with coverage at most 0.05 below the earlier Study 2 redesign's; neither rule is in the text, and the asymmetric wording that drew 'comparable coverage' critiques is gone). Design variables and mechanism-specific constraints go to a future appendix. The mechanism comparison (III-C) varies the mechanism with the Coverage objective; the redesign comparison (IV) varies the objective with the CFL. C1, C2.2 |
| III-C Comparison of Articulation Mechanisms | (user, 2026-12-02/03) neutral title; A is principle, B formulation, C evidence: C does not repeat A's kinematics (the four mechanisms in one sentence, the CFL cited in A, the RCJ acronym defined at its first use in the text); the figure shows the result, the text says what it means, all judged by one question: how freely can each articulation place its pole relative to the contact surfaces? Setup: four mechanisms under Eq. design_problem; the remote isolates servo placement, the RCJ is an alternative with a moving pole. Clearance on each mechanism's Coverage design; contact motion on each mechanism's redesign from its own 3 mm Coverage design with the CoDe objective of Eq. design_objectives (as Fig. 3(d)'s data: study2_redesign_eq9_summary.csv, redesign.py --objective eq9), at the highest coverage on each front, stated with its intent ('to compare contact motion without favoring its preservation at the expense of coverage'), not as 'conservative'. Messages: relocating the servo is not redesigning the articulation (remote matches the CFL only at small flexion and thickness); a moving pole is not a designed pole (the RCJ covers less than the CFL everywhere, and its contact change falls below the fixed-axis bound in most conditions; no causal claim about roller geometry: the idealized RCJ without hardware covers like the CFL); the CFL has the lowest Delta_prox in all nine redesign conditions. The RCJ covers less than the CFL wherever it is feasible ('suggests that pole mobility alone is not sufficient'); Section III closes on both requirements: placing the pole relative to the contact surfaces helps accommodate thicker interfaces while minimizing changes in contact motion. Take-home: providing space is a packaging problem; making it usable and preserving contact motion are articulation design problems. Evidence for C1, C2.2 |
| IV Experiments (simulation) | C2.3, C2.4. Q1 establishes the relationship (which motion change accounts for the distortion), Q2 its explanation and limits (beyond preload; the frame to preserve depends on what holds the object, which justifies Delta_base in CoDe's objective), Q3 its implication for learned policies (the motion that matters depends on where the task contacts the hand; Skeleton winning the fingertip dial is a result, not a weakness). Setup: Hand designs (O; each objective of Eq. design_objectives yields one optimized redesign; an optimized correlation set from the same design problem, Delta_prox held at chosen levels and Delta_skel varied, to separate the two motions; user, 2026-12-03: say 'optimized' for both. The uniformly random redesigns of docs/experimental/random_redesign_check.md are not in the text: their pre-registered correlation did not replicate within their high-Delta range; rebuttal material only); Command and effect distortion (D_O is the reference interface effect, measured with the new interface properties on O's own geometry 'since the control was made for O' (answers 'D_O favours CoDe': Skeleton is optimized toward O too, in another motion), not 'the interface's own effect'; |D_O| above resolution; a sign reversal gives more than 100%, not the converse; O under a perturbed command as a reference, not 'noise'); tasks split into prescribed commands (Q1, Q2) and learned policies (Q3). Wording: 'after controlling for' (partial correlation), 'no significant correlation' (not 'predicts nothing'), torque reuse 'reduces differences in contact force' (not 'sets the force directly'), policies are not adapted by design (not 'cannot be retuned'), task deviation is a difference from O's score, not a degradation (user, 2026-12-03). Results state what each experiment taught, numbers as evidence: Q1 'a redesign can flip the conclusion of an interface experiment' (-41/-39/+48%), 'preserving the skeleton does not resolve it' (Skeleton 0.3 vs 6.6 mm, 222 vs 124%), then the correlation (partial rho 0.86-0.91; the torque exception kept: the skeleton change is also correlated there); Q2 (user, 2026-12-03, after s1v15): contact motion distorts the effect through the contact force; the matched-force oracle removes most of it, but it feeds back the simulator's distal contact force (privileged, docs/experimental/drake_preload.md condition B), and in a contact-rich grasp joint torques reach the contacts through tau = J^T f, whose null space leaves internal forces to the contact geometry (user, 2026-12-03); without it the distortion remains (partial rho 0.80 under torque reuse; retargeting reduces but does not eliminate it), and CoDe keeps it small without force control; then the frame result tied to Eq. design_objectives (no ablation numbers); Q3 (user, 2026-12-03) opens with the prediction, not the result: where each task contacts the hand predicts the measure its deviation follows (the design's own quantities: Delta_prox, Delta_skel, and Delta t, the proximal surface's place against the palm); then 'if the skeleton alone mattered, Skeleton would deviate least in every task'; then the tasks 'as predicted', the dial stated as the principle itself ('where the fingertip is the contact surface'), not an exception; then the per-task rho as the test. Not in the text (figures, table or a future supplement): the 27-redesign grid rho and the random-redesign statistics. Do not claim CoDe preserves every task-relevant contact: it optimizes the pads' motion. Message to leave: a redesigned hand need not reproduce all of the original's kinematics, only those that govern the interaction of interest |
| V Conclusion; Planned hardware test | two paragraphs (user, 2026-12-03). First: the problem in the paper's own high-level terms ('changes how a policy acts on the world through it, confounding the measured effect of the interface with that of the redesign'; not 'reused control'), CoDe's principle, Q1-Q3 one clause each (contact not skeleton; through contact forces the policy cannot set without force feedback; task's contact for policies), what it enables; no outlook to palms, thumbs or grippers; the Stage-2 plan in broad strokes only (user: a detailed plan means little now): repeated pull-out trials with two physical interfaces of equal thickness on O, CoDe and Skeleton, refuted if CoDe distorts more than Skeleton, and a policy learned on O testing the task-to-motion prediction on a new task; the principle, what the results support and what it makes possible; then the limits and the hardware test. 'support', not 'validate'; limits; a concrete Stage-2 plan with its refutation: two physical interfaces of equal thickness in the pull-out task on O, CoDe and Skeleton, refuted if CoDe distorts more than Skeleton; the task-to-motion prediction tested on new tasks, never 'read from' the simulated results (user, 2026-12-03) |

Redesign problem (user, 2026-11-27 evening; 2026-12-02): Eq. (design_objectives) states CoDe's objective in MO-Pad's form, Delta_prox, Delta_base and -C-bar minimized together, beside Coverage's and Skeleton's. The pins' heights above the link line are design variables, but the manuscript does not mention them, the two-objective form or R. The experiments' CoDe data are MO-Pad's (4.2, the CoDe row); the redesign study's numbers (Study 2) stay as computed.

Section structure: I Introduction, II Related Work, III Design, IV Experiment, V Conclusion. Design holds the
model, the analysis and the design studies; Experiment holds simulation only.

## 4. Words

### 4.1 Never in the manuscript

| Not written | Why / written instead |
|---|---|
| Study 0, 1, 2, 3, 4 (also in titles and captions) | codebase names; name what the part shows, refer by Sec./Fig. |
| C1, C2, P1, H1–H3, R-claims, Q1–Q3 | SSoT labels; write the claim in words |
| a "Hypothesis" label | state the expectation in prose: "If …, it should …; … would refute this" |
| relative contact trajectory, RCT, contact-centric kinematics, D_c, D_s | replaced by the terms below |
| mount depth d | one depth symbol, the face depth t |
| A'', B'' | construction points of the code; the paper uses r_{1,e}, r_{2,s} |
| skeletal motion, skeletal kinematics, contact-surface kinematics, contact kinematics, contact Jacobian | one name per quantity: contact motion, skeleton motion, pole. 'Center of rotation' appears only as the pole's gloss (Design opening) and in Contribution 1, where 'pole' is not used |
| a mechanism synthesis method | the optimization problems, solved by evolutionary search |

### 4.2 Terms (define once, never vary)

- **Contact motion (user, 2026-12-02; supersedes 'contact kinematics', 2026-11-28):** the preserved quantity is the contact motion: how the distal contact surface moves relative to the proximal one with flexion. 'Contact kinematics' is not used in the paper, and 'contact Jacobian' never names what CoDe preserves (Delta measures a path deviation, not a Jacobian difference). Exception (user, 2026-12-03): Q2 uses the contact Jacobian in its standard control sense, tau = J^T f, to say why contact forces cannot be set (more contact-force components than joints, a null space of internal forces that the contact geometry decides).

- **Interface vs pad (user, 2026-11-28):** the thing that is swapped, compared or evaluated is the (contact) interface: "a new interface", "the interface's effect", "interface thickness". "Pad" names only the physical surfaces on the phalanges (proximal pad, distal pad), the pads holding an object, and the symbol C-bar_pad / pad coverage.
- **Effect distortion (user, 2026-11-28; renamed from "effect error" 2026-12-01; sign 2026-12-02): the core metric.** D_H is the interface's effect as hand H measures it (the change in outcome when the interface changes); on O it is the interface's own effect. e_H = D_H/D_O - 1, E = median |e_H| over placements whose |D_O| exceeds the task's resolution (acquisition 0.3 mm, dials and pivot 0.3 deg, pull-out D_O != 0), as fig4_sync.py and table_signed.py compute it: positive overstates O's effect, below -100% reports the opposite sign, whatever D_O's sign. Named "effect distortion" in the text and "friction-effect distortion, E (%)" on Fig. 4's axis.

- **CoDe vs CFL (user, 2026-11-28; supersedes 'CoDe for the mechanism'):** CoDe names the design method (place the pole by the contact surfaces, keep the contact motion), the CoDe Hand and the contact-preserving redesign hand. The crossed four-bar architecture is the CFL ("crossed four-bar linkage (CFL)" at first use; "CFL (ours)" in bold in Figs. 2(a) and 3). The rolling contact joint is RCJ.
- **Framing (user, 2026-11-28; wording 2026-12-02):** O's control runs on the redesign without adapting it, and the question is whether it does on a redesign what it did on O, including how its outcome responds to a new interface (Eq. error). O is the reference because the control was made for it.
- **t and Delta t (user, 2026-11-28):** t is the contact surfaces' depth below the link line (mount depth plus pad thickness); Delta t is its change in a redesign, which on the same mount is the pad-thickness change (Fig. 2(b) draws that case). Never define Delta t as the pad-thickness change itself: CoDe raises its mount, and the sum rule would then read as violated (1.1 + 4.8 < 6.9 mm).
- **Fig. 1 (user, 2026-11-28):** a pipeline, (a) the CoDe Hand prototype (photo, 2026-12-02) as the original hand, its joint and the policy learned on it, (b) new contact interface, (c) re-design optimization (an illustrative objective landscape with a descent path into the CoDe basin, and schematic fingers: O dashed, redesign solid, exaggerated), (d) policy transfer (same pi_O, cube render, illustrative rotation curves); (c) right: the distal pad path seen from the proximal pad, overlaid on O (data, fig1_paths_ORU.json); no equation in (c). Fig. 1 compares CoDe with Skeleton (the natural answer), not Coverage. Panels (c, d) are illustrative and the caption says so. The caption is conceptual only (user, 2026-12-02): no pi_O symbol, no simulator, episode counts or numbers; it names what each panel shows and points to Fig. 5 for the data.
- **Fig. 4 (user, 2026-12-01):** under each task's renders, a point-contact row (circles) and a hydroelastic row (diamonds), each two panels on one E axis: every 7 mm redesign's effect distortion E (friction 1.3 -> 2.0) against Delta_prox (left) and Delta_skel (right), x axes by symbol only; the correlation set in grey, CoDe, Skeleton and Coverage in colour; each panel's Spearman rho above it (over the grey set and Coverage, * p < 0.05). No fit lines. The figure shows the principle (the distortion follows the contact-surface change, not the skeleton change), not a three-hand comparison.
- **Fig. 5 (user, 2026-12-02; rho 2026-12-03):** under each task's title, the Spearman rho over the 7 mm redesigns of the MJWarp deviation with the motion at the task's contact: rolling Delta_prox 0.85, dial Delta_skel 0.87, cube palm shift 0.90 (paper/figures/rl_task_rho.py, report/study3/data/rl_task_rho.json; existing evals, seeds 20-21 mean; the other measures are weaker or of opposite sign). Q3 cites these instead of the old 14-hand cube rho 0.98 (mixed thicknesses, seed 20). Bars of task deviation, |score_H / score_O - 1| per training seed, mean over five seeds (lower is better, as Table I); rows MJWarp (trained) and Drake (sim-to-sim transfer), Drake with hydroelastic (solid) and point (light) bars side by side; a grey O bar in the Drake row, O's own deviation from MJWarp to Drake, set off by a dashed rule ("ref." in the MJWarp row). Tasks named Cylinder rolling, Fingertip dial, Cube rotation, thin dashed motion arrows on the renders. Drake point rolling uses the prism-collider runs (wm2_point; docs/experimental/pr_mr.md, point-contact bug). Seeds: a training seed that fails the validity gate (O below half of seed 20's score) did not learn the policy; it is dropped and replaced by the next seed until each task has five (user, 2026-11-28). This departs from the pre-registration (2026-11-27, "reported as a failed training, not replaced"): rolling seed 24 failed and seed 25 replaced it; the failure stays recorded in pr_mr.md, and the caption counts only seeds that learned the task.
- **Table I (user, 2026-12-01; Tables I and II merged):** the three 7 mm redesigns' change from O (Delta_prox, Delta_base, Delta_skel, mm); effect distortion E (%) in the power-grasp hold by simulator (MJWarp point: mu, k, mu on a soft pad; Drake: mu point, mu hydroelastic, mu on a soft pad hydroelastic; mu on a deformable FEM pad, 'FEM pad', 2026-12-02) and other commands (MuJoCo Warp: joint torque, close until touch, matched contact force (oracle)); task deviation (%) in Fig. 4's tasks, point (hydroelastic). No crowned rows; no dagger marks (user, 2026-12-03; a cell over fewer than 10 placements is not flagged). Generated by fig_paper.table into sections/table_robust.tex.

- **Symbols and vocabulary (user, 2026-12-02; supersedes Delta^prox_c / Delta^base_c and C_pad):** five words carry the paper: contact interface (what changes; its first requirement is 'interface clearance', not 'room', in Design, user 2026-12-02), contact motion (what is kept), skeleton motion (the comparison), coverage (how much contact area), effect distortion (what goes wrong otherwise). Main symbols: h interface thickness, q flexion, t contact-surface depth (never merged with h: a deeper mount keeps t with a thicker pad), C(q) and its mean C-bar (no 'pad' subscript), Delta_prox and Delta_base (the contact point's path deviation seen from F_prox and F_base; Delta_prox(q) per flexion, no argument = largest over [0, q_req]), Delta_skel, E. Everything else is local to its derivation or experiment. E = median over placements of |D_H - D_O| / |D_O| (no signed e_H in the text; sign reversal is told with the outcome changes, -41 / -39 / +48%). Task deviation |Y_H - Y_O| / |Y_O| is defined where it is reported (Fig. 5, Table I). The optimization is one design problem with three objectives (Coverage, Skeleton, CoDe; Eq. design_problem and design_objectives), without K, F, F'. Hands are CoDe, Skeleton, Coverage (never MO-Pad, MRM, R, U, SK); 'pole' after its first definition; no 'contact morphology'. Analysis docs and data keys keep d_contact / d_mcp.

| Term | Meaning |
|---|---|
| contact motion, c(q) | path of the distal contact surface's point below the fingertip, seen from the proximal contact surface (F_prox) |
| skeleton motion, s(q) | the fingertip's path seen from the hand (F_base, at the MCP axis) |
| Δ_prox, Δ_base, Δ_skel | the largest gaps over 0 <= q <= q_req, in mm, written in words in Design III-A. q_req is 'the flexion every design must reach', defined at first use; never q_max, which is each design's own reach (user, 2026-12-02) |
| pole, p(q) | the point about which the distal phalanx rotates relative to the proximal one (finite pole). Glossed once as 'its center of rotation' in the Design opening; afterwards only 'pole'. Delta p(q) = p(M,q) - p(M_0,q) |
| face depth t | depth of a contact surface below the link line |
| comparison joints | at-joint (revolute, servo at the joint), remote (the same joint, belt-driven from the proximal phalanx), RCJ (rolling contact joint) and the CFL (see CoDe vs CFL above); never 2R-DD or 2R-remote in the paper |
| O, R, U, M | reference hand; redesign that keeps Δ_prox small; coverage-only design; a middle redesign (codebase labels) |
| CoDe, Skeleton, Coverage | the three compared hands (user, 2026-11-27). **CoDe**: the contact-centred redesign (least Δ_prox). Its data is MO-Pad's (`mrmid_free`; user, 2026-11-27 night: the figures, Table I and the text use MO-Pad wherever its runs exist). The pre-registered correlation sets are unchanged: they keep R and U as members, and CoDe (MO-Pad) and Skeleton are scored outside them with the same pair functions. **Skeleton**: least Δ_skel in the same design space, at pad coverage no more than 0.05 below CoDe's (`design/scripts/study/exploratory/e25_skeleton_min.py`, hands `conv_e25`, pins fixed as in R). **Coverage**: U, coverage only, unchanged except the name. Analysis documents keep their own names (Pad-Pad, Palm-Pad, MO-Pad, Palm-Tip, S2F); the paper does not use them, nor "Conventional", not even in Fig. 1 (user, 2026-11-28: every reviewer flagged the two names; Fig. 1 now says Coverage and its caption calls it the same four-bar finger redesigned for coverage alone) once |
| proximal pad, distal pad | never "near/far pad" |
| compliant pad | a pad of low contact stiffness (user, 2026-11-27). Neither contact model simulates the pad deforming (point: penalty stiffness; hydroelastic: an elastic foundation on rigid geometry), so never "soft pad" or "deformable pad" for them; comparatives "more compliant". The Drake FEM pad (tetrahedral silicone, Table I) does deform: call it "FEM pad" (user, 2026-12-02) |
| task names | power-grasp hold (its load test is the pull-out), grasp acquisition, pad-turned dial, box pivot; never "block" (2026-12-02). Text, Table I and Fig. 4 use the same names |
| ell(q) | the finger's length along its phalanges at q (Eq. coverage); L_f is not in the text (2026-12-02) |
| CoDe's pick | "the design on the Pareto front that minimizes max(Delta_prox, Delta_base) while maintaining at least the coverage of the Coverage design" (user, 2026-12-02); no "coverage floor" and no C-bar values in Table I: at 7 mm CoDe 0.735, Skeleton 0.684, Coverage 0.711, and Coverage below CoDe would expose the search spaces' difference (pins free for CoDe only; free-pin coverage optimum 0.743) |
| the hand's name | \ourmethod{} (small caps) everywhere, \ourhand{} = "\ourmethod{} Hand", incl. the abstract and headings (2026-12-02) |
| convex pad | a pad whose face bulges 2 mm at its middle (the shape change; user, 2026-11-27); never "crowned" |

In the introduction, "the joints and links" stands for the kinematic layout; no new term is introduced for it.

## 5. Writing

- **Editing principles (user, 2026-12-03):** remove repetition, not reasoning; explain why before how; interpret results rather than narrate figures. Edit by the role each sentence plays for the reader, not to cut words: the paper should read without the reader going back. Cut: a repeated claim, a detailed recap of a previous section, what an equation already shows, numbers the figure shows directly, emphasis, re-explained concepts. Keep: why an experiment is done, the link from one result to the next question, an equation's physical meaning and assumptions, the key numbers behind a claim, the link from observation to interpretation, the definition of each new concept. In the Experiments the Setup is compressed least (effect distortion is new to the reader: keep 'D_O as the reference interface effect, measured without changing the geometry of the original hand'), and the Predictions stay.
- **No sentence split by an equation (user, 2026-12-02):** a display equation never interrupts a sentence. The sentence before it is complete and ends with a colon or the equation's own period, and the text after it starts a new sentence ("where ..." may follow a comma inside the equation). Not "... are [Eq.] apart" or "need a gap [Eq.] to flex".
- **Related work (user, 2026-11-28):** concise; say what past work did, grouped by approach, and how we see the problem differently. No single work is singled out by name; citations stay grouped (Stage 1: only literature tied to the central problem).
- **Where to cut (user, 2026-11-28):** when the page limit forces cuts, cut from the Design section first.
- **Results and Design are claims, not figure readings (user, 2026-11-28; RSS award papers: IRP, On-Palm, DiSECt, FEAST).** Each result carries its reason and its limit.
  - The Results open with the questions they answer (Q1, Q2, ...), and each Results paragraph title is its claim, written as a sentence.
  - The Design's subsection titles name the designed part (PLATO style, below).
  - Each paragraph runs: claim -> 1-3 numbers with a reference point (Fig./Table in parentheses) -> why (the mechanism) -> where it stops holding (stated by us) -> what it means for the contribution.
  - Never "Fig. N shows ..." as a subject. Never restate a table: the table holds the numbers, the text interprets them.
- **Abstract (user, 2026-11-28): written like the abstract of "Attention Is All You Need".** Its moves, in order:
  1. the dominant approach, in one plain sentence ("The dominant ... models are based on ...");
  2. what the best of them also do, which sets up the gap;
  3. "We propose a new, simple ..., based solely on ..., dispensing with ..." (the idea in one sentence, named);
  4. experiments show it is better, with one or two concrete headline numbers and what they beat;
  5. one sentence that it generalizes beyond the main setting.
  Short declarative sentences, no hedges or qualifier chains, no implementation detail, every number a result.
- **Opening (Mingyo, relayed by the user 2026-11-28):** start from general manipulation, not from learning-oriented hand platforms. Opening with LEAP/ORCA comparisons makes readers file the paper as a learning-hardware paper. Platforms appear only as part of the obstacle (servos at the joints take the room).
- **Headings (user, 2026-11-28; 2026-12-02):** `\subsection` everywhere; `\paragraph` run-in heads only in the Experiment's Setup and Results (Mingyo, 2026-12-02). Never `\emph{Tasks.}`-style heads.
- **Review is spear against shield** (user, 2026-11-27): a reviewer can thrust anywhere at no risk; we have one shield and limited pages, so we choose where to defend and concentrate there. In the body, as important as the novelty is creating no point of attack.
- **Detail of logic, not of implementation** (user, 2026-11-27): when the body introduces a hypothesis or a result, the detail it gives is the detail of the logic (why the claim follows, what it is compared against, what would refute it). Implementation detail does not belong there: explaining it fully costs the page limit, crowds out the details that matter, and each item is a new target. Detail for reproducibility goes into an appendix after acceptance (see the appendix rule below).
- **The core of the writing** (user, 2026-11-27): put everything we did well into the paper, with no gaps. State the weaknesses ourselves, plainly, in the Conclusion, so a reviewer has nothing left to discover and attack. A weakness the paper names is a stated scope; one the reviewer finds is a reason to reject. The body holds the principle, the comparison and the result (see the next rule); the Conclusion holds the limits.
- **Appendix: future TODO.** RSS allows no appendix now. For a longer version (arXiv or journal), collect the implementation details there: finger length, contact parameters, thresholds, optimizer settings, placement counts and filters, and the Delta_t of each redesign.

- **No implementation detail in the text** (user, 2026-11-27): every implementation choice stated in the manuscript (a length such as L_f = 90 mm, a stiffness, a threshold, a seed count, a grid, a count of placements) invites "why this value?" and a reject. The paper has no appendix, so such details stay in the repository (docs, report) and out of the manuscript, figures and captions. The text states the principle, the comparison and the result; a number appears only if it is a result the story needs. Check every sentence for this before writing, not after a review. Exception (user, 2026-11-28): the number of redesigns behind a correlation is part of the result and stands beside its rho ("rho = 0.94 over 27 redesigns"); placement counts, seeds and grids stay out.

- **The interface effect is relative (user, 2026-12-03):** never 'the measured effect belongs to the interface (alone)'; the effect is defined against the original hand and control (D_O), and a redesign or an adapted policy 'adds another source of variation to the measured interface effect'. The oracle 'requires contact-force feedback that is not available from joint sensing alone' (not 'a real hand does not observe'). Figure captions claim no more than the text (Fig. 4: 'more strongly associated', since the Drake dial and pivot are not significant).

- **No design history (user, 2026-12-03):** the paper is not the research plan. A design choice found during the experiments (e.g. Delta_base in CoDe's objective) is stated as the design with its reason, never with when or why it was added, and without an ablation that exposes the order (no 'without it, 10% -> 17%'). Answer a reviewer's 'post hoc' reading by the order of the text (the design states the reason first), not by more detail.

- **Big picture over mechanism detail** (user, 2026-11-27): with the 5-page limit, do not spend text on detailed mechanism bookkeeping such as each hand's surface-depth change Δt or checking Eq. (4) hand by hand, even when a reviewer asks. State the principle and the result; leave per-hand mechanism numbers to the figures or out. Keep the high-level concept detailed, and leave out entirely what invites nitpicks without carrying the story (user, 2026-11-27): post hoc analyses, uncorrected p-values, design-side bookkeeping such as selection margins or pin heights, and arguments the data do not test. Fig. 1 shows only pre-registered results.

- **Spoon-feed the reader (user, 2026-11-27).** The paper hands the reader every step. They should never have to infer, recompute or look elsewhere to follow the point.
  - Say what to look at and what it shows, in the sentence that points to it.
  - Name the comparison and its outcome explicitly: which is better, by how much, and why.
  - Lead every figure, table and paragraph with its one takeaway.
  - Mark the proposed method's results so they stand out at a glance (bold in tables, the strong blue in figures).
  - Define a symbol where it is first used and restate it when it returns after a gap.
  - Never leave a number without its meaning.
- References (Wensing's register takes precedence when they pull apart):
  - **Register and structure (how it reads as engineering):** Bhatia, Johnson and Mason, "Direct Drive Hands:
    Force-Motion Transparency in Gripper Design" (RSS 2019, the DDHand paper), and Wensing et al.,
    "Proprioceptive Actuator Design in the MIT Cheetah: Impact Mitigation and High-Bandwidth Physical
    Interaction for Dynamic Legged Robots" (IEEE T-RO 2017). Both are mechanism-design papers: a physical
    requirement motivates a design principle; the principle is made measurable by a design metric defined
    from first principles; simple models explain the trade-off against conventional designs; the comparison
    and the validation follow from that metric. Plain, precise engineering prose, the design rationale stated
    explicitly, each quantity defined before it is used.
  - **Voice:** "we" is allowed but not overused. The introduction and the conclusion are written to draw the
    reader in, and may say "we introduce", "our intuition", "our main contributions". In the design and
    experiment sections the subject is the design, the mechanism or the analysis ("The CFL keeps …"), with the
    passive where the actor does not matter.
  - **Presenting design decisions:** Chi et al., "Universal Manipulation Interface: In-The-Wild Robot
    Teaching Without In-The-Wild Robots" (RSS 2024). Each design choice is introduced by the requirement it
    serves and the failure it prevents, so the reader sees why the system looks as it does before seeing how
    well it works. Use it for the CoDe mechanism and for the design studies: requirement, choice, consequence.
  - **Delivery (how fast the message lands):** Vaswani et al., "Attention Is All You Need" (NeurIPS 2017).
    One message per paragraph, stated in its first sentence; sentences joined by explicit logical connectives
    (thus, in contrast, as a result, to this end) as in Wensing, not chopped into fragments; few parentheses and
    no semicolon chains; one or two numbers per sentence, the rest in tables and
    figures; nothing the reader must hold in mind before it pays off.
- Abstract: in the shape of the Attention abstract: the dominant approach, its limitation, the proposal ("This paper proposes …, dispensing with …"), what the analysis and the experiments show, one or two numbers.
- Introduction: no equations and no experimental numbers. Say a result in words and point to its section.
- State results directly. No sentence that concedes or cuts down the work to forestall a reviewer
  ("That much is expected", "admittedly"). Answer an expected objection with the stronger result. Scope that
  is part of a result ("in simulation", "under a reused setpoint") stays.
- No detailed self-critique in the body. Limitations go in one big-picture paragraph of the conclusion,
  each with its next step. Never make a claim that is true only with a caveat; narrow the claim instead.
- **Design reading order (user, 2026-12-02):** concrete before abstract (the interference before the pole); question before equation; equation before implication; concept before metric (each Delta introduced where it is first needed); requirement before solution (why a CFL before the CFL); one paragraph, one purpose, closed within the paragraph. The reader should reach the authors' conclusion step by step: thick pads interfere -> move the center of rotation toward the surfaces -> it also sets the contact motion -> keep it under a new interface -> so the skeleton changes -> so a crossed four-bar. A, B and C keep the same order: clearance, then contact motion.
- **Design section (user, 2026-12-02, after PLATO, arXiv 2602.05156):** intuitive and simple, the text must be easy to follow. No roadmap sentences ('In this subsection, we ...' wastes space). Each paragraph's first sentence is its point; short sentences, one idea each; no frame bookkeeping or abstract phrasing ('lugs', 'decides how it spends the budget'). A lead-in sentence before an equation and one plain sentence of its meaning after it. Decisions as motivation, then 'We therefore solve ...'. Implementation detail goes to captions or out. A self-evident fact (a thicker interface shifts the contact surface) is a subordinate clause, never its own sentence; the main clause carries what follows from it (user, 2026-12-03). No framing phrases that only announce an analysis ('As a simple model', 'The pole also determines'): state the conditions an equation needs and the equation.
- The paper is a design-principle paper. The principle (place the pole by the contact surfaces; redesign by
  preserving the contact motion, not the skeleton motion) and what follows from it (the fixed-axis bound, the
  CFL finger, the simulated test) are the contributions. Pole kinematics and the clearance relations are
  classical: cite them and state the final result, never list them as a contribution or an "analysis" of ours.
- Respect north-star's Not claimed, for example: interfaces gather at the fingertip is an observation, not a
  consequence of the lack of room; interface design exists and is not denied.

## 6. Figures

- Draw at print size and include at scale 1: 3.45 in for a column, 7.16 in for the page; labels 6–7 pt.
  Prefer column floats; define a float in the section that discusses it; look at the page before committing.
- PDF for Overleaf, PNG for preview (user, 2026-11-26): every figure is saved by
  `paper/figures/pngout.save_figure` as `figures/<name>.pdf`, which the manuscript includes, and
  `figures/<name>.png`, the opaque preview. No RGBA image may enter a figure: flatten it onto its
  background first (an alpha channel becomes a soft mask, which submission checkers flag; `save_figure`
  refuses one). Fonts embed as TrueType (`register_fonts` converts the CFF fonts once into
  ~/.cache/paper_fonts, never committed). Keep plots with many points raster, so no point becomes a PDF
  object.
- Hand, finger and sensor images are CAD renders (Onshape shaded views, `paper/figures/fetch_cad.py`) or renders of the visual USD used in Isaac Lab (`sim/isaaclab/scripts/code_hand/render_visuals.py`), never the Drake finger renders (render_hands.py); the Drake task renders in report/study3/figures are approved (2026-11-24).
- Scripts live in `paper/figures/` and write into the manuscript's `figures/`. Long computations are cached
  under `design/output/paper/` (git-ignored); delete a cache to recompute.
- Before submission, on the Overleaf PDF: `pdfimages -list` shows no `smask`, `pdffonts` shows every font
  embedded and no Type 3.
- Style reference (user, 2026-11-26): follow figures4papers
  (https://github.com/ChenLiu-1996/figures4papers, `scientific-figure-making/SKILL.md` and
  `references/design-theory.md`) when making or restyling a figure. Take from it: top and right spines off,
  frameless legends (a separate legend strip when panels are crowded), no grid or a faint one, explicit
  y-limits around the data, 2–4 curves per axis with `fill_between` bands for spread, the same font sizes,
  line widths and colour meaning across every panel of a row, the method of interest in the strong blue and
  the comparator in a warm red family with neutral greys for references, hatching or markers where print in
  grey must still separate series. The rules above win where they differ: print size with 6–7 pt labels
  (not its 16–24 pt canvases), PNG only (not its PDF export), Helvetica Light.

- No empty space (user, 2026-12-01): a figure uses its whole canvas. Gaps between panels, labels and
  images are the smallest that keeps them apart; where a panel leaves room, enlarge its content or text or
  cut the figure height rather than leave an empty area, and put labels and arrows into space that would
  otherwise stay empty. Look at the PNG for empty bands and corners before committing.

- Symmetry (user, 2026-12-01): parallel elements are drawn alike. Panels side by side get equal widths, a row
  of items is split into equal slots with each item centred in its slot, arrows in a row have one length and
  equal gaps to what they join, and matching labels share font size, baseline and position relative to their
  item (e.g. both arrows of Fig. 1(c) land on their panel titles from above). Measure the PNG to check.

- Symbols as in the text (user, 2026-12-01): a figure writes every symbol exactly as the manuscript's macros do:
  points italic capitals (J, A, B), vectors bold (c, p; the two tracked points are the contact point c(q) and the fingertip s(q)), frames calligraphic (F_base, F_prox), scalars italic
  with descriptive subscripts upright (q_req, Delta_prox), and the original hand $O$
  italic in labels, legends and axis titles too. A figure may show symbols the text only points to by its Fig. reference
  (user, 2026-12-02); it never labels a measured quantity with the symbol of a bound. The pads' gap is G everywhere: the gap equation states the
  requirement as G >= max 2[t - p_z(q)]_+ tan(q/2), the pole's depth written as the component p_z of p(q), never a separate z(q) (user, 2026-12-02), with no separate G_sym (user, 2026-12-01; the design SSoT keeps G_sym).

- Two measures, two names (user, 2026-12-01): the effect distortion E (how wrongly a redesign measures the
  interface's effect; Eq. error; named "effect error" before 2026-12-01, renamed as not intuitive) and the task deviation
  (how far a redesign's own outcome lies from O's under the same command and the original interface, median
  |Y_H - Y_O| / |Y_O|). Never a bare "error" or "errs" where either could be meant; not "dynamics error" (O's
  outcome is no truth, and only one outcome value is compared).

- Tables carry no description (user, 2026-11-27): the caption is a title only, with no definitions, conditions,
  footnotes or notes, and the row and column labels read on their own. What a reader needs to read the table
  (the measure, its sign, the task, the reference, how a row's condition differs) goes in the text that cites it.

### 6.1 Figure plan (user, 2026-11-24)

Font: Helvetica Light for figure text (bold and math italic in Nimbus Sans, which the Light cut lacks). Physical meaning first: no trend lines or Pareto fronts in figures, and no statistics except Fig. 4's per-task Spearman ρ (user, 2026-11-27: small, beside each Δ row, ρ(E, Δ_prox) and ρ(E, Δ_skel), one value per task over both contact models (each hand's E ranked within each model, the ranks averaged; user, 2026-11-27: the question is whether the principle holds, not per model), over the hands of the correlation; no p-values in a figure); p-values, the selection rule
and coverage retention go in the text. White background, thin technical linework, LaTeX-style math, restrained
colour: CFL / CoDe blue, 2R-remote amber, 2R-DD / reference grey, RCJ teal, pole purple; in Study 3 the three morphologies are CoDe blue, Skeleton teal, Coverage warm red. Final plots come from the
evaluator and the raw CSV/JSON (`paper/figures/fig_paper.py`), never from hand-drawn values.

| Figure | Role | Content |
|---|---|---|
| Fig. 1 | overview | the pipeline; see the Fig. 1 rule above |
| Fig. 2 | the pole (single column) | (a) achievable poles (CFL, RCJ, revolute); (b) the CoDe kinematic model on the CAD: pads, pivot clearance, t, G, Delta t, F_base, F_prox, s(q), c(q) and the pole p(q) (diamond), with dotted illustrative paths (caption: 'dotted: their paths in flexion', no ranges; user, 2026-12-02), one panel (user, 2026-12-02: the room/motion split was merged back); no new notation, no implementation-specific dimensions (e.g. interface thicknesses) |
| Fig. 3 | design validation (double column, about 50 mm) | layout (user, 2026-12-01): (a) the optimized geometry of each joint at 120°, 7 mm, 2 x 2 (evaluator: pads light, cylinder-holding surface dark, mechanism grey, extended + flexed); (b) the coverage scoring 3 x 1 beside it; on the right (c) the coverage dots of every condition above (d) the Δ_prox dots of every redesign with the fixed-axis bound dashed, each 1 x 3 in the same q_req columns |
| Fig. 4 | scientific validation (double column) | see the Fig. 4 rule above: four setpoint tasks (power-grasp hold, grasp acquisition, pad-turned dial, box pivot), E against Delta_prox and Delta_skel, point and hydroelastic rows |
| Fig. 5 | learned policies (single column) | see the Fig. 5 rule above: task deviation of CoDe, Skeleton and Coverage (and O across simulators) on cylinder rolling, fingertip dial and cube rotation |
| Fig. 2(a) bounds | every joint's achievable-pole region uses the same size rule as the CFL's design space (pivots on the link line within the finger; RCJ 2r <= 90 mm); no extra cap on any joint |
| Table I | the redesigns, simulators and commands | see the Table I rule above (Tables I and II merged, 2026-12-01) |

## 7. Numbers and their sources

To be filled before submission: every number in the abstract, the design studies, the experiment and the
conclusion, with the report or output file it comes from (`report/`, `design/output/`) and the commit.

| Number in the manuscript | Section | Source | Checked |
|---|---|---|---|

## 8. Revision and review

- **No defensive growth in revisions (user, 2026-12-02):** a revision answers a critique by fixing the claim, the evidence or a figure, not by adding sentences that pre-empt objections. Space is short: say only the core. An added sentence must replace one; a critique that needs more than that, or that asks for scope already stated, is logged as not taken. Defensive text from earlier rounds is removed when found.
- **Review form (user, 2026-11-28):** review rounds use `paper/orchestra/prompt_reviewer_rss_stage1.txt`, the RSS 2027 Stage 1 form (Value of Hypothesis 1-4, Feasibility of Conclusion 1-4, Extension Charter, desk-reject flags; Invite to Rebuttal / Reject). The old 1-10 prompt (`prompt_reviewer.txt`) is not the venue's form; its 6/6/6-to-5/5/5 history is a calibration artifact (see refinement_log). A hypothesis shaped by the results is legitimate and is labelled as such (user, 2026-11-28: "가설을 세우고 결과를 보고 수정하는 게 비겁한 게 아니다"): the manuscript never says "pre-registered" (user, 2026-11-28: it invites a demand for the registration record; state each hypothesis with what refutes it instead); H3 says the simulated policies suggested it, names the motion each task touches (the pads' relative motion, the fingertip's path, the proximal pad's place against the palm), and is fixed now for the Stage 2 hardware test. Never present a rule found after the results as fixed before them. No H1/H2/H3 labels (user, 2026-11-28): the Experiment opens by saying which Introduction contribution it checks and what would show it false, and the Results answer that. Since 2026-12-02 (user) the Experiment opens with three questions Q1-Q3 (distortion and its predictor; beyond preload and across settings; policies), states the predictions in a Setup paragraph, and answers one question per Results paragraph: the answer first, two or three key numbers, the rest in the figures and Table I. The Experiments section (user, 2026-12-03) opens from the Design's conclusion (whether preserving contact motion isolates the interface's effect and lets a policy be reused), then Q1-Q3 as a list, then 'preliminary results in simulation using MJWarp and Drake' with the physical prototype pointed to in Fig. 1(a) (Mingyo); contact models are introduced in the setup where each task needs them. The CoDe Hand prototype was built on 2026-12-02; Fig. 1 labels CoDe "CoDe (Ours)". The body never describes the design search's internals (pivot or pin heights, mount options, which variables are free): each redesign is "optimized over the linkage parameters for its objective" (user, 2026-11-28: "it's like opening a can of worms").

- Reviews follow the PaperOrchestra AgentReview step with Claude reviewers: three independent reviewers,
  the RSS Stage 1 prompt above verbatim, each reading the built PDF (for the figures) and its text.
  Reviewers see only the paper, no earlier reviews or repository files.
- Store each round as `paper/orchestra/reviews/vN_paper.txt` and `vN_r{1,2,3}.md`, and log the scores and
  the common critiques in `paper/orchestra/refinement_log.md`.
- During a revision round, commit and push both repositories after every revision (manuscript `main`,
  `cmd_framework` `feature/2dof-fe`). Commit messages are plain, without attribution lines. Never commit
  `INSTRUCTION.md` or `main.pdf`; figure PDFs and PNGs in the manuscript are committed.
