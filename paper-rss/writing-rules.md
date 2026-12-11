# Writing rules — Keep in Touch manuscript (RSS 2027)

How the manuscript is written: format, section order, words, symbols, figures, review. What the paper says is
in `SSoT.md` and is not repeated here. Rules for any paper are in the shared `~/workspace/claude-common/paper/general-paper-guideline.md`; this file wins
where they differ. Each rule's dated history: `report/KiT/legacy/ssot_2026-12-10/writing-rules.md`.

## 1. Precedence and sync

| Order | Source | Decides |
|---|---|---|
| 1 | `paper-rss/north-star.md` | the direction: problem, question, contributions, stated limits |
| 2 | `paper-rss/SSoT.md` | the mathematics, what each experiment verifies, the numbers |
| 3 | this file | how this manuscript says it |
| 4 | `~/workspace/claude-common/paper/general-paper-guideline.md` | how any paper says it |
| 5 | the manuscript (`../ContactCentricDesign-RSS2027`) | — |
| 6 | `paper-rss/orchestra/` inputs (`idea.md`, `experimental_log.md`) | — |

- When a higher source changes, the lower ones are fixed to match, in this order.
- If a higher source contradicts itself, flag it; do not pick one reading silently.
- A rule here overrides any note, memory or session. Change this file first, then the manuscript.

## 2. Format and build

- Stage 2 paper: at most 8 pages, references excluded; due 2027-04-16, supplementary zip (100 MB) 2027-04-19;
  it executes the Extension Charter (2027-02-26). The submitted Stage 1 abstract is manuscript commit
  `de2f6c0` (#2112). Template: RSS (IEEEtran, natbib `plainnat`), anonymous.
- The only LaTeX copy is the private repo `dokkev/ContactCentricDesign-RSS2027`, synced with Overleaf and cloned
  at `../ContactCentricDesign-RSS2027`: pull before editing; `paper-rss/sync.sh` syncs figures, tables and bib.
- Local build: `conda run -n tex tectonic -X compile main.tex --outdir <scratch dir>`. Tectonic ignores `times`
  and falls back to the wider Latin Modern (about one page more): for page counts and review PDFs build a copy
  with `\usepackage{times}` replaced by `\usepackage{fontspec}\setmainfont{Nimbus Roman}` and `\mingyo` emptied.
  The submission PDF is the Overleaf (pdfLaTeX) build; check page breaks on the rendered PDF after edits.
- Bibliography: cite only entries of `paper-rss/lit_review/refs.bib` (verified, with URLs); the manuscript's
  `references.bib` is copied from it without URL or DOI fields.
- Dummy content: a figure or number not yet measured carries a visible DUMMY mark in the figure and `\dummy{}`
  (red) in the text. No PDF leaves the repository with a dummy: replace it by its measurement or remove it.

## 3. Where each section tells its part

Sections: I Introduction, II Related Work, III Contact-Centric Design, IV Experiments (Setup, Results,
Hardware), V Conclusion.

- **Abstract**: problem; the proposal (what it preserves), then the method in a second sentence ('center of
  rotation', no 'pole'); results in order, each from its own experiment and not run together.
- **Introduction**: ¶1 opens from general manipulation and contact interfaces, never from learning-oriented hand
  platforms; the cause is a clause, not its own sentence. ¶2: control-side remedies, then the hardware choice as
  a structural argument about pin joints with one headline number; ends on the paper's question. ¶3: the insight,
  CoDe, the cost of leaving the skeleton free (one or two sentences), the hand; no conceding sentence, no
  derivation. ¶4: three contributions as a list, without 'pole', 'simulation', 'setpoints' or 'as designed'.
  "The joints and links" stands for the kinematic layout; no new term for it.
- **II Related Work**: one paragraph: prior designs, what others adapt instead (hand, policy, interface), ours.
- **III-A** (principle), after an opening that states the goal in a sentence or two without the pole: thick
  interfaces need a gap → the pole → clearance → the same pole sets contact motion → so the skeleton changes →
  so the CFL. Classical kinematics is cited, never claimed. No Delta definitions.
- **III-B** (formulation): the CFL finger, then a formulation not tied to one mechanism: coverage, the three
  Delta (one point seen from one frame), one design problem with three objectives. Objectives are aims, not
  results. Design variables, constraint details and how a redesign is picked from its front are not in the text.
- **III-C** (evidence): does not repeat A's kinematics; clearance first, then contact motion with the fixed-axis
  bound beside Fig. 3(d). The figure shows the result, the text says what it means; closes on both requirements.
- **IV opening and Setup**: the paper's question (mirrors Introduction ¶2), Q1-Q3, the simulators, the prototype
  (Fig. 1(a)). The Setup is compressed least, since effect distortion is new to the reader: defined in two
  steps (the effect on each hand, then the comparison with $O$'s) and read once in plain words. Contact models
  are introduced where a task needs them. Predictions cover Q1 and Q2 only.
- **IV Results**: one paragraph per question, its title a claim: the answer first, two or three key numbers, the
  rest in the figures and Table I, a take-home sentence last. Q3 describes the task-to-contact mapping and never
  calls it predicted; Skeleton winning the fingertip dial is the principle, not an exception. Never claim that
  CoDe preserves every task-relevant contact. The Hardware subsection follows the simulated Results (dummy, §2).
- **V Conclusion**: two paragraphs. First: the problem in high-level terms, CoDe's principle, what the results
  support, what it enables; no restating of Q1-Q2's mechanism, no outlook to palms, thumbs or grippers.
  Second: the limits stated by us, the next step in broad strokes, and what would challenge the principle.

## 4. Words and symbols

### 4.1 Never written in the manuscript

| Not written | Written instead |
|---|---|
| Study 0-4 (also in titles, captions) | name what the part shows; refer by Sec./Fig. |
| C1, C2, P1, H1-H3, R-claims, a "Hypothesis" label | the claim in words; an expectation in prose with what would challenge it. Q1-Q3 are labels only inside the Experiments |
| relative contact trajectory, RCT, contact(-surface, -centric) kinematics, skeletal motion/kinematics | contact motion, skeleton motion |
| contact Jacobian, for what CoDe preserves | contact motion. Allowed only in Q2, in its control sense ($\tau=J^\top\mathbf f_c$) |
| 'pole' in the abstract, Introduction, contributions; polycentric; instantaneous center | 'center of rotation' there; the finite-displacement pole is defined in III-A, afterwards only 'pole' |
| MO-Pad, MRM, R, U, SK, Pad-Pad, Palm-Pad, Palm-Tip, S2F, Conventional; 2R-DD, 2R-remote | CoDe, Skeleton, Coverage, $O$; at-joint, remote (and RCJ, CFL) |
| 'pad' for what is swapped or compared | (contact) interface; 'pad' only for the physical surfaces on the phalanges |
| near/far pad; soft pad; FEM pad; crowned; block | proximal/distal pad; compliant ('soft contact' as Table I's row name); 'deformable pad' only for the FEA-simulated pad; convex; the task names of §4.2 |
| error, errs, dynamics error, effect error; degradation; 'cannot be retuned' | effect distortion or task deviation (a difference from $O$'s score), never a bare 'error'; policies 'are not adapted' |
| pre-registered; heuristically | timing only: 'fixed from design metrics before any simulation', with no rule or value |
| predicted (Q3); validate; 'the ordering persists'; absorb; undistorted; noise (for $O$ under a perturbed command) | the mapping described; support / 'would challenge'; 'lowest median distortion across the tested …'; compensate for; minimal distortion; a reference |
| 'predicts nothing'; Holm, confidence intervals | 'no significant correlation'; 'after controlling for' (partial); a correlation with its n and p |
| 'the effect belongs to the interface (alone)' | the effect is relative to the original hand and control; a redesign or adapted policy 'adds variation' |
| 'a real hand does not observe'; 'null space', 'internal forces'; preload | 'requires contact-force feedback unavailable from joint sensing alone'; 'do not uniquely determine' |
| a mechanism synthesis method; 'room' in the Design; contact morphology; 'illustrative' in a caption | optimization problems solved by evolutionary search; interface clearance; —; say what the panel shows |
| pivot (pin) placement as a design variable, selection margins, mount options | each redesign is 'optimized … for its objective' |

### 4.2 Terms (define once, never vary; definitions in `SSoT.md` §1-§7)

| Term | Use |
|---|---|
| contact interface; contact motion / skeleton motion; coverage | what changes (thickness in words); what is kept / the comparison, glossed once as how the contact surfaces / the links move; how much of both pads can hold an object (no 'pad coverage') |
| effect distortion $E$ / task deviation | two measures, two names: how wrongly a redesign measures the interface effect / how far its own outcome lies from $O$'s. $E$ of 50% is never read as a performance loss |
| CoDe / CFL | CoDe is the method, the hand and the contact-preserving redesign; the mechanism is the 'crossed four-bar linkage (CFL)'. `\ourmethod{}` (small caps) everywhere incl. abstract and headings, `\ourhand{}` for the hand; plain "CoDe" on the submission form |
| CoDe, Skeleton, Coverage, $O$; at-joint, remote, RCJ, CFL | the three redesigns, each named after its objective, and the original hand, the reference because the control is designed for it; the four mechanisms, RCJ and CFL spelled out at first use |
| task names | power-grasp hold (outcome: the pull-out load), grasp acquisition, pad-turned dial, box pivot; cylinder rolling, fingertip dial turning, cube rotation. Same in text, Table I, Figs. 4-5 |
| simulators | MuJoCo Warp (MJWarp) in Newton, Isaac Lab and Drake, named and cited; hydroelastic glossed once |

### 4.3 Symbols

- Main symbols: $q$, $q_{\mathrm{req}}$ ('required flexion'; never $q_{\max}$), $t$ (contact-surface depth, never
  merged with interface thickness), $\Delta t$ (the change in $t$, never the pad-thickness change), $G$,
  $\mathbf p(q)$ with depth $p_z(q)$, $\mathbf c(q)$, $\mathbf s(q)$, $C(q)$ and $\bar C$ (no 'pad' subscript),
  $\ell(q)$, the three $\Delta$, $D_H$, $E$, $Y_H$. Everything else is local to its derivation.
- Not in the text: $L_f$, $e_H$ (no signed distortion; a sign reversal is told with the outcome changes),
  $G_{\mathrm{sym}}$, $z(q)$, mount depth $d$, $A''$, $B''$, $\pi_O$, $D_c$, $D_s$, sets $K$, $F$, $F'$.
- Analysis documents and data keys keep their own names (`d_contact`, `d_mcp`, Pad-Pad, …).

## 5. Writing (this manuscript)

- A design-principle paper: the principle and what follows from it are the contributions.
- No implementation detail (finger length, stiffnesses, thresholds, seeds, grids, placement counts, each
  redesign's $\Delta t$, pin heights, the search's free variables): it goes to a future appendix or supplement.
- No design history: a choice is stated with its reason (e.g. $\Delta_{\mathrm{base}}$ in CoDe's objective),
  never with the result of the version without it. A rule found after the results is never presented as fixed
  before them. Rebuttal-only material stays in `orchestra/refinement_log.md`.
- Voice: in Design and Experiments the subject is the design, the mechanism or the analysis. New text follows
  the existing sentences' style: no semicolons in prose.
- Titles: Design subsections name the designed part. Headings: `\subsection` everywhere; `\paragraph` run-in
  heads only in the Experiments' Setup and Results; never `\emph{Tasks.}`-style heads.
- When the page limit forces cuts, cut from the Design first. Do not claim beyond the limits of `north-star.md`.

## 6. Figures

General rules: the shared general paper guideline §5. This manuscript's production:

- Draw at print size, include at scale 1: 3.45 in (column), 7.16 in (page); labels 6-7 pt, Helvetica Light (bold
  and math italic in Nimbus Sans). Prefer column floats; define a float in the section that discusses it.
- Scripts in `paper-rss/figures/` write into the manuscript's `figures/` through `pngout.save_figure`:
  `<name>.pdf` (included) and `<name>.png` (opaque preview). No RGBA image enters a figure (flatten first);
  fonts embed as TrueType; plots with many points stay raster.
- Plots come from the evaluator and committed data (`report/KiT/study*/data`), never hand-drawn values; long
  computations are cached under `design/output/paper/` (git-ignored).
- Hand, finger and sensor images: CAD renders (`fetch_cad.py`), renders of the Isaac Lab visual USD, or the
  prototype photo; Drake task renders of `report/KiT/study3/figures` are allowed, Drake finger renders are not.
- Physical meaning first: no trend lines, fit lines or Pareto fronts; no statistics except Spearman $\rho$ in
  Figs. 4-5 ($^*$ for $p<0.05$ in Fig. 4). White background, thin linework, restrained colour: CFL/CoDe blue,
  remote amber, at-joint and $O$ grey, RCJ teal, pole purple; among redesigns Skeleton teal, Coverage red.
- Symbols exactly as the text's macros (points italic capitals, vectors bold, frames calligraphic, descriptive
  subscripts upright, $O$ italic). A figure never labels a measured quantity with the symbol of a bound.
  Captions say what each panel shows, without implementation-specific dimensions.
- Before submission, on the Overleaf PDF: `pdfimages -list` shows no `smask`; `pdffonts` shows every font
  embedded and no Type 3.

### 6.1 Figure plan

| Item | Role | Content |
|---|---|---|
| Fig. 1 (column) | overview pipeline | (a) the prototype as the original hand, its joint, a policy learned on it; (b) new interface; (c) redesign, Skeleton against 'CoDe (Ours)', $O$ dashed; (d) the same policy transferred. Caption without symbols, simulators or numbers; no pointer to Fig. 5 |
| Fig. 2 (column) | the pole | (a) poles each mechanism can reach, every region under the same size rule as the CFL's design space; (b) the CFL finger on the CAD at $q=0$ with $t$, $G$, $\Delta t$, $\mathbf c$, $\mathbf s$, $\mathbf p$ and dotted paths. 'CFL (ours)' bold |
| Fig. 3 (page) | mechanism comparison | (a) each mechanism's optimized geometry; (b) the coverage scoring; (c) coverage of every condition; (d) $\Delta_{\mathrm{prox}}$ of every redesign with the fixed-axis bound dashed; infeasible marked. 'CFL (ours)' bold |
| Fig. 4 (page) | the principle, not a three-hand comparison | per setpoint task: renders, then a point row (circles) and a hydroelastic row (diamonds) of $E$ against $\Delta_{\mathrm{prox}}$ and $\Delta_{\mathrm{skel}}$; correlation set grey, the three redesigns in colour; $\rho$ above each panel. Caption says 'follows … more closely' |
| Fig. 5 (column) | learned policies | task deviation per task, rows MJWarp (trained) and Drake (hydroelastic solid, point light), $O$'s own cross-simulator deviation in grey; $\rho$ under each title. Five seeds that learned the task: a seed failing the validity gate is replaced by the next |
| Fig. 6 (page) | hardware, DUMMY until measured | (a) bench and finger modules; (b) tracked contact motion over the model; (c) pull-out $E$, hardware beside simulation; (d) policy task deviation per finger (`fig6_hardware.py`) |
| Table I | the 7 mm redesigns | change from $O$; $E$ in the hold by simulator, contact model and command; task deviation of the setpoint tasks. Generated by `fig_paper.table` into `sections/table_robust.tex`; caption is a title; no daggers or pair-count subscripts |

## 7. Numbers and their sources

Every number in the manuscript has a source file and key in `paper-rss/orchestra/numbers_audit_v63.md`; the
numbers themselves are in `SSoT.md`. A new or changed number enters `SSoT.md` and the audit before the
manuscript, and its data is committed under `report/KiT/study*/data`.

## 8. Revision and review

- No defensive growth and the general review-round rules: the shared general paper guideline §6.
- A round has three independent Claude reviewers, each given `paper-rss/orchestra/prompt_reviewer_rss_stage1.txt`
  verbatim (the venue's form; never the 1-10 `prompt_reviewer.txt`), the built PDF (Nimbus Roman build, §2) and
  its text. Reviewers see only the paper: no earlier reviews, no repository files.
- Store each round as `paper-rss/orchestra/reviews/vN_paper.txt` and `vN_r{1,2,3}.md`; log the scores and the
  common critiques in `paper-rss/orchestra/refinement_log.md`.
- During a revision round, commit and push both repositories after every revision (manuscript `main`,
  `cmd_framework` on its working branch), with plain commit messages and no attribution lines.
- Never commit `INSTRUCTION.md` or `main.pdf`; the manuscript's figure PDFs and PNGs are committed.
