# Stay in Touch — research reports

Direction: [North Star](../../paper-iros/north-star.md). The current study numbering is the report organization; older SiT 0–5 identifiers remain historical manuscript/experiment references until explicitly reconciled.

`report/KiT/` has its own Study 0–4. Outside this folder, and in any document that could mean either paper, write "SiT Study N" or "KiT Study N"; a bare "Study N" is only for text inside one paper's folder.

| Study | Question | Status |
|---|---|---|
| [Study 0](study0/study0.md) — Contact mechanics and numerical representation | How does MuJoCo/MJWarp generate and resolve contacts? | Formal analytical foundation; implementation-specific diagnostic closure pending |
| [Study 1](study1/study1.md) — Continuous contact coverage and load paths | Where should contact occur? | Formal study; core simulation evidence consolidated, mechanical closure pending |
| [Study 2](study2/study2.md) — Contact morphology and representation | How does contact morphology affect how faithfully and reliably inexpensive point contact represents contact? | Formal; established results in study2/, working record in experimental/study2_working.md |
| [Study 3](study3/study3.md) — Learning-driven contact reliability | How much can we trust the contact? | Planned; exploratory policy audits available |
| [Study 4](study4/study4.md) — Manipulation capability | Can we still manipulate effectively? | Planned; simulation-based RL |


## Robotics-first research and reporting principle

Stay in Touch is a robotic hand design and learning paper, not a contact mechanics or simulator benchmarking paper. Contact mechanics, collision diagnostics, hydroelastic comparisons and numerical analysis are tools for explaining and supporting robotics design decisions, not contributions by themselves.

Every study must deliver a reader-facing robotics result: a concrete design choice, an actionable guideline, or a clearly identified limitation that matters for building, training or using a robotic hand. State the practical question first, present the evidence, explain the mechanism only as far as needed, and conclude with what the designer should do differently.

| Study | Practical question the reader should be able to answer |
|---|---|
| 0 — Mechanics | What contact-model limitations should I account for when designing and training a hand? |
| 1 — Coverage | Where should I place compliant contact surfaces, and which rigid structures should I shield? |
| 2 — Representation | Should I use a convex, rounded-flat or wave pad, under what conditions, and why? What are the fidelity, stability, computational cost and physical utility trade-offs? |
| 3 — Reliability | Which interface makes learned manipulation less susceptible to physically invalid or numerically unstable contact? |
| 4 — Utility | Can I retain useful manipulation and learning performance with that interface? |

A study need not establish a universal winner; conditional guidance, negative results and unresolved trade-offs are valid when supported by evidence. Do not equate more contact points, object-dependent indentation or hydroelastic agreement alone with better robotic manipulation. Hydroelastic is a comparison model, not physical ground truth. Distinguish controlled contact evidence from learned-policy and hardware validation.

Start with sparse experiments. Expand only if the additional evidence can resolve an important design decision, test a plausible competing explanation, or establish the scope of a central claim. Preserve existing exploratory results and use mechanism-level results as supporting evidence. For each canonical study report, include a plain-language robotics takeaway, its supporting evidence, and its limitations; do not manufacture a recommendation before the evidence supports it.

- [Study 0 formulation](study0/formulation.md)
- [Study 1 formulation](study1/formulation.md)
- [Study 2 formulation](study2/formulation.md); working record [experimental/study2_working.md](experimental/study2_working.md), [evidence inventory](experimental/study2_evidence_inventory.md), [analysis](experimental/study0_analysis.md)
- Studies 3–4 contain research questions and desired observations only; protocols and conclusions remain open.
- Physical verification is distributed across Study 1 (bridge fabrication, loading and ROM) and Study 2 (pad response and fidelity). Studies 3 and 4 evaluate reliability and manipulation capability in simulation; actual hardware manipulation and policy transfer remain reach goals.
- **Two tiers.** `experimental/`: raw data first, with every detail needed to rerun or reanalyse (setup, versions, parameters, denominators, failures, paths); no conclusions beyond reading the tables. `studyN/`: leads with what will interest the paper's readers and what is new; raw tables may appear, with their sources in `experimental/` and `data/` cited.
- [Experimental records](experimental/): original track reports and ongoing exploratory work. Study 1 results are promoted into its own folder; source records remain for traceability, not as the canonical study report.
- [Data](data/) and [figures](figures/): shared canonical assets. Keep original paths for scripts and reproducibility.
- [Decisions](decisions.md), [hypotheses](hypotheses.md), [charter](charter.md); Studies 2–3 concurrent work: [experiment queue](queue.md), [cross-study findings log](findings_log.md).
