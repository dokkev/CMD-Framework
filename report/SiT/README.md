# Stay in Touch — research reports

Direction: [North Star](../../paper-iros/north-star.md). The current study numbering is the report organization; older SiT 0–5 identifiers remain historical manuscript/experiment references until explicitly reconciled.

`report/KiT/` has its own Study 0–4. Outside this folder, and in any document that could mean either paper, write "SiT Study N" or "KiT Study N"; a bare "Study N" is only for text inside one paper's folder.

| Study | Question | Status |
|---|---|---|
| [Study 0](study0/study0.md) — Contact mechanics and numerical representation | How does MuJoCo/MJWarp generate and resolve contacts? | Formal analytical foundation; implementation-specific diagnostic closure pending |
| [Study 1](study1/study1.md) — Continuous contact coverage and load paths | Where should contact occur? | Formal study; core simulation evidence consolidated, mechanical closure pending |
| [Study 2](study2/study2.md) — Contact morphology and representation | How should contact be represented? | Planned; exploratory evidence available |
| [Study 3](study3/study3.md) — Learning-driven contact reliability | How much can we trust the contact? | Planned; exploratory policy audits available |
| [Study 4](study4/study4.md) — Manipulation capability | Can we still manipulate effectively? | Planned; simulation-based RL |

- [Study 0 formulation](study0/formulation.md)
- [Study 1 formulation](study1/formulation.md)
- Studies 2–4 contain research questions and desired observations only; protocols and conclusions remain open.
- Physical verification is distributed across Study 1 (bridge fabrication, loading and ROM) and Study 2 (pad response and fidelity). Studies 3 and 4 evaluate reliability and manipulation capability in simulation; actual hardware manipulation and policy transfer remain reach goals.
- [Experimental records](experimental/): original track reports and ongoing exploratory work. Study 1 results are promoted into its own folder; source records remain for traceability, not as the canonical study report.
- [Data](data/) and [figures](figures/): shared canonical assets. Keep original paths for scripts and reproducibility.
- [Decisions](decisions.md), [hypotheses](hypotheses.md), [charter](charter.md).
