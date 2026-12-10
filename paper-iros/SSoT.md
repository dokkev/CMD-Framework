# Paper SSoT — Stay in Touch (IROS 2027 / arXiv)

What is decided for the second CoDe paper. It is separate from the RSS 2027 paper (*Keep in Touch*, `paper-rss/`), with
its own manuscript and claims; nothing here changes `paper-rss/SSoT/` or `paper-rss/`. Only decisions go here; open
questions are in `hypotheses.md`, the reasons in `decisions.md`.

## Scope (user directives and figure blueprint, 2026-12-09)

- **Title (working).** *Stay in Touch: Simulation-Aware Contact Morphology Design for Robotic Hands.*
- **Question.** Can physically realizable contact morphology reduce nonphysical object penetration in simulated
  dexterous manipulation, without making the manipulation less useful?
- **Thesis (user, 2026-12-09).** For sim-to-real, the shapes that produce unrealistic contacts should be prevented in
  the first place: the contact interface must be continuous, and the CFL is what makes a continuous interface
  realizable. A fixed-axis joint needs an object-facing gap of at least 2t tan(q/2) or a rigid knuckle at the surface;
  the CFL's pads approach each other as it flexes, so a short bridge closes the interface. The CFL and the clearance
  relation stay cited enablers (Keep in Touch), not contributions.
- **Philosophy.** Keep the hand fixed, redesign the contact. Same hand, same simulator, same learning algorithm,
  different pads. Do not solve difficult contacts in the solver: design them out.
- **Hand (user, 2026-12-09).** CoDe v1: the prototype (pivot 8 mm, pad extension 0, convergence run_004); driver links
  on both sides, coupler in the middle. Simulation (SiT 1–3) and hardware (SiT 4–5) use it.
- **Fixed.** The CoDe CFL finger (linkage, skeleton, actuation, joint limits, control interface), the simulator
  (MuJoCo-Warp in Isaac Lab primary; Drake optional corroboration), the RL algorithm (rsl_rl PPO as in Keep in Touch).
- **Varied.** Replaceable pad morphologies on the fixed CFL: M0 segmented (short pads), M1 extended, M2 extended and
  rounded, M3 extended with a simple compliant gap filler (M4 combined if needed). Refine after Phases I–II.
- **Primary target.** Nonphysical penetration (excess over a defensible deformation allowance, rigid intrusion,
  tunneling), measured by an independent geometric checker (`penetration_spec.md`), not the simulator's contacts.
- **Not in scope.** A new hand, simulator, contact solver, RL algorithm, compliant-mechanism research, filler
  optimization. No real-world transfer claim before SiT Study 4's data exist.
- **Hardware (user, 2026-12-09).** SiT Study 4: the continuous interface is built on the prototype finger and runs, and
  the real pad's compression curve is measured. SiT Study 5 (reach goal): sim-to-real transfer. The paper's claims
  are simulation fidelity plus realizability; transfer is claimed only with SiT 5's data
  (`docs/experimental/stay_in_touch/studies.md`).
- **Relation to Keep in Touch.** The CFL and the clearance relation (Keep in Touch Eq. 1) are enabling and cited, not
  contributions. Keep in Touch's contact-motion claims are not repeated.
- **Format.** About six pages, five primary figures (`figure_blueprint.html`: Fig. 1 problem, 2 design, 3 mechanism,
  4 numerical effort, 5 learning). The blueprint's plotted curves are hypothetical; final figures use measured data.

## Workspace

| File | Role |
|---|---|
| `charter.md` | The research charter (the user's directives, condensed) |
| `figure_blueprint.html` | The user's figure blueprint (schematic; not results) |
| `hypotheses.md` | Hypothesis register: status and evidence per hypothesis |
| `penetration_spec.md` | Violation classes and thresholds, fixed before comparisons |
| `decisions.md` | Research decision log (dated, with reasons) |
| `refinement_log.md` | Results and reviewer-perspective notes per iteration |
| `lit_review/` | Surveys and the literature matrix (`stay_in_touch_matrix.md`) |
| `docs/experimental/stay_in_touch/` | Experiment reports (playground until a result enters the paper) |
| `sim/drake/contact_*.py`, `sim/isaaclab/scripts/stay_in_touch/` | Scripts |

## Superseded

- 2026-12-08's scope (a design GUI that takes an interface mesh) is replaced by the above (user, 2026-12-09).
