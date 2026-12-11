# Research charter — Stay in Touch (CoDe 2)

Condensed from the user's directives of 2026-12-09 (three messages; the last one, "Stay in Touch: Contact-Centric Hand
Design for Sim-to-Real, simulation-based scientific investigation", governs) and the figure blueprint
(`paper-iros/figure_blueprint.html`).

**Definition of success.** A reproducible reduction in unacceptable numerical penetration achieved through a physically
realizable contact morphology on the fixed CoDe hand. Stronger: comparable manipulation capability, reduced sensitivity
to simulation settings, improved penetration-valid policy success, no added computational cost.

**Research questions.**
- RQ1 Where and why does nonphysical penetration occur (gaps, pad edges, sharp or thin geometry, normal changes,
  simultaneous contacts, object geometry, joint configuration, solver settings)? Do not assume the joint region dominates.
- RQ2 Can contact morphology reduce penetration under unchanged simulator settings? Relative weight of gap reduction,
  pad extension, edge rounding, envelope smoothing, physically justified thickness, residual-gap filling.
- RQ3 Does morphology reduce sensitivity to timestep, iterations, contact parameters, collision representation, speed,
  load?
- RQ4 Do independently trained policies on different morphologies differ in penetration-valid success
  (S_valid = P(success and d_max <= eps)) relative to task success S_task?

**Phases.** I audit existing rollouts with an independent checker; II minimal contact benchmark; III morphologies
M0–M3 on the fixed CFL; IV geometric explanation (Keep in Touch clearance relation, object-accessible gap, normal
variation |v_s| dt / R as a hypothesis); V numerical robustness and accuracy-cost; VI independent RL per morphology,
no penetration penalty in the primary comparison, counterfactual replay before any exploitation claim.

**Falsification to pursue.** Penetration mostly outside the joint region; edge rounding alone suffices; filler
unnecessary or harmful; extended pads worsen multi-contact; smaller timesteps remove the differences; collision-model
quality explains more than geometry; reduced penetration from reduced capability; simulator-specific effects.

**Claims to avoid.** Novelty of rounded collision geometry, continuous skin, the CFL, penetration detection, RL exploiting
simulators, or morphology affecting simulation fidelity in general. No first-ever claims. No real-world claims without
hardware data.

**Guiding lines.** A more complex mechanism can produce simpler contacts. Achieve continuity through kinematics, use
compliance only where necessary. Design contacts for learning, not merely for manipulation.
