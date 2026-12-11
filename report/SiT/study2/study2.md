# Study 2: Contact morphology and representation

**Status: Planned.** Existing exploratory results remain in [experimental/](../experimental/). No final morphology or protocol is fixed.

**Question — How should contact be represented?**

Study 1 controls where the object contacts the hand. Study 2 asks which physical contact morphology can be represented faithfully and stably by inexpensive point contact.

## What we want to see

- How surface geometry, local thickness and collision representation affect contact generation, force–deformation response and contact wrench.
- Whether a limited calibration generalizes across object shapes, masses, loads, poses and contact locations.
- Whether contact remains stable during rolling, sliding, contact transitions and multi-contact interaction, without unnecessary collider proliferation.
- Whether a diagnosis-driven morphology improves physical fidelity and numerical stability at comparable manipulation capability and computational cost, relative to reasonably calibrated baselines.

## Stability criteria from controlled experiments

Numerical instability is judged first where the physical response is known, not in RL trajectories.

| Controlled experiment | What it shows |
|---|---|
| Constant-load indentation | Force oscillation, equilibrium stability |
| Step loading | Overshoot, settling, divergence |
| Constant-velocity sliding | Artificial force fluctuation |
| Rolling | Change and continuity of the contact manifold |
| Seam traversal | Contact loss, artificial force spikes |
| Opposing contacts | Multi-contact instability |
| Moving articulation | Stability of a moving contact interface |

For each experiment:

1. Define the physically expected response.
2. Measure the point-contact response with the Study 0 measurands, per physics substep.
3. Diagnose anomalies with a physical reference and timestep sensitivity.
4. Compare morphologies.
5. Fix the criteria Study 3 will use.

Thresholds are not chosen in advance. They are set from the controlled-experiment evidence and frozen before the final RL comparison.

Physical validation belongs here: measure baseline and redesigned pad force–deformation and, where feasible, dynamic and wrench responses. Use physical measurements or a validated physical reference for held-out calibration tests; agreement with hydroelastic alone does not establish physical fidelity. No assumption that flat, continuous or textured surfaces are universally best.
