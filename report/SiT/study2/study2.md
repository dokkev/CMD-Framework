# Study 2: Contact morphology and representation

**Status: Planned.** Existing exploratory results remain in [experimental/](../experimental/). No final morphology or protocol is fixed.

**Question — How should contact be represented?**

Study 1 controls where the object contacts the hand. Study 2 asks which physical contact morphology can be represented faithfully and stably by inexpensive point contact.

## What we want to see

- How surface geometry, local thickness and collision representation affect contact generation, force–deformation response and contact wrench.
- Whether a limited calibration generalizes across object shapes, masses, loads, poses and contact locations.
- Whether contact remains stable during rolling, sliding, contact transitions and multi-contact interaction, without unnecessary collider proliferation.
- Whether a diagnosis-driven morphology improves physical fidelity and numerical stability at comparable manipulation capability and computational cost, relative to reasonably calibrated baselines.

Physical validation belongs here: measure baseline and redesigned pad force–deformation and, where feasible, dynamic and wrench responses. Use physical measurements or a validated physical reference for held-out calibration tests; agreement with hydroelastic alone does not establish physical fidelity. No assumption that flat, continuous or textured surfaces are universally best.
