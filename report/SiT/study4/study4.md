# Study 4: Manipulation capability

**Status: Planned.** Simulation-based RL evaluation; no physical manipulation or policy transfer outcome is assumed.

**Question — Can we still manipulate effectively?**

Study 3 asks whether learned contacts are reliable. Study 4 asks whether the redesigned contact interface remains useful for dexterous manipulation. Avoiding contact or restricting motion is not a successful design.

## What we want to see

- Task performance and learning curves under comparable training budgets, ordinary task rewards and independent training seeds.
- Useful manipulation across relevant tasks, object shapes and held-out conditions.
- Whether the redesigned interface preserves or improves task performance while reducing physically invalid contacts and numerical failures; report ordinary task success alongside success satisfying the Study 3 validity criteria.
- The trade-off between manipulation capability, contact reliability and computational cost.

Studies 3 and 4 may share policy training and evaluation trajectories; they answer different questions. Task selection, baselines and detailed protocols remain open.

Physical bridge fabrication and operation belong to Study 1; measured pad response and physical-reference validation belong to Study 2. Study 4 can be completed in simulation. Actual hardware manipulation and learned-policy sim-to-real transfer remain reach goals, not claims supported by simulation alone.
