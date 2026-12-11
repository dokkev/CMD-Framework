# Study 3: Learning-driven contact reliability

**Status: Planned.** Prior policy audits are motivation and exploratory evidence, not validation of the final design.

**Question — How much can we trust the contact?**

Test whether the interfaces selected in Studies 1 and 2 remain physically admissible and numerically stable when learned policies explore contact conditions beyond scripted tests.

## What we want to see

- Whether ordinary task policies encounter fewer physically invalid contacts and numerical instabilities, with comparable useful manipulation and training budget.
- Which remaining failures appear under policy exploration, and whether their causes can be isolated and addressed through morphology redesign.
- Whether the improvement persists across independent training seeds and relevant held-out conditions, without specialized anti-penetration rewards.
- Optionally, whether bounded adversarial RL discovers additional meaningful failure modes. Keep stress-test discoveries separate from task failure rates.

Do not infer exploitation from penetration or performance differences alone.

Study 3 emphasizes contact reliability; [Study 4](../study4/study4.md) emphasizes manipulation capability and learning performance. They may share trajectories and training runs. Keep numerical failures in the evaluation denominator and do not treat contact avoidance as reliability.
