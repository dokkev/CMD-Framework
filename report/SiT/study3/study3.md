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

## Discovery and validation loop

Studies 2 and 3 iterate rather than run in sequence:

1. **Study 2, design:** controlled contact experiments; morphology selection and stability criteria.
2. **Study 3, discover:** task RL, optionally bounded adversarial RL; failure modes the designer did not anticipate.
3. **Study 2, diagnose and redesign:** reproduce the failure in a minimal scene, identify the cause, change the morphology.
4. **Study 3, validate:** independent policies and evaluation conditions; check that the discovered weakness is actually reduced.
5. **Study 4, evaluate utility:** manipulation capability and learning performance.

Keep the trajectories that discovered a failure separate from the trajectories used for final validation, so the morphology is not overfitted to the failures it was redesigned against.

## Engineering prerequisite

The B-set finger-walk training IDs (V1B, V1CB, V1RB) are registered in `finger_walk/__init__.py`, but `env_cfg.py` lacks the matching finger-walk training configuration classes (the ball task has both train and eval configurations). Before Studies 3 and 4: add them, check configuration resolution and reset/step, and run a short PPO smoke test.

Study 3 emphasizes contact reliability; [Study 4](../study4/study4.md) emphasizes manipulation capability and learning performance. They may share trajectories and training runs. Keep numerical failures in the evaluation denominator and do not treat contact avoidance as reliability.
