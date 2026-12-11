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

## Interpretations moved from the experimental records (2026-12-11)

Verbatim from the track reports, where these readings first appeared; the raw tables stay in [experimental/](../experimental/). They are earlier readings, kept for traceability; where this study's main text differs, the main text holds.

### F2 — 읽기 (from `experimental/learning.md`)

- **continuous pad 정책의 침투는 학습 초반부터 있고 학습이 진행돼도 줄지 않는다.** 첫 체크포인트(199회)에서 이미
  rigid > 1 mm 스텝 49%, pad 관통 46%이고, 걸은 거리가 307 mm에서 489 mm로 늘어나는 동안 52–57%와 54–60%를
  유지한다. 학습이 덜 끝난 탓으로 보기 어렵다.
- **pad-void-pad 정책은 학습이 진행되며 침투가 줄었다**(rigid > 1 mm 스텝 13.8% → 8.8%, pad 관통 9.2% → 5.1%).
- **걸은 거리는 continuous pad 정책이 가장 길다**(489 대 400 mm, 평가 1024 환경). 침투가 많은 정책이 과제를 더
  잘한다.

### F2 — 다른 설명 (from `experimental/learning.md`)

- 시드 하나다. 시드 21(continuous pad)과 학습 연장 결과가 돌고 있다.
- 이 손들은 양방향 돔 pad다(올바른 pad인 B 세트가 아님). 지시대로, 격리된 벤치마크를 보기 전에는 새 형상을 RL에
  넣지 않았다.
- continuous pad 손의 "rigid" 침투는 대부분 pad를 뚫고 그 뒤의 형상에 닿은 것이다(pad 관통과 함께 나타남). 형상에
  드러난 rigid가 있어서가 아니라, 하중이 pad를 뚫는 경로(앞선 분석에서 원통 끝이 기울어 박히는 경우)로 보인다.
  이 해석은 접촉별 기록으로 확인해야 한다.
- 정책이 침투에 기대는지는 반사실 실험(F5: 접촉 강성, 완화 시간을 바꿔 같은 정책을 돌림)으로 가려야 한다.

