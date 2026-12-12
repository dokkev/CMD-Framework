# Track F — 강화학습과 물리적 타당성 (2026-12-10, 진행 중)

## F2. 학습이 덜 돼서인가, 학습된 행동인가

### 질문

앞서 continuous pad 손의 walk 정책이 pad-void-pad 손의 정책보다 침투가 훨씬 많았다(rigid > 1 mm 스텝 52% 대 8%).
이것이 학습이 덜 끝난 탓인가, 학습이 진행돼도 남는 행동인가?

### 방법

기존 학습(시드 20, 200회 반복 구간, 구간마다 평가 시드 94000/95000에서 1024 환경 평가)의 구간별 체크포인트마다,
같은 감사(64 에피소드, 시뮬레이터와 독립인 겹침 검사, `--contacts`로 접촉력 기록)를 돌렸다. 손은 양방향 돔 pad의
CoDe v1 세트(V1, V1C, V1R)이고, 학습 규약(보상, 관측, 네트워크)은 바꾸지 않았다. 스크립트
`sim/isaaclab/scripts/stay_in_touch/rl_checkpoints.py`, 데이터 `report/SiT/data/rl_walk_checkpoints.json`.

### 결과 (지금까지 감사가 끝난 체크포인트)

| 손 | 시드 | 반복 | 걸은 거리 [mm] | rigid > 1 mm 스텝 | PIP 부위 | MCP 부위 | pad 관통 스텝 | 혼합 스텝 | 조기 종료 |
|---|---|---|---|---|---|---|---|---|---|
| pad-void-pad | 20 | 199 | 257 | 13.8% | 5.5% | 10.7% | 9.2% | 28.3% | 12% |
| pad-void-pad | 20 | 398 | 350 | 10.0% | 3.6% | 7.3% | 7.0% | 20.4% | 2% |
| pad-void-pad | 20 | 597 | 387 | 8.5% | 2.9% | 6.2% | 5.8% | 20.8% | 2% |
| pad-void-pad | 20 | 796 | 400 | 8.8% | 2.6% | 6.8% | 5.1% | 17.2% | 3% |
| continuous pad | 20 | 199 | 307 | 48.7% | 31.5% | 28.6% | 45.7% | 60.5% | 23% |
| continuous pad | 20 | 398 | 421 | 57.0% | 45.4% | 28.6% | 60.3% | 65.8% | 16% |
| continuous pad | 20 | 597 | 468 | 52.9% | 42.4% | 24.5% | 54.3% | 61.2% | 12% |
| continuous pad | 20 | 796 | 489 | 52.3% | 43.8% | 21.9% | 54.8% | 59.2% | 12% |
| pad-joint-pad | 20 | 199 | 61 | 11.1% | 7.7% | 4.5% | 9.2% | 46.1% | 12% |

### 읽기

> 해석은 [SiT Study 3](../study3/study3.md#interpretations-moved-from-the-experimental-records-2026-12-11)로 옮겼다 (2026-12-11). 이 문서는 raw 데이터와 세부를 남긴다.

### 다른 설명

> 해석은 [SiT Study 3](../study3/study3.md#interpretations-moved-from-the-experimental-records-2026-12-11)로 옮겼다 (2026-12-11). 이 문서는 raw 데이터와 세부를 남긴다.

## F5. 같은 정책을 다른 접촉 강성에서 (반사실)

학습 때의 접촉 시간 상수(12 ms)를 6 ms(단단함)와 24 ms(무름)로 바꿔, 학습된 정책을 그대로 돌렸다(64 에피소드, 감사
포함). 데이터 `report/SiT/data/rl_walk_counterfactual.json`.

| 손 | 접촉 시간 상수 | 걸은 거리 [mm] | rigid > 1 mm 스텝 | pad 관통 스텝 | 조기 종료 |
|---|---|---|---|---|---|
| pad-void-pad | 12 ms (trained) | 405 | 8.8% | 5.1% | 3% |
| pad-void-pad | 6 ms (stiff) | 344 | 11.8% | 8.2% | 41% |
| pad-void-pad | 24 ms (soft) | 98 | 6.6% | 4.2% | 0% |
| continuous pad | 12 ms (trained) | 511 | 52.3% | 54.8% | 12% |
| continuous pad | 6 ms (stiff) | 348 | 46.8% | 49.3% | 64% |
| continuous pad | 24 ms (soft) | 339 | 55.0% | 59.7% | 2% |
| pad-joint-pad | 12 ms (trained) | 149 | 5.8% | 8.7% | 3% |
| pad-joint-pad | 6 ms (stiff) | 94 | 5.5% | 3.5% | 28% |
| pad-joint-pad | 24 ms (soft) | 21 | 6.9% | 10.3% | 0% |

- **세 정책 모두 학습 때와 다른 접촉에서 덜 걷는다.** 정책이 학습 때의 접촉 강성에 맞춰져 있다. 단단한 접촉에서는 조기
  종료(물체를 떨어뜨림)가 28–64%로 늘었다.
- **continuous pad 정책의 침투는 접촉 강성을 바꿔도 47–55% / 49–60%로 거의 그대로다.** 무른 접촉 때문에 생긴 침투가
  아니라, 접촉 강성과 무관하게 정책이 물체를 pad 속으로 밀어 넣는 행동이다.
- 걸은 거리가 줄어든 것만으로 "정책이 침투에 기댔다"고 말할 수는 없다. 접촉 강성이 바뀌면 정당한 접촉 동역학도
  바뀌기 때문이다(지시 F5의 주의). 침투가 거의 같은데 거리가 줄었다는 것은 오히려 거리 감소의 원인이 침투가 아닐
  가능성을 보인다.

### 다음

- 돌고 있는 것: pad-joint-pad 구간별 감사, continuous pad 시드 21, 세 손의 학습 연장(pad-joint-pad 3구간, 나머지 2구간).
- F5 반사실: 같은 정책을 접촉 강성 2배와 절반으로 돌려 걸은 거리와 침투가 함께 변하는지.

## S3-1. Study 3 exploratory pilot, cycle 1 (2026-12-11)

Driver `sim/isaaclab/scripts/stay_in_touch/run_s3_pilot.sh`; Isaac Lab environment (Newton 1.6.1, MuJoCo-Warp 3.12), commit b79a02c onwards. Task `CoDe-Finger-Walk-<hand>`: the finger walk unchanged (reward, observations, actions, PPO `FingerWalkPPORunnerCfg`, episode 10 s, control 30 Hz, physics 1/240 s), training contact model `pad13_condim4_v1`, multi-CCD from `CODE_MULTICCD`. Hands on V1E's base (continuous pad, flat bridges): V1EC (C), V1EFR (F), V1W (W). Planned: V1EC OFF, V1EC ON, V1EFR ON, V1W ON; seed 20; 200 iterations at 4,096 envs; evaluation 2 x 1,024 envs (eval seeds 94000, 95000, pad mu 1.3); penetration audit 64 envs (`audit_walk.py`, checked by `audit_check.py --pad_thick_mm 4`); contact usage 64 envs (`contact_usage.py`).

Outcome: V1EC OFF trained (1,627 s). The three multi-CCD ON runs failed at start-up: Warp CUDA error 2, out of memory at CUDA-graph creation (`sim/isaaclab/logs/train_2026-12-11_18-1*_*m1s20_seg1.log`).

### Peak GPU memory (5-iteration training runs, `run_s3_memory.sh`; data `data/study3_pilot_gpu_memory.json`; idle 989 MiB, 16,376 MiB total)

| Hand | Multi-CCD | 2,048 envs | 3,072 envs | 4,096 envs |
|---|---|---|---|---|
| V1EC | OFF | 7532 MiB | 10649 MiB | 13641 MiB |
| V1EC | ON | 10495 MiB | 15165 MiB | out of memory |
| V1W | OFF | 15633 MiB | out of memory | – |
| V1W | ON | out of memory | out of memory | – |

### V1EC, multi-CCD OFF, seed 20, 200 iterations, 4,096 envs (data `data/study3_pilot_V1ECm0s20.json`)

| Eval seed | Walked mm (mean; p10 / p50 / p90) | Goals per episode | Dropped | Touch share index / middle / ring |
|---|---|---|---|---|
| 94000 | 715; 637 / 732 / 796 | 33.8 | 0.023 | 0.175 / 0.008 / 0.124 |
| 95000 | 720; 639 / 734 / 800 | 34.0 | 0.018 | 0.176 / 0.008 / 0.123 |

Contact usage (64 envs, eval seed 94000, contacts read after each control step; in play 96.1% of env-steps):

| Quantity | median | p90 | p99 | max |
|---|---|---|---|---|
| Force-carrying pad contacts on the object | 3 | 3 | 5 | 8 |
| Total normal force on the object (N) | 0.29 | 3.07 | 33.9 | 67.8 |
| Deepest pad penetration (mm) | 0.10 | 0.77 | 2.19 | 5.24 |
| Object angular speed (rad/s) | 5.3 | 9.3 | 14.0 | 31.3 |
| Slip speed at force-carrying pad contacts, steps touching (mm/s) | 0.61 | 22.9 | 200 | – |

Slip > 5 mm/s: 27.9% of touching steps; > 20 mm/s: 11.0%. Rigid-geom contacts carrying force: 0.0% of steps. Contact-count changes: 19.4 /s.

Penetration audit (geometric, independent of the simulator's contacts; eps_pad 1 mm, eps_rigid 0.2 mm, pad thickness 4 mm; 18,927 live env-steps): C0 2.86%, C1 58.11%, C2 0%, C3 33.80%, C4 5.23%, C5 0%; episodes with a C3+ step 64/64. Pad overlaps beyond eps_pad within 3 mm of a pad end: 30.1% (the MCP cover pads nearly all).

### V1EC, multi-CCD OFF, seed 20, 200 iterations, 2,048 envs (the matched batch; data `data/study3_pilot_V1ECm0s20n2048.json`)

Walk evaluation (1,024 envs): 733 / 737 mm (eval seeds 94000 / 95000), dropped 0.012 / 0.010. Contact usage (64 envs): slip > 5 mm/s in 29.6% and > 20 mm/s in 12.4% of touching steps; normal force p99 66.8 N; pad penetration p99 2.79 mm; rigid contacts 0%. Audit (4 mm pads): C0 3.25%, C1 63.18%, C3 29.31%, C4 4.26%; 64/64 episodes with a C3+ step.

The rest of the matched pilot (V1EC ON, V1EFR ON, V1W OFF at 2,048 envs) was stopped by decision (2026-12-11: RL suspended in favour of cheaper screening).

## S3-2. Low-cost screening: the same motion on every face (2026-12-11)

Driver `sim/isaaclab/scripts/stay_in_touch/run_s3_cheap.sh`; data `report/SiT/data/study3_screen/` (eval, contact-usage JSON; audit-check summaries). Hands V1EC (C), V1EFR (F), V1W (W) on V1E's base, multi-CCD off / on (`CODE_MULTICCD`). A: the C-face walk policy (V1EC, multi-CCD off, 4,096 envs, 200 iterations, S3-1) run zero-shot: walk evaluation (1,024 envs, eval seed 94000, pad mu 1.3), contact usage (64 envs), penetration audit (64 envs, 4 mm pads). B: the scripted walk controller (`scripted_walk.py`, no learning): contact usage and audit.

| Hand | Multi-CCD | Policy: walked mm, dropped | Policy: slip > 5 / > 20 mm/s (touching steps) | Policy: Fn p99 (N), pad pen p99 (mm), spin p99 (rad/s), rigid | Policy audit C3 / C4 (%) | Scripted: walked mm, slip > 5, Fn p99 (N), pen p99 (mm) | Scripted audit C3 / C4 (%) |
|---|---|---|---|---|---|---|---|
| V1EC | OFF | 721, 0.02 | 0.28 / 0.12 | 32.3, 2.32, 13.9, 0.00 | 34.81 / 5.91 | 89, 0.00, 119.0, 1.15 | 24.02 / 0.00 |
| V1EC | ON | 716, 0.02 | 0.28 / 0.12 | 43.5, 2.22, 14.1, 0.00 | 34.05 / 4.92 | 80, 0.00, 107.5, 1.15 | 29.73 / 0.00 |
| V1EFR | OFF | 708, 0.03 | 0.28 / 0.12 | 34.1, 2.38, 14.1, 0.00 | 36.75 / 5.83 | 92, 0.00, 0.8, 1.15 | 25.39 / 0.00 |
| V1EFR | ON | 695, 0.04 | 0.29 / 0.12 | 30.0, 2.39, 14.2, 0.00 | 36.41 / 4.83 | 91, 0.00, 0.7, 1.15 | 24.22 / 0.00 |
| V1W | OFF | 49, 0.13 | 0.14 / 0.08 | 0.7, 2.68, 10.4, 0.00 | 27.98 / 4.48 | 2, 0.00, 0.7, 0.70 | 0.01 / 0.00 |
| V1W | ON | eval failed: Warp CUDA out of memory at 1,024 envs | 0.12 / 0.07 | 0.6, 2.68, 9.9, 0.01 | 29.32 / 2.43 | 2, 0.00, 0.7, 0.71 | 1.41 / 0.00 |

The C-face policy transfers to F and to multi-CCD on unchanged (695–721 mm, the same slip shares and audit classes); on W it does not walk (49 mm, 13% dropped) — a zero-shot policy's sensitivity, not evidence about W's representation. The scripted controller walks 80–92 mm on C and F and 2 mm on W in 10 s; its V1EC Fn p99 of 107–119 N against 0.7–0.8 N on the others is not explained (unchecked).
