# Research: O, CoDe, Skeleton 공동설계 (2026-12-07)

**Track: research** (`design/scripts/research/`). Prototype, study와 섞지 않는다. 규칙도 결과도 서로 넘기지 않는다.

## 1. 설정

| 항목 | 값 |
|---|---|
| 메커니즘 | CFL, q_req 120°, PIP servo tilt [0, 45]° (`hardware/cfl_hw.yaml`) |
| pivot 지름 | **8 mm (A, A′, B, B′), prototype과 같다(2026-12-11, 사용자).** §3–6은 6 mm |
| pad extension e | **0**: A″ = A + r_A, B″ = B − r_B. 실물 제작이 훨씬 쉬워서 정했다(사용자) |
| pad 장착 | **링크 선에 붙인다(장착 깊이 0, 2026-12-10, 사용자).** contact face의 깊이가 곧 pad 두께다. pad가 자기 body의 pin housing과 겹치는 부분은 하드웨어에서 파내므로 그 쌍은 검사하지 않는다. 상대 body의 pin은 굽히는 동안 검사한다. 이전(아래 결과 전부)에는 자기 pin housing을 피하는 가장 얕은 깊이(6 mm pivot이면 3 mm)에 달았다 |
| crossing bar | 폭 6 mm, 가림이 가장 적은 휨. 2026-12-11부터 양쪽으로 최대 6 mm(prototype pad8_bow6과 같다). §3–6은 10 mm |
| 충돌 | **2026-12-11부터 prototype과 같이** A, B, B′ pin housing과 bar A–B′을 PIP servo body와 검사하고, A와 B끼리도 검사한다(사용자). §3–6에서는 linkage와 PIP servo를 검사하지 않았다. pad와 PIP servo, MCP servo, pad끼리는 검사한다. pad와 자기 body의 pin housing은 2026-12-10부터 검사하지 않는다(상대 body의 pin은 검사) |
| 손 | O(pad 3 mm)와 두께 5, 7, 9 mm마다 CoDe와 Skeleton 재설계, 모두 7개 |
| L_f | **모든 손 85–100 mm** (O 포함, 사용자). 이전에는 O 90 mm, 재설계 85–95 mm |
| 재설계의 pivot 높이 | A, B를 링크선 밖으로 둘 수 있다(`redesign.FREE_HEIGHTS`) |

## 2. 공동설계

O를 먼저 정하고 재설계하지 않는다. O와 6개 재설계를 한 번에 탐색해, **재설계가 적게 바뀌는 O**를 고른다(`hardware/joint.py`). 변화에 상한은 두지 않는다. 각 손은 자기 제약(충돌, γ, q_req)을 따로 지킨다.

목적은 두 개다(NSGA-II). 둘 다 사전식이다. 변화를 0.1 mm 단위로 세서 합하고, 같은 단위 안에서는 평균 C̄로 가른다.

- **CoDe:** 두께마다 max(Δprox, Δbase)의 합. 다음으로 O와 CoDe 손들의 평균 C̄.
- **Skeleton:** 두께마다 Δskel의 합. 다음으로 O와 Skeleton 손들의 평균 C̄.

여기서 Δprox는 proximal 면 기준에서, Δbase는 MCP 축 기준(F_1)에서 본 접촉점 경로의 최대 차이다. Δskel은 링크선 기준에서 본 손끝 경로의 최대 차이다. 모두 같은 q끼리 비교한다.

### 2.1 시도하고 되돌린 목표: 운동만 맞추기

CoDe 목표를 "경로를 시작점(q = 0)에서 겹친 뒤의 차이"로 바꿔 보았다(`bb14179`). 이 차이는 contact Jacobian의 변화에 해당하고, 시작점 offset v는 자유로 둔다. 9 mm에서 결과는 다음과 같았다(quick, seed 0).

| CoDe 9 mm | 경로 전체 | 운동만 | 시작 offset v | distal 면 법선 offset (q 30–120°) |
|---|---|---|---|---|
| max(Δprox, Δbase) 목표 | **2.32** | 2.45 | (0.9, 0.8) | ≤ 1.6 |
| 운동만 목표 | 4.54 | **1.01** | (3.9, 0.6) | 2.1–4.0 |

![whole path vs motion only](figures/code9_whole_vs_motion_2026-12-07.png)

되돌린 이유(사용자와 합의, `fb2e5d1`):

- **보정 문제:** 관절 명령으로 보정할 수 없는 offset이다. 모든 설계에서 φ = q라 PIP offset은 면 사이 각도를 바꾼다. MCP와 PIP를 함께 주는 offset은 MCP 축 둘레 회전만 지운다. proximal 면에서 MCP 축까지의 거리는 어떤 관절 offset으로도 바뀌지 않는다.
- **물체 고정의 문제:** 물체를 손 좌표에 두면 면을 따른 offset v_x도 distal 면의 법선 offset(v_x sin q)이 된다. Study 3에서 오차의 방향을 정한 것이 이 법선 offset이었다.
- **실험 근거:** 실험(Study 3, `docs/experimental/pr_mr.md`)에서는 max 형태(MO-Pad)가 pull-out, dial, pivot, cube 전이에서 가장 고르게 좋았다. Δ_contact만 최소화한 손(Pad-Pad)은 proximal 면 기준 과제에서도 MO-Pad에 졌다.

운동만의 차이(`change_code_h:motion_mm`)와 시작 offset(`change_code_h:start_mm`)은 기록만 한다.

## 3. Search 결과

`design/output/research/hardware/joint/search/front.csv`. NSGA-II, 개체 300 × 1000세대, seed 0–2, 각 30만 회 평가, seed당 약 25분. front에 54개 설계가 있다.

**seed별 CoDe 최고 설계**

| seed | O C̄ / MA / L_f | CoDe 5 / 7 / 9 mm max(Δprox, Δbase) | Skeleton 5 / 7 / 9 mm Δskel | 9 mm C̄ (CoDe / Skel) | 9 mm MA (CoDe / Skel) |
|---|---|---|---|---|---|
| 0 | 0.510 / 0.45 / 90.4 | 0.82 / 1.14 / 2.74 | 0.67 / 1.89 / 0.84 | 0.508 / 0.398 | 0.35 / 0.46 |
| 1 | 0.584 / 0.45 / 95.6 | **0.34 / 1.24 / 2.14** | 1.13 / 1.44 / 2.85 | 0.604 / 0.549 | 0.38 / 0.25 |
| 2 | 0.594 / 0.41 / 90.8 | 0.65 / **0.75** / 2.55 | **0.75 / 0.30 / 0.63** | 0.550 / 0.494 | 0.42 / 0.43 |

**seed별 Skeleton 최고 설계**

| seed | O C̄ / MA | CoDe 5 / 7 / 9 mm | Skeleton 5 / 7 / 9 mm |
|---|---|---|---|
| 0 | 0.561 / 0.41 | 0.88 / 0.81 / 3.42 | 0.44 / 0.85 / 0.64 |
| 1 | 0.690 / 0.26 | 0.32 / 1.97 / 3.23 | 0.54 / 0.65 / 0.64 |
| 2 | 0.602 / 0.40 | 0.65 / 0.90 / 2.54 | 0.74 / 0.35 / 0.65 |

- **CoDe:** quick(L_f 85–100, seed 0)보다 나아졌다. 세 두께의 합이 4.34에서 3.72 mm(seed 1)로 줄었다. 9 mm는 2.1–2.7 mm에서 멈춘다. proximal 면이 MCP 축에서 멀어지는 몫(9 mm에서 3 mm)이 Δprox와 Δbase에 나뉘어 들어가기 때문이다. CoDe 7, 9 mm 손은 A pivot을 링크선 위로 올려 pad를 깊이 단다.
- **seed 간 차이:** front 크기가 6–26개이고, seed마다 고른 O가 다르다. 아직 수렴하지 않았다.
- **L_f:** seed 1만 O를 95.6 mm로 골랐다. 나머지는 90 mm 근처다.
- **두 목적의 관계:** CoDe와 Skeleton은 서로 맞바뀐다. seed 1의 O는 CoDe가 좋고 Skeleton 9 mm가 나쁘다(Δskel 2.85, MA 0.25). seed 2의 O는 둘 다 무난하다.
- **C̄:** O의 C̄는 0.51–0.69다. 변화를 먼저 줄이는 목표이고 e = 0이라서, O 단독 탐색(0.75)보다 낮다.

seed 1 설계:

![seed 1 hands](figures/joint_search_seed1_code_hands_2026-12-07.png)
![seed 1 paths](figures/joint_search_seed1_code_paths_2026-12-07.png)

seed 2 설계:

![seed 2 hands](figures/joint_search_seed2_code_hands_2026-12-07.png)
![seed 2 paths](figures/joint_search_seed2_code_paths_2026-12-07.png)

## 4. Convergence 결과 (MA 제약 없음)

`design/output/research/hardware/joint/convergence/front.csv`. NSGA-II, 개체 300 × 3000세대, seed 0–2, 각 90만 회 평가, seed당 58–66분. search front 54개를 세 seed 모두의 출발점에 넣었다. front에 104개 설계가 있다.

| seed | 고른 기준 | O C̄ / MA / L_f | CoDe 5 / 7 / 9 mm (합) | Skeleton 5 / 7 / 9 mm (합) | 모든 손의 최소 MA |
|---|---|---|---|---|---|
| 0 | CoDe 최고 | 0.584 / 0.45 / 95.6 | 0.34 / 1.24 / 2.04 (3.63) | 0.72 / 1.10 / 2.84 (4.67) | 0.25 |
| 1 | CoDe 최고 | 0.584 / 0.45 / 95.6 | **0.28 / 1.23 / 2.04 (3.55)** | 0.73 / 0.85 / 2.65 (4.22) | 0.26 |
| 2 | CoDe 최고 | 0.584 / 0.45 / 95.6 | 0.34 / 1.24 / 2.04 (3.62) | 0.71 / 1.35 / 2.74 (4.80) | 0.25 |
| 0 | Skeleton 최고 | 0.605 / 0.40 / 90.9 | 0.64 / 0.95 / 2.55 (4.13) | 0.65 / 0.33 / 0.54 (1.52) | 0.33 |
| 1 | Skeleton 최고 | 0.605 / 0.40 / 90.9 | 0.63 / 0.85 / 2.55 (4.02) | 0.62 / 0.34 / 0.55 (1.51) | 0.34 |
| 2 | Skeleton 최고 | 0.598 / 0.40 / 90.9 | 0.63 / 0.85 / 2.54 (4.02) | **0.75 / 0.23 / 0.45 (1.43)** | 0.36 |

- **seed 간 일치:** 세 seed가 같은 O로 모였다. CoDe 최고는 search seed 1의 O(L_f 95.6)이고 합이 3.55–3.63 mm다. Skeleton 최고는 L_f 90.9의 O이고 합이 1.43–1.52 mm다. 다만 세 seed가 같은 출발점을 받았으니, 이 일치를 독립적인 수렴의 증거로 보기는 어렵다.
- **search 대비:** CoDe 합은 3.71에서 3.55 mm로, Skeleton 합은 1.68에서 1.43 mm로 줄었다. 9 mm CoDe는 2.04 mm에서 멈춘다.
- **MA:** 모든 손이 MA ≥ 0.4인 설계가 search와 convergence front 어디에도 없다. CoDe 5 mm는 front 전체에서 MA가 최대 0.38이다. 가장 낮은 손은 대개 Skeleton 7 mm다. CoDe 최고 설계는 Skeleton 9 mm의 MA가 0.25다.

## 5. 모든 손 MA ≥ 0.4

`base.yaml`의 `goal.transmission.ma_min: 0.4`(`41701a8`, 사용자). 하나의 servo 명령으로 모든 손이 쥘 힘을 가지게 하려는 제약이다. 제약 없는 search와 convergence front에는 이를 만족하는 설계가 없었다. 두 front는 출발점으로만 썼다.

- `ma_quick`(200 × 300, seed 0, 5분): 바로 만족하는 설계가 나왔다. CoDe 0.82 / 0.75 / 2.55 mm(합 4.12), Skeleton 0.64 / 0.35 / 0.55 mm(합 1.54).
- `ma_convergence`(300 × 3000, seed 0–2, seed당 64–70분, `design/output/research/hardware/joint/ma_convergence/front.csv`, 428개 설계).

| seed | 고른 기준 | O C̄ / MA / L_f | CoDe 5 / 7 / 9 mm (합) | Skeleton 5 / 7 / 9 mm (합) | MA CoDe 7 / Skel 7 | C̄ CoDe 7 / Skel 7 |
|---|---|---|---|---|---|---|
| 0 | CoDe 최고 | 0.605 / 0.41 / 90.8 | 0.65 / 0.74 / 2.44 (3.83) | 0.62 / 0.43 / 0.51 (1.57) | 0.56 / 0.40 | 0.548 / 0.515 |
| 0 | Skeleton 최고 | 0.613 / 0.40 / 90.8 | 0.74 / 0.85 / 2.55 (4.14) | 0.55 / 0.45 / 0.45 (1.44) | 0.55 / 0.40 | 0.556 / 0.519 |
| 1 | CoDe 최고 | 0.625 / 0.40 / 90.9 | 0.63 / 0.75 / 2.45 (3.83) | 0.54 / 0.35 / 0.55 (1.43) | 0.55 / 0.40 | 0.566 / 0.559 |
| 1 | Skeleton 최고 | 0.625 / 0.40 / 90.9 | 0.64 / 0.73 / 2.44 (3.81) | 0.53 / 0.35 / 0.55 (1.43) | 0.55 / 0.40 | 0.565 / 0.559 |
| 2 | 둘 다 최고 | 0.615 / 0.41 / 90.8 | **0.65 / 0.75 / 2.35 (3.75)** | **0.55 / 0.24 / 0.65 (1.44)** | 0.55 / 0.40 | 0.566 / 0.546 |

- **수렴:** 세 seed 모두 L_f 90.8–90.9 mm의 O로 모였다. CoDe 합은 3.75–3.83 mm, Skeleton 합은 1.43–1.44 mm다(seed 0의 CoDe 최고 설계만 1.57). seed 2의 설계가 두 목적 모두에서 가장 좋다.
- **MA 제약의 비용:** 제약 없는 convergence의 CoDe 최고(합 3.55, Skeleton 9 mm MA 0.25)보다 CoDe 합이 0.2 mm 크다. 7 mm는 거의 그대로다(0.75 mm).
- **7 mm의 대비:** CoDe 7은 Δcontact 0.75 mm, Skeleton 7은 Δskel 0.24 mm다. 하드웨어 후보로 쓴다.
- **CoDe 7의 구조:** PIP servo 축 A′이 O보다 7 mm 낮다(z 18.0 → 11.2). A와 B도 링크선 위로 3.5–3.7 mm 오른다. pad만이 아니라 proximal 링크(servo 마운트), distal 링크, bar를 바꾸는 손가락 모듈 교환이다. Skeleton 7은 A′을 거의 그대로 둔다(19.2).
- **MA 곡선:** CoDe 7은 MA가 0.55 이상으로 O(0.40–0.47)보다 높다. 같은 servo kp면 관절 강성이 O의 1.4–2.5배다(ma_quick 설계 기준). 하드웨어에서는 손마다 kp를 k_θ = K_Q / MA²로 맞춘다. Skeleton 7의 MA는 O와 거의 같다.

seed 2 설계:

![ma convergence seed 2 hands](figures/joint_ma_convergence_seed2_2026-12-08_hands.png)
![ma convergence seed 2 paths](figures/joint_ma_convergence_seed2_2026-12-08_paths.png)

## 6. Study 3 과제로 검증 (2026-12-08)

§5의 seed 2 설계(CoDe best이면서 Skeleton도 best)의 O, CoDe 5/7/9, Skeleton 5/7/9를 Study 3의 Drake 과제 다섯 개에 넣었다. 기준 O는 이 research O이고, 판정은 Study 3과 같다. 판정 1은 두께마다 E_CoDe < E_Skeleton인지, 판정 2는 여섯 손에 대한 ρ(E, Δcontact) > 0인지(정확 순열, 단측)이다.

- 손: `design/output/sim/study3/hands/cfl_q120_h3to{3_reso,N_rescode,N_resskel}.yaml`(`study3_hands.py`). 경로 오차는 1e-14 mm이다.
- 놓는 위치: e17 규칙으로 정했다. O의 두 pad가 원통에 닿고 모든 손의 pad도 닿는 곳만 남겼다(18곳).
- 각 손의 변화:

| 손 | Δcontact (mm) | Δskel (mm) | MA_wc |
|---|---|---|---|
| CoDe 5 / 7 / 9 | 0.65 / 0.75 / 2.35 | 2.55 / 4.29 / 6.47 | 0.40 / 0.55 / 0.43 |
| Skeleton 5 / 7 / 9 | 2.26 / 4.40 / 7.30 | 0.55 / 0.24 / 0.65 | 0.40 / 0.40 / 0.43 |

| 과제 | E CoDe 5/7/9 | E Skeleton 5/7/9 | 판정 1 | ρ(E, Δcontact), p | ρ(E, Δskel) | noise floor |
|---|---|---|---|---|---|---|
| 21 pull-out | 13.7 / 8.8 / 22.7% | 38.2 / 100.0 / 126.7% | 3/3 (Wilcoxon p ≤ 1.9e-5) | 0.89, 0.017 | −0.66 | 0.0% |
| 23 acquisition | 6.6 / 6.0 / 13.7% | 23.2 / 55.2 / 96.1% | 3/3 | 0.89, 0.017 | −0.66 | 0.3% |
| 29z fingertip disk | 4.5 / 19.0 / 35.7% | 8.2 / 40.3 / 69.4% | 3/3 | 0.94, 0.008 | −0.20 | 0.7% |
| 35 box pivot | 3.8 / 1.9 / 10.4% | 2.3 / 15.0 / 29.3% | 2/3 (5 mm 반대) | 0.83, 0.029 | −0.31 | 0.6% |
| 38 hook | 16.7 / 8.3 / 0.0% | 26.3 / — / — | 1/3 채점 가능 | 4손만 채점 | | 4.0% |

![E per hand](figures/study3_research_hands_E_2026-12-08.png)

- **결과 요약.** 네 과제(21, 23, 29z, 35)에서 판정 2가 성립했다(ρ 0.83–0.94, p < 0.03). 판정 1은 12번 중 11번 성립했다. 반대로 나온 한 번은 35 box pivot의 5 mm이고, E가 3.8%와 2.3%로 둘 다 작다. ρ(E, Δskel)는 모든 과제에서 음수였다. 즉 E를 설명하는 것은 fingertip 경로가 아니라 접촉 경로이다.
- **38 hook.** 판정 1과 ρ가 성립하지 않은 것은 Skeleton 7과 9가 손잡이를 아예 걸지 못했기 때문이다. Gate 0(놓은 뒤 걸려 있는지)을 통과한 곳이 32곳 중 2곳과 0곳이고, O는 20곳, CoDe는 16–26곳이다. 그래서 E를 계산할 쌍이 없다. 이는 E가 큰 것보다 더 심한 실패이다. CoDe는 세 두께 모두 손잡이를 걸었다. Skeleton 5도 다른 손보다 적은 12곳에서만 걸었고, 8쌍이 과하게 눌렸다. hook의 noise floor(4%)가 다른 과제보다 크므로, CoDe 9의 0%와 CoDe 7의 8%의 차이는 작게 읽어야 한다.
- 결론: research의 MA ≥ 0.4 설계에서도 Study 3의 판정이 그대로 재현된다. 하드웨어 후보(O, CoDe 7, Skeleton 7)의 7 mm 차이가 가장 크다. pull-out에서 8.8% 대 100%, hook에서는 Skeleton 7이 손잡이를 걸지 못한다.

재현(`sim/drake`):

```
cd design && python scripts/research/hardware/study3_hands.py --front ma_convergence --seed 2 --pick code
cd sim/drake && ./run_research.sh 6          # STUDY3_O=h3to3_reso, 21/23/29z/35/38 + O 잡음 런
uv run python research_e.py --out logs/research_e_pullout.json
uv run python research_tasks.py --out logs/research_tasks.json
```

## 7. Prototype 설정에서 O 5 mm 대 10 mm (2026-12-11)

설정을 prototype에 맞췄다: pivot 8 mm, linkage와 PIP servo 충돌 검사, bar 휨 6 mm 이하(§1). pad는 링크 선에 붙이고 e = 0이다. 손은 O(pad 5 mm)와 두께 10 mm의 CoDe, Skeleton 세 개다(`hardware/joint_5v10.yaml`). 목표는 §2와 같다: CoDe는 max(Δprox, Δbase), Skeleton은 Δskel을 0.1 mm 단위로 줄이고, coverage는 그 다음이다. 모든 손이 L_f 85–100 mm, q_req 120°이다.

먼저 O 5 mm에 10, 15 mm 재설계로 시도했다(`joint_5_10_15.yaml`, refine3까지 수렴). 15 mm 손은 coverage가 0.34–0.41에 그치고 distal 마디가 블록처럼 되어 쓸 수 없다고 판단해 뺐다(사용자). 그 런은 §1의 이전 pin 설정이다.

**런.** 무작위 시작으로는 quick(200 × 300)에서 실현 가능한 설계가 나오지 않았다. 그래서 손마다 따로 quick을 돌려(`cfl_hw_pins8_h5`, `_h10`) 세 손 조합을 출발점으로 넣었다(`joint_5v10/starts/front.csv`).

| 단계 | 설정 | seed | 시간 | front |
|---|---|---|---|---|
| search | 300 × 1000, 출발점 + quick front | 0–2 | seed당 12–13분 | 112 |
| refine | 300 × 1500, search front에서 시작 | 0–2 | 17, 124, 68분 (seed 0, 1, 2) | 126 |

`design/output/research/hardware/joint_5v10/{search,refine}/front.csv`. seed별 최솟값:

| 단계 | seed | max C_O | min CoDe 점수 | min Skeleton 점수 | min Δ CoDe 10 (mm) | min Δskel Skeleton 10 (mm) |
|---|---|---|---|---|---|---|
| search | 0 | 0.711 | 25.337 | 0.304 | 2.646 | 0.141 |
| search | 1 | 0.709 | 25.334 | 0.305 | 2.646 | 0.147 |
| search | 2 | 0.709 | 25.337 | 0.303 | 2.648 | 0.145 |
| refine | 0 | 0.719 | 25.325 | 0.298 | 2.640 | 0.147 |
| refine | 1 | 0.719 | 25.330 | 0.300 | 2.645 | 0.143 |
| refine | 2 | 0.722 | 25.328 | 0.302 | 2.638 | 0.149 |

세 seed의 차이는 CoDe 점수 0.005, Skeleton 점수 0.004이고, search에서 refine으로 0.01 이하로 줄었다. 수렴했다고 본다.

**최고 설계** (refine, seed 0, 재평가에서도 실현 가능):

| 설계 | 손 | C̄_pad | MA_wc | q_max | L_f (mm) | Δprox (mm) | Δskel (mm) |
|---|---|---|---|---|---|---|---|
| CoDe 최고 | O 5 | 0.700 | 0.41 | 178° | 97.7 | — | — |
| | CoDe 10 | 0.651 | 0.46 | 177° | 98.5 | 2.61 | 6.27 |
| | Skeleton 10 | 0.647 | 0.42 | 120° | 97.7 | 8.66 | 0.61 |
| Skeleton 최고 | O 5 | 0.716 | 0.40 | 179° | 97.1 | — | — |
| | CoDe 10 | 0.616 | 0.47 | 177° | 98.4 | 2.80 | 6.14 |
| | Skeleton 10 | 0.687 | 0.43 | 120° | 97.2 | 8.51 | 0.15 |

- **고정축 하한과의 비교.** 축을 그대로 두고 두께만 δ 바꾸면 접촉 경로는 120°에서 적어도 2·sin(60°)·δ = 8.7 mm(δ = 5 mm) 움직인다. Skeleton 10은 8.5–8.7 mm로 이 하한에 있다. CoDe 10은 2.6 mm로 하한의 30%다. 대신 fingertip 경로는 6.3 mm 바뀐다.
- **Coverage.** 5/10/15 런의 O(C̄ 0.55)보다 높다(0.70–0.72). 15 mm 손과 O를 공유하지 않게 된 것이 주된 차이다. 이 해석은 두 런의 O를 직접 비교해 확인하지 않았다.
- **MA.** 모든 손에 MA_wc ≥ 0.4 제약을 둔다(`base.yaml`, §5와 같다).

CoDe 최고 설계의 세 손 (`visualize.finger`):

![O 5](figures/joint_5v10_refine_bestcode_o_2026-12-11.png)
![CoDe 10](figures/joint_5v10_refine_bestcode_code_10_2026-12-11.png)
![Skeleton 10](figures/joint_5v10_refine_bestcode_skeleton_10_2026-12-11.png)

### 7.1 제작 파라미터 (Onshape용)

CoDe 최고 설계(refine seed 0)의 세 손이다. 좌표는 모두 **q = 0(펴진 자세)**, proximal 좌표계다: 원점 O = MCP servo 축, +x distal, +z dorsal, 단위 mm. 이 좌표대로 side-view 스케치를 그리면 된다. 출처는 `report/research/data/joint_5v10_refine_bestcode_params.json`이고, `design/scripts/research/hardware/build_params.py`로 만들었다.

**몸체 구성** (교차 four-bar A–B′–B–A′):
- palm: MCP servo, 축 O.
- proximal: O, A, A′, PIP servo body, proximal pad.
- bar A′–B: PIP servo horn에 A′에서 고정하고, B에서 pin으로 잇는다.
- bar A–B′: A와 B′ 모두 pin이다.
- distal: B, B′, C, distal pad.

**점 (q = 0)**

| 항목 | O 5 | CoDe 10 | Skeleton 10 |
|---|---|---|---|
| A (proximal, bar A–B′ pin) | (39.40, 0.00) | (37.20, -3.00) | (38.20, -0.30) |
| A′ (proximal, PIP servo 축) | (41.70, 14.60) | (37.20, 10.80) | (40.50, 16.40) |
| B (distal, bar A′–B pin) | (69.06, 0.03) | (71.62, 2.53) | (71.54, 0.01) |
| B′ (distal, bar A–B′ pin) | (61.56, 11.13) | (60.12, 8.63) | (62.04, 13.01) |
| C (fingertip, distal 링크선 끝) | (97.66, 0.03) | (98.42, 2.53) | (97.74, 0.01) |
| bar A–B′ 호 중점 | (50.93, 4.67) | (49.11, 1.92) | (50.12, 6.35) |
| bar A′–B 호 중점 | (56.79, 9.96) | (54.64, 7.64) | (56.95, 9.97) |

- 가공 치수는 0.1 mm grid에 있다. 대상은 A, A′(O 기준), bar 길이 \|A′B\|와 \|AB′\|, distal 링크의 B′ − B와 \|BC\|다. B와 B′은 이 치수로 다시 조립해 구한 값이라 grid 밖에 있다. 스케치에서는 위 치수를 주고, distal 링크선 B–C를 q = 0에서 수평으로 구속하면 B와 B′이 이 값으로 정해진다.
- 휨이 0이 아닌 bar는 호(arc)다. 끝점 두 개와 호 중점, 즉 3-point arc로 그린다. bar 폭은 6 mm다.

**길이와 각도**

| 항목 | O 5 | CoDe 10 | Skeleton 10 |
|---|---|---|---|
| \|OA\| | 39.40 | 37.32 | 38.20 |
| \|OA′\| | 44.18 | 38.74 | 43.69 |
| \|AA′\| | 14.78 | 13.80 | 16.86 |
| bar \|A′B\| (PIP servo horn에 고정) | 31.00 | 35.40 | 35.10 |
| bar \|AB′\| | 24.80 | 25.70 | 27.30 |
| B′ − B (distal 링크, x, z) | (−7.5, 11.1) | (−11.5, 6.1) | (−9.5, 13.0) |
| \|BB′\| | 13.40 | 13.02 | 16.10 |
| \|BC\| | 28.60 | 26.80 | 26.20 |
| \|B′C\| | 37.77 | 38.78 | 37.99 |
| L_f = \|OC\| | 97.66 | 98.45 | 97.74 |
| bar A–B′ 휨 (sagitta, A→B′ 왼쪽 +) | -1 | -1 | +0 |
| bar A′–B 휨 (sagitta, A′→B 왼쪽 +) | +3 | +1 | +2 |
| PIP servo tilt (°, dorsal) | 20 | 20 | 25 |

**Pad** (링크선에 flush, extension 0, 측면 사각형)

| 항목 | O 5 | CoDe 10 | Skeleton 10 |
|---|---|---|---|
| pad 두께 | 5 | 10 | 10 |
| proximal pad | x 9.50–43.40, z -5.00–0.00 | x 9.50–41.20, z -10.00–0.00 | x 9.50–42.20, z -10.00–0.00 |
| distal pad | x 65.06–97.66, z -4.97–0.03 | x 67.62–98.42, z -7.47–2.53 | x 67.54–97.74, z -9.99–0.01 |

- proximal pad는 x = 9.5(MCP servo 반지름)에서 A″까지, distal pad는 B″에서 C까지다. 윗면이 링크선이다. proximal은 z = 0, distal은 z = B_z다.
- pad가 자기 몸체의 pin housing(proximal: A, A′, distal: B, B′)과 겹치는 부분은 파낸다. 상대 몸체의 pin과는 굽히는 동안 충돌하지 않는다(검사함).

**Pin과 servo** (세 손 같음)
- pivot clearance 지름: A, A′, B, B′ 모두 8 mm.
- PIP servo body: 축 A′을 중심으로 한 반지름 9.5 mm의 반원과, 축에서 뒤로 25.5 mm 뻗는 D-shape 단면이다. 깊이(측면 방향)는 22 mm다. 뒤쪽은 −x 방향을 tilt만큼 dorsal로 든 쪽이다.
- MCP servo: 같은 D-shape이고, O를 중심으로 뒤쪽이 +z다.

**검증용 값** (Onshape 모델을 이 값과 맞춰 보면 된다)

| 항목 | O 5 | CoDe 10 | Skeleton 10 |
|---|---|---|---|
| C̄_pad | 0.700 | 0.651 | 0.647 |
| MA_wc | 0.41 | 0.46 | 0.42 |
| q_max (°) | 178 | 177 | 120 |
| γ 범위 (°) | 42–97 | 62–125 | 43–97 |
| bar A–B′ ↔ PIP servo 최소 간격 (mm) | 0.39 | 0.48 | 0.96 |
| pad 사이 최소 간격 (mm) | 5.19 | 4.35 | 0.07 |

- 모델에 없는 것: bar와 pad의 측면 배치(층), pad 폭, 나사와 베어링. 측면에서 다른 층에 있는 부품끼리는 충돌 검사를 하지 않았다.

## 8. 재현

```
cd design
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset search --workers 6
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset convergence
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset ma_quick --workers 6
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset ma_convergence --workers 6
python scripts/research/hardware/joint.py scripts/research/hardware/joint_5v10.yaml --preset search
python scripts/research/hardware/joint.py scripts/research/hardware/joint_5v10.yaml --preset refine
python scripts/research/hardware/build_params.py joint scripts/research/hardware/joint_5v10.yaml output/research/hardware/joint_5v10/refine/front.csv ../report/research/data/joint_5v10_refine_bestcode_params.json
```

코드: `fb2e5d1`(목표). 수렴 런의 출발점 옵션은 그 다음 커밋이다.
