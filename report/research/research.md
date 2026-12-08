# Research: O, CoDe, Skeleton 공동설계 (2026-12-07)

**Track: research** (`design/scripts/research/`). Prototype, study와 섞지 않는다. 규칙도 결과도 서로 넘기지 않는다.

## 1. 설정

| 항목 | 값 |
|---|---|
| 메커니즘 | CFL, q_req 120°, PIP servo tilt [0, 45]° (`hardware/cfl_hw.yaml`) |
| pivot 지름 | 6 mm (A, A′, B, B′) |
| pad extension e | **0**: A″ = A + r_A, B″ = B − r_B. 실물 제작이 훨씬 쉬워서 정했다(사용자) |
| crossing bar | 폭 6 mm, 양쪽으로 최대 10 mm 휨, 가림이 가장 적은 휨 |
| 충돌 | linkage(A, B, B′ pin, A′ 축, bar A–B′)와 PIP servo는 검사하지 않는다(사용자). pad와 PIP servo, MCP servo는 검사한다 |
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

## 5. 다음: 모든 손 MA ≥ 0.4

`base.yaml`의 `goal.transmission.ma_min: 0.4`(`41701a8`, 사용자). 하나의 servo 명령으로 모든 손이 쥘 힘을 가지게 하려는 제약이다. search와 convergence front는 출발점으로만 쓴다. 먼저 `ma_quick`(200 × 300, seed 0)으로 제약을 만족하는 설계가 나오는지 본 뒤 `ma_convergence`(300 × 3000, seed 0–2)를 돌린다.

## 6. 재현

```
cd design
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset search --workers 6
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset convergence
python scripts/research/hardware/joint.py scripts/research/hardware/joint.yaml --preset ma_quick --workers 6
```

코드: `fb2e5d1`(목표). 수렴 런의 출발점 옵션은 그 다음 커밋이다.
