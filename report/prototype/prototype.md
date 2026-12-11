# CoDe prototype: 단일 목적, 휘는 bar, AB′–servo 충돌 (2026-12-06)

**Track: prototype optimization** (`design/scripts/optimize/prototype/`). Study·research와 섞지 않는다(repository README, "Two optimizations: prototype and study"). 이전 결과(`report/KiT/code_prototype_2026-11-19.md`, C̄ 0.720 / MA 0.448)는 pivot 지름, bar 모델, 충돌 규칙이 달라 숫자를 바로 비교하지 않는다.

## 1. 바뀐 설정

| 항목 | 이전 | 지금 (`config.yaml`) |
|---|---|---|
| 목적 | C̄_pad, MA_wc (2목적) | **C̄_pad 하나** |
| MA | 목적 + 하한 0.2 | **하드 제약 MA_wc ≥ 0.4** |
| pad extension e | 끝 위치 탐색 (pivot 거리 ≤ 15 mm) | **e = 0 고정**: A″ = A + r_A, B″ = B − r_B |
| crossing bar (A–B′, A′–B) | 선, 직선 | **폭 6 mm**, 양쪽으로 최대 5 mm 휨, 가림이 가장 적은 휨 |
| A–B′와 PIP servo | 다른 층 (검사 안 함) | **같은 층**: [0, q_req]에서 servo body와 겹치면 안 됨. A–B′의 휨은 servo를 피하는 것 중에서 고른다 |
| pivot 지름 | 8 mm | 6 mm (run에서 `--set`) |
| 최적화 | NSGA-II, SMS-EMOA | GA, NSGA-II × seed 0–2; search 최대 1000세대, 150세대 동안 개선이 없으면 멈춤 |

그대로 둔 것: pad 두께 4 mm, 두 contact face를 한 깊이에 정렬, L_f 89–91 mm, q_req 150°, γ ∈ [30°, 150°], PIP servo tilt 15°, 원기둥 기준 C̄_pad(Q_eval = 90°, 120°, 150°).

pad와 bar의 충돌은 검사하지 않는다(사용자 결정). bar가 pad 면을 가리는 부분만 C̄에서 뺀다.

## 2. MA 하한과 pad extension sweep

e = 0, 2, …, 12 mm마다 (C̄, MA_wc) 2목적 front를 구했다(NSGA-II, seed 0, 1000세대, MA 하한 없음). 각 MA 하한에서의 최대 C̄는 그 front에서 읽는다. MA 하한마다 단일 목적 run을 따로 돌린 것과 같은 결과다.

![MA floor and pad extension sweep](figures/ma_extension_sweep_2026-12-06.png)

| MA 하한 \ e (mm) | 0 | 2 | 4 | 6 | 8 | 10 | 12 |
|---|---|---|---|---|---|---|---|
| ≤ 0.35 | 0.671 | **0.685** | 0.675 | 0.658 | 0.633 | 0.593 | 0.536 |
| 0.40 | 0.671 | **0.679** | 0.675 | 0.656 | 0.633 | 0.580 | – |
| 0.45 | 0.661 | **0.665** | 0.658 | 0.644 | 0.629 | 0.577 | – |
| 0.50 | 0.617 | 0.627 | **0.629** | 0.621 | 0.606 | 0.573 | – |
| 0.55 | 0.549 | 0.566 | 0.581 | **0.583** | 0.571 | 0.530 | – |
| 0.60 | 0.419 | 0.440 | 0.457 | **0.472** | 0.461 | 0.455 | – |

- **MA:** 하한 0.4까지는 C̄가 거의 그대로다. 0.45부터 줄기 시작하고, 0.5를 넘으면 빠르게 떨어진다(0.55에서 약 −0.1, 0.6에서 약 −0.2).
- **e:** MA ≤ 0.45에서는 e = 2–4가 가장 좋지만, e = 0보다 높은 정도(≤ 0.014)가 seed 1개 결과의 오차(약 ±0.01)와 비슷하다. e ≥ 8은 어느 MA에서든 손해다. e = 12는 front가 MA 0.395에서 끊겼다(탐색 실패 또는 기하 제약, 원인 미확인).

**결정 (사용자):**
- **e = 0.** pad를 늘리면 C̄가 오르는 곳은 bar가 pad 위를 지나가는 곳이다. bar 때문에 pad를 파내야 하는 설계는 의미가 없다.
- **MA ≥ 0.4, 하드 제약.** 소프트 제약(C̄ − λ·부족분)은 λ를 맞춰야 해서 쓰지 않는다.

## 3. 결과 (e = 0, MA ≥ 0.4)

`design/output/linkage/config_pivot6_ma04/search/` (`run_001`–`run_006`, `portfolio_001`). 이 run은 400세대 고정, 수렴 시 멈춤 없이 돌렸다.

| run | 최적화 | C̄_pad | MA_wc | A–B′ / A′–B 휨 | A–B′–servo 간격 |
|---|---|---|---|---|---|
| run_001 | GA, seed 0 | 0.670 | 0.400 | −2 / +3 mm | 0.15 mm |
| run_002 | GA, seed 1 | 0.669 | 0.400 | −2 / +2 | 0.19 |
| run_003 | GA, seed 2 | 0.669 | 0.400 | −2 / +2 | 0.30 |
| run_004 | NSGA-II, seed 0 | 0.669 | 0.400 | −2 / +3 | 0.15 |
| run_005 | NSGA-II, seed 1 | **0.672** | 0.400 | −2 / +2 | 0.20 |
| run_006 | NSGA-II, seed 2 | 0.671 | 0.404 | −3 / +2 | 0.35 |

여섯 run의 차이는 0.003이다. 모두 MA 하한에 붙어 있다. C̄와 MA가 맞바뀌는 관계라 하한이 결과를 정한다.

**Representative seeds** (목적이 하나라 한 설계로 모인다)

| role | run | # | optimizer | C̄_pad | MA_wc | q_max | L_f | pads P + D | pad clr | bounds |
|---|---|---|---|---|---|---|---|---|---|---|
| most_coverage; balanced | search/run_005 | 1 | nsga2/1 | **0.672** | 0.400 | 153.2° | 90.7 mm | 30.0 + 28.4 mm | 0.11 mm | – |

![CoDe prototype 2026-12-06](figures/prototype_2026-12-06.png)

*0°부터 30° 간격으로, 마지막 칸은 q_max. 회색 띠는 6 mm 폭의 휜 bar다(검정 A–B′, 회색 A′–B). `python -m visualize.finger output/linkage/config_pivot6_ma04/search/portfolio_001/seeds.csv balanced`.*

| 값 | |
|---|---|
| C̄_pad | **0.672** |
| C_pad at q₂ = 90°, 120°, 150° | 0.688, 0.699, 0.629 |
| 공통 길이 \|T\| (같은 자세) | 28.4, 28.4, 25.5 mm |
| L_f(q) (같은 자세) | 82.4, 81.3, 81.1 mm (L_f(0) = 90.7 mm) |
| pad, proximal + distal | 30.0 + 28.4 mm, 깊이 각 7.0 mm (mount 3 + 두께 4) |
| MA_wc | 0.400 (≥ 0.4) |
| γ on [0, q_req] | 43.2°–121.8° |
| q_max | 153.2°: distal pad와 proximal pad가 만난다 |
| bar 휨 | A–B′ −2 mm(손바닥 쪽, servo를 피해서), A′–B +2 mm(손등 쪽, pad를 덜 가리려고) |
| A–B′와 PIP servo body 간격 | 0.20 mm |
| \|OA\|, \|AB\| | 36.5, 28.8 mm |

Design vector (`variable_names` 순서, mm·deg): `a_x 36.5, b_x 65.3, b_z 0, ap_x 40.7, ap_z 13.1, bp_x 56.1, bp_z 7.2, servo_tilt 15, bc 25.4, a_z 0, app_offset -1.2, bpp_offset -6.2, proximal_mount_offset 3, distal_mount_offset 3`.

**하드웨어로 옮길 때 볼 것**
- A–B′는 servo body에서 0.2 mm 떨어져 있다. 검사가 "닿아도 되고 겹치면 안 된다"는 기준이라 여유 간격이 없다. 공차를 생각하면 여유 간격(예: 0.5–1 mm)을 따로 두는 것이 좋다.
- q_req에서 두 pad 사이 간격이 0.1 mm다.
- bar와 pad의 충돌은 검사하지 않았다(사용자 결정). 그림에서는 굽힐수록 A–B′가 A″ 근처를 지나간다.

## 3b. 수렴 런: pivot 8 mm, pad 4 mm (2026-12-07)

`design/output/linkage/config/convergence/` (`run_001`–`run_006`, `portfolio_001`). `scripts/optimize/prototype/config.yaml` 그대로다: e = 0, 모든 pivot 지름 8 mm, pad 두께 4 mm, MA ≥ 0.4, 목적은 C̄ 하나. GA와 NSGA-II를 seed 0–2로, 개체 200 × 최대 3000세대, 500세대 동안 오르지 않으면 멈춘다.

| run | 최적화 | C̄_pad | MA_wc | q_max | L_f | pads P + D | A–B′ / A′–B 휨 | A–B′–servo 간격 | 멈춘 세대 (최고값 도달) |
|---|---|---|---|---|---|---|---|---|---|
| run_001 | GA, seed 0 | 0.665 | 0.401 | 158° | 90.5 | 30.1 + 29.3 | −1 / +3 mm | 0.05 mm | 1005 (505) |
| run_002 | GA, seed 1 | 0.664 | 0.400 | 152° | 91.0 (상한) | 29.7 + 29.0 | −2 / +3 | 0.11 | 1865 (1365) |
| run_003 | GA, seed 2 | 0.664 | 0.400 | 152° | 91.0 (상한) | 29.7 + 29.0 | −2 / +3 | 0.11 | 1887 (1387) |
| run_004 | NSGA-II, seed 0 | **0.666** | 0.400 | 157° | 90.9 | 30.3 + 29.4 | −1 / +3 | 0.01 | 1178 (678) |
| run_005 | NSGA-II, seed 1 | 0.665 | 0.401 | 153° | 91.0 | 30.0 + 29.1 | −2 / +3 | 0.27 | 952 (452) |
| run_006 | NSGA-II, seed 2 | 0.664 | 0.401 | 159° | 90.4 | 30.2 + 29.3 | −1 / +3 | 0.20 | 1432 (932) |

- **수렴:** 여섯 run의 차이가 0.002다. 모든 run이 500세대 동안 더 오르지 않아 멈췄다. run_002와 run_003은 같은 설계로 끝났다.
- **묶는 제약:** 모두 MA 하한 0.4에 붙어 있다. 둘은 L_f 상한(91 mm)에 닿는다.
- **pivot 6 mm(§3)와 비교:** C̄가 0.672에서 0.666으로 0.006 낮다. pivot을 8 mm로 키운 비용이다.

![prototype convergence history](figures/prototype_convergence_history_2026-12-07.png)

*run마다 세대별로 지금까지의 최고 C̄. 오른쪽은 0.655–0.668 확대.*

**Representative seeds**

| role | run | # | optimizer | C̄_pad | MA_wc | q_max | L_f | pads P + D | pad clr | bounds |
|---|---|---|---|---|---|---|---|---|---|---|
| most_coverage; balanced | convergence/run_004 | 1 | nsga2/0 | **0.666** | 0.400 | 157.7° | 90.9 mm | 30.3 + 29.4 mm | 0.07 mm | – |

![CoDe prototype 2026-12-07](figures/prototype_convergence_run004_2026-12-07.png)

*0°부터 30° 간격으로, 마지막 칸은 q_max. `python -m visualize.finger output/linkage/config/convergence/portfolio_001/seeds.csv balanced`.*

| 값 | |
|---|---|
| C̄_pad | **0.666** |
| C_pad at q₂ = 90°, 120°, 150° | 0.691, 0.702, 0.604 |
| 공통 길이 \|T\| (같은 자세) | 29.1, 29.4, 25.4 mm |
| L_f(q) (같은 자세) | 84.2, 83.7, 84.3 mm (L_f(0) = 90.9 mm) |
| pad, proximal + distal | 30.3 + 29.4 mm, 깊이 각 8.0 mm (mount 4 + 두께 4) |
| MA_wc | 0.400 (≥ 0.4), 116°에서 |
| γ on [0, q_req] | 41.7°–114.4° |
| q_max | 157.7°: distal pad와 proximal pad가 만난다 |
| bar 휨 | A–B′ −1 mm(손바닥 쪽), A′–B +3 mm(손등 쪽) |
| A–B′와 PIP servo body 간격 | 0.01 mm |
| PIP servo tilt | 15° |
| \|OA\|, \|AB\| | 35.8, 29.7 mm |

Design vector (`variable_names` 순서, mm·deg): `a_x 35.8, b_x 65.5, b_z 0, ap_x 38.3, ap_z 13.3, bp_x 58.1, bp_z 7.8, servo_tilt 15, bc 25.4, a_z 0, app_offset 1.5, bpp_offset -3.4, proximal_mount_offset 4, distal_mount_offset 4`.

**MA(q).** 여섯 run 모두 같은 U자 모양이다. 펴진 자세에서 0.45–0.49, 112–128°에서 최저 0.400, 끝 자세에서 0.42–0.49로 다시 오른다. 하한이 걸리는 곳은 끝 자세가 아니라 100–130°다. 자세에 따른 변화는 ±10% 안이다. servo 전류 한계의 여유는 이 구간에서 잡는다.

![MA over flexion](figures/prototype_convergence_ma_vs_q_2026-12-07.png)

**하드웨어로 옮길 때 볼 것**
- A–B′와 servo body 간격이 0.01 mm다(§3의 0.20 mm보다 작다). 실물 공차를 생각하면 여유 간격을 따로 두고 다시 돌리는 것이 좋다.
- q_req(150°) 근처에서 두 pad 사이 간격이 0.1 mm 아래다. 157.7°에서 맞닿는다.

## 3c. 수렴 런: pad 8 mm flush, bar 휨 6 mm (2026-12-11)

`design/output/linkage/config_pad8_bow6/convergence/` (`run_001`–`run_006`, `portfolio_001`). 이 런은 `scripts/optimize/prototype/config.yaml`(§3b)에서 다음만 바꿨다.
- pad 두께 8 mm. pad는 링크선에 flush로 붙고, 자기 body의 pin과 겹치는 부분은 파낸다.
- bar 휨 6 mm 이하(설정 파일은 5 mm).
- 출발점: §3b의 seeds와 `config_pad8_bow6/search`의 portfolio.

pivot은 8 mm, e = 0, MA ≥ 0.4, q_req 150°, L_f 89–91 mm, PIP servo tilt 15°로 고정이다. GA와 NSGA-II를 seed 0–2로 돌렸다.

| 역할 | run | C̄_pad | MA_wc | q_max | L_f (mm) | pad P + D (mm) | pad 간격 | bound |
|---|---|---|---|---|---|---|---|---|
| most_coverage; balanced | convergence/run_001 (GA, seed 0) | **0.666** | 0.403 | 155° | 91.0 | 30.5 + 29.4 | 0.07 mm | finger_length:high |

- **수렴:** 여섯 run 모두 같은 설계(C̄ 0.6658)로 끝났다.
- **CoDe v1(§3b run_004)과 사실상 같은 손가락이다.** CoDe v1은 pad 4 mm를 링크선 4 mm 아래에 달았다. contact face 깊이는 8 mm로 같다. 설계 변수 차이는 0.3 mm 이하(A_x 35.8 → 36.0, B′_z 7.8 → 8.1 등)이고, C̄는 0.6658로 같다.
- **binding 조건:** L_f가 상한 91 mm에 닿았다. 155°에서 pad끼리 닿는다(distal_pad/proximal_pad).

![prototype pad8 bow6](figures/prototype_pad8_bow6_run001_2026-12-11.png)

### 3c.1 제작 파라미터 (Onshape용)

모든 좌표는 **q = 0(펴진 자세)**, proximal 좌표계다: 원점 O = MCP servo 축, +x distal, +z dorsal, 단위 mm. 출처는 `report/prototype/data/prototype_pad8_bow6_run001_params.json`이고, `design/scripts/research/hardware/build_params.py run ...`로 만들었다(§5).

**몸체 구성** (교차 four-bar A–B′–B–A′):
- palm: MCP servo, 축 O.
- proximal: O, A, A′, PIP servo body, proximal pad.
- bar A′–B: PIP servo horn에 A′에서 고정하고, B에서 pin으로 잇는다.
- bar A–B′: A와 B′ 모두 pin이다.
- distal: B, B′, C, distal pad.

**점 (q = 0)**

| 항목 | 값 |
|---|---|
| A (proximal, bar A–B′ pin) | (36.00, 0.00) |
| A′ (proximal, PIP servo 축) | (38.40, 13.30) |
| B (distal, bar A′–B pin) | (65.60, -0.06) |
| B′ (distal, bar A–B′ pin) | (58.30, 8.04) |
| C (fingertip, distal 링크선 끝) | (91.00, -0.06) |
| bar A–B′ 호 중점 | (47.83, 2.14) |
| bar A′–B 호 중점 | (53.32, 9.31) |

- 가공 치수는 0.1 mm grid에 있다. 대상은 A, A′(O 기준), bar 길이 \|A′B\|와 \|AB′\|, distal 링크의 B′ − B와 \|BC\|다. B와 B′은 이 치수로 다시 조립해 구한 값이라 grid 밖에 있다. 스케치에서는 위 치수를 주고, distal 링크선 B–C를 q = 0에서 수평으로 구속하면 B와 B′이 이 값으로 정해진다.
- 휨이 0이 아닌 bar는 호(arc)다. 끝점 두 개와 호 중점, 즉 3-point arc로 그린다. bar 폭은 6 mm다.

**길이와 각도**

| 항목 | 값 |
|---|---|
| \|OA\| | 36.00 |
| \|OA′\| | 40.64 |
| \|AA′\| | 13.51 |
| bar \|A′B\| (PIP servo horn에 고정) | 30.30 |
| bar \|AB′\| | 23.70 |
| B′ − B (distal 링크, x, z) | (-7.3, 8.1) |
| \|BB′\| | 10.90 |
| \|BC\| | 25.40 |
| \|B′C\| | 33.69 |
| L_f = \|OC\| | 91.00 |
| bar A–B′ 휨 (sagitta, A→B′ 왼쪽 +) | -2 |
| bar A′–B 휨 (sagitta, A′→B 왼쪽 +) | +3 |
| PIP servo tilt (°, dorsal) | 15 |

**Pad** (링크선에 flush, extension 0, 측면 사각형)

| 항목 | 값 |
|---|---|
| pad 두께 | 8 |
| proximal pad | x 9.50–40.00, z -8.00–0.00 |
| distal pad | x 61.60–91.00, z -8.06–-0.06 |

- proximal pad는 x = 9.5(MCP servo 반지름)에서 A″까지, distal pad는 B″에서 C까지다. 윗면이 링크선이다. proximal은 z = 0, distal은 z = B_z다.
- pad가 자기 몸체의 pin housing(proximal: A, A′, distal: B, B′)과 겹치는 부분은 파낸다. 상대 몸체의 pin과는 굽히는 동안 충돌하지 않는다(검사함).

**Pin과 servo**
- pivot clearance 지름: A, A′, B, B′ 모두 8 mm.
- PIP servo body: 축 A′을 중심으로 한 반지름 9.5 mm의 반원과, 축에서 뒤로 25.5 mm 뻗는 D-shape 단면이다. 깊이(측면 방향)는 22 mm다. 뒤쪽은 −x 방향을 tilt만큼 dorsal로 든 쪽이다.
- MCP servo: 같은 D-shape이고, O를 중심으로 뒤쪽이 +z다.

**검증용 값** (Onshape 모델을 이 값과 맞춰 보면 된다)

| 항목 | 값 |
|---|---|
| C̄_pad | 0.666 |
| MA_wc | 0.403 |
| q_max (°) | 155 |
| γ 범위 (°) | 41–112 |
| bar A–B′ ↔ PIP servo 최소 간격 (mm) | 0.60 |
| pad 사이 최소 간격 (mm) | 0.07 |

- 모델에 없는 것: bar와 pad의 측면 배치(층), pad 폭, 나사와 베어링. 측면에서 다른 층에 있는 부품끼리는 충돌 검사를 하지 않았다.

## 4. 계산 속도

휜 bar를 넣자 설계 하나 평가하는 시간이 6.2 ms에서 22.7 ms로 늘었다. 거의 전부 bar가 pad를 얼마나 가리는지 휨 후보마다 다시 계산하는 데서 왔다. 세 가지로 줄였다.

1. **가림 계산을 numba로 옮겼다** (`design/core/geometry/_occlusion_kernels.py`). 충돌 계산은 이미 numba였다(`core/morphology/packaging/_kernels.py`). 가림 계산은 조각마다 Python 객체를 만들고 합칠 때마다 다시 정렬했다. 평가 시간이 22.7 ms에서 6.9 ms로 줄었다(CPU 기준). 저장된 설계 200개의 C̄가 예전 값과 정확히 같고, 예전 순수 Python 계산(`face_occluded_set_reference`)과 비교하는 테스트도 추가했다.
2. **탈락한 설계는 bar를 직선으로 보고 휨 탐색을 건너뛴다** (`solver.sampling.coverage_of_infeasible: false`). 한 run에서 평가하는 설계의 62–75%가 탈락한다. GA는 위반량이 같은 탈락 설계끼리 coverage로 순위를 가르므로 값을 아예 빼지 않고 직선 근사로 둔다. 같은 seed에서 원래와 같은 설계가 나왔다.
3. **수렴하면 멈춘다** (`stall_generations: 150`, 최대 1000세대). 최고값은 GA 기준 200–300세대에 더 오르지 않는다.

**2026-12-07 추가.** 아래 부분을 numba 커널로 옮기거나, 같은 설계에서 반복되는 준비 계산을 한 번만 하도록 고쳤다.
- 4절 링크 sweep
- pad–pin, pad–servo, servo–servo 간격
- A–B′ 원호와 servo 간격: 현으로 가지치기
- pad mounting 깊이 탐색
- linkage sweep의 모든 충돌 쌍: numba 호출 한 번에 계산 (`_kernels.pair_margins`)

GA 개체 60 × 100세대, seed 0 기준 CPU 시간이다. 네 설정 모두 결과 설계와 목적값이 바뀌지 않았다.

| 설정 | 전 | 후 |
|---|---|---|
| prototype (pivot 6 mm) | 22.5 s | 11.5 s |
| study CFL | 63.8 s | 14.3 s |
| 2R-DD | 14.3 s | 10.9 s |
| RCJ | 13.5 s | 11.6 s |

study CFL에서는 시간의 대부분이 mounting 깊이 탐색이었다. 설계마다 약 60개 깊이를 시도하면서 매번 조립체 전체를 새로 만들었다.

검증에는 두 가지를 썼다.
- `design/tests/test_collision_reference.py`: 속도를 바꾸기 전 코드로 저장한 8개 설정, 약 1,500개 설계의 제약값과 충돌 쌍 간격을 1e-9 안에서 비교한다.
- 바꾼 커널마다 예전 계산과 비교하는 테스트를 추가했다.

## 5. 재현

```
cd design
python scripts/optimize/run.py scripts/optimize/prototype/config.yaml   # §3b, preset convergence
python scripts/optimize/run.py scripts/optimize/prototype/config.yaml --tag pad8_bow6 --append \
  --set goal.pads.proximal.height_mm=8 --set goal.pads.distal.height_mm=8 --set goal.loss.linkage_bar_sagitta_max_mm=6   # §3c (warm start: §3b seeds, pad8_bow6 search)
python scripts/research/hardware/build_params.py run output/linkage/config_pad8_bow6/convergence/portfolio_001/seeds.csv balanced \
  ../report/prototype/data/prototype_pad8_bow6_run001_params.json   # §3c.1
python scripts/optimize/run.py scripts/optimize/prototype/config.yaml --set solver.optimizer.preset=search \
  --set goal.collision.param.pivot_diameter_mm.a=6 --set goal.collision.param.pivot_diameter_mm.a_prime=6 \
  --set goal.collision.param.pivot_diameter_mm.b=6 --set goal.collision.param.pivot_diameter_mm.b_prime=6 \
  --tag pivot6_ma04
```

§2 sweep: 같은 명령에 `--set "solver.objectives=[c_pad_mean, ma_wc]" --set goal.transmission.ma_min=null --set solver.optimizer.preset=quick --set solver.optimizer.presets.quick.algorithm=nsga2 --set solver.optimizer.presets.quick.generations=1000 --set goal.pads.extension_mm=<e> --tag ma_ext_front_e<e>`를 붙인다.
