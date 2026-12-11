# Study 1: Continuous contact coverage and load paths

정리: 2026-12-11. **정식 Study 1 — 핵심 simulation 결과 확보, mechanical validation 일부 남음.** 기존 exploratory Track A, D, E의 관련 결과를 승격한다. [Formulation](formulation.md). 원본 데이터와 실행 경로는 유지하며, 새로운 실험을 수행한 것은 아니다.

## 1. 질문과 결과

물체가 손가락의 rigid joint structure에 닿는 것을 줄이는 contact interface를 설계할 수 있는가? 그리고 계산 비용과 기구적 실현 가능성은 어떠한가?

- **R1.** Continuous PIP coverage는 시험한 scripted motions에서 PIP rigid load를 제거하거나 크게 줄였다. 효과는 공통 하중 구간에서의 비교와 controlled-load 단면에서도 관찰된다. MCP는 별개의 노출 문제이다.
- **R2.** Rigid overlap과 backing 도달은 pad-void-pad 대비 대부분의 scripted 조건에서 감소했다. pad-joint-pad 대비로는 조건에 따라 다르다(§4). Through-pad penetration과 learned-policy failure는 남는다. Load path의 개선이 contact fidelity나 numerical stability 전체의 개선을 뜻하지 않는다.

**What the load-path metrics measure.** 학습 접촉 모델은 pad, 물체, 그 밖의 hand collider에 같은 normal ke/kd와 solimp를 주고 마찰만 다르게 둔다([Study 0 §2.1, §3](../study0/study0.md)). PIP bridge도 pad와 같은 contact class로 모델링되어 있으며, 실제 bridge(TPU, 벽 0.8 mm)의 강성은 반영되지 않는다. 따라서 이 study의 rigid impulse fraction과 mixed support는 물체가 **어느 구조에 닿는가**(노출)를 재며, rigid 구조가 기계적으로 더 단단하게 반응한 결과가 아니다.
- **R3.** Continuous pad와 pad-void-pad는 scripted full-hand point-contact benchmark에서 비슷한 계산 비용을 보였다.
- **R4.** 동일 bridge의 무하중 elastica 비교에서 CFL은 fixed-axis z=0 기준보다 낮은 parasitic torque와 outward bulging을 보였다. Peak strain은 비슷하다. 실제 하중 지지 및 최적화한 2R-remote 대안은 검증이 남아 있다.

## 2. 설정

| 항목 | 내용 |
|---|---|
| Hand | CoDe v1, pivot 8 mm, pad extension 0, MCP locked, palm up, 3 fingers |
| Surfaces | pad-void-pad (V1B), pad-joint-pad (V1RB), continuous pad (V1CB) |
| B set | 폭 19 mm × 중앙 높이 4 mm 반타원, 길이 방향 일정, fingertip wrap, MCP cover 없음 |
| Training simulator | Isaac Lab / Newton 1.6.1 / MuJoCo-Warp point contact |
| Contact | pad μ=1.3, other μ=0.5, solref time constant 12 ms, condim 4 |
| Trials | 조건당 64 episodes, 10 s, 30 Hz, 동일 초기 상태 seed |
| Objects | 30 g cylinders and square bars, 길이 70 mm |
| Motions | Grasp cycle, joint-top grasp, squeeze, pinch, tilted hand |
| Independent reference scene | Newton 1.9, point/hydroelastic, prescribed external load, static joint section |

B set과 별도로 양방향 1 mm dome pad를 사용한 결과도 있으며 같은 세트인 것처럼 합산하지 않는다. 상세 정의와 원본 표: [findings §0–7](../experimental/findings.md).

## 3. Contact coverage and load path

### 3.1 Scripted motions (B set)

Rigid impulse fraction (%); mixed support (%)는 괄호 안이다.

| Condition | pad-void-pad | pad-joint-pad | continuous pad |
|---|---:|---:|---:|
| Grasp cycle, cylinder Ø20 | 18.8 (31.8) | 0.3 (32.8) | 0.0 (0.1) |
| Joint-top bar 10 mm | 2.5 (5.4) | 5.6 (52.5) | 0.0 (0.0) |
| Joint-top bar 10 mm, edge down | 1.8 (4.9) | 6.3 (54.5) | 0.0 (0.0) |
| Joint-top bar 20 mm | 0.0 (0.0) | 11.5 (85.4) | 0.0 (0.0) |
| Squeeze, cylinder Ø20 | 4.8 (36.3) | 0.0 (17.9) | 0.0 (0.1) |
| Pinch, cylinder Ø20 | 7.3 (35.5) | 0.0 (18.0) | 0.0 (0.1) |
| Fingertip up 10°, cylinder Ø20 | 59.4 (72.7) | 59.4 (72.7) | 59.3 (72.8) |

마지막 행의 rigid impulse는 MCP에서 발생한다. PIP cover를 손 전체의 rigid shielding으로 확대해 주장하지 않는다.

![B set load path](../figures/setB_load_path.png)

### 3.2 Load-conditioned analysis

기존 11개 조건(손당 704 episodes)을 물체가 받은 total normal contact force로 나눈 post-hoc 분석이다.

| Total normal load | pad-void-pad rigid fraction | pad-joint-pad rigid fraction | continuous pad rigid fraction |
|---|---:|---:|---:|
| 0.5–2 N | 18.5% | 32.7% | 0.0% |
| 2–5 N | 14.6% | 3.1% | 0.0% |
| 5–10 N | 13.2% | 0.7% | 0.0% |
| 10–20 N | 4.5% | 1.4% | 0.0% |
| 20–50 N | 3.7% | 0.6% | 0.0% |
| >50 N | 3.2% | 1.1% | 0.0% |

같은 명령에서 하중 자체도 달라진다. 예를 들어 cylinder Ø20 squeeze의 평균 하중은 181.8 / 71.8 / 35.5 N이다. 따라서 load bin 비교는 중요한 보조 증거이지만 task, pose와 하중을 독립적으로 일치시킨 실험은 아니다. Pad overlap p95가 모든 bin에서 continuous pad에 유리하지는 않다(예: 0.5–2 N에서 joint 0.72 mm, continuous 1.25 mm).

### 3.3 Controlled-load section and parameter sensitivity

Newton 1.9 단면에서 20 N으로 R10 sphere를 관절 위에 누르면 point-contact rigid overlap은 void/joint/continuous 각각 4.90 / 4.90 / 0.54 mm이다. Rigid object/rigid structure hydroelastic stiffness 1e11 Pa/m에서는 0.11 / 0.11 / 0.00 mm이다. Continuous pad도 point contact에서 backing intrusion이 가능하다. Hydroelastic은 별도 model comparison이며 ground truth가 아니다; 물체를 잃은 조건도 있다.

B set의 cylinder Ø20 grasp cycle에서 time constant 6/12/24 ms를 사용한 void의 rigid impulse는 3.5/18.8/31.7%, joint는 0.2/0.3/0.3%, continuous는 보고된 정밀도에서 0.0%이다(mixed support는 0.1–0.3%로 0이 아니다). 마찰 0.8 및 1.8, bar 10 mm에서도 continuous의 rigid fraction은 0.0%였다. 이는 시험한 설정에서의 하중 경로 결과이며 solver stability 전체의 검증은 아니다.

## 4. Independent penetration audit

B set의 episode 중 rigid overlap >0.5 mm 비율:

| Condition | pad-void-pad | pad-joint-pad | continuous pad |
|---|---:|---:|---:|
| Grasp cycle, cylinder Ø20 | 55% | 0% | 0% |
| Joint-top bar 10 mm | 66% | 36% | 0% |
| Joint-top bar 20 mm | 0% | 45% | 0% |
| Squeeze, cylinder Ø20 | 86% | 2% | 0% |
| Pinch, cylinder Ø20 | 67% | 0% | 0% |
| Fingertip up 10°, cylinder Ø20 (MCP) | 23% | 9% | 17% |

마지막 행의 rigid overlap은 §3.1과 같이 MCP에서 생긴다. 표에 없는 조건을 포함한 전체 표는 [findings §2](../experimental/findings.md)에 있다.

Cylinder Ø20 squeeze의 backing reached episode는 91/0/0%이다. 아래 조건에서는 continuous pad가 pad-joint-pad보다 backing에 더 자주 도달하거나 더 깊이 들어가고, squeeze bar 20 mm에서는 세 면 모두 pad 국소 두께를 넘는다.

| Condition | Measure | pad-void-pad | pad-joint-pad | continuous pad |
|---|---|---:|---:|---:|
| Joint-top bar 10 mm | Backing reached | 86% | 0% | 2% |
| Fingertip down 10°, cylinder Ø30 | Backing reached / pad max | 6% / 5.38 mm | 0% / 1.96 mm | 5% / 4.76 mm |
| Squeeze, bar 20 mm | Pad overlap ÷ local thickness, max | 1.91 | 1.26 | 1.17 | 양방향 dome set의 pinch/squeeze 5개 조건에서는 continuous의 rigid >0.5 mm episode가 모두 0%였으나, bar 20 mm squeeze에서 pad >4 mm episode가 2% 남았다.

**Boundary of Study 1:** 독립 학습된 dome continuous-pad walk policy에서 through-pad steps가 약 55%까지 지속된 결과는 [Track F](../experimental/learning.md)에 있다. Scripted coverage의 이점은 이를 해결하지 못한다. 이는 이후 contact representation 및 learning-driven validation 연구의 출발점이지 Study 1의 성공적인 RL 검증 결과가 아니다.

## 5. Computational cost

Scripted finger-walk B set, RTX 4070 Ti SUPER 16 GB, 4,096 environments:

| Surface | Control step [ms] | Env steps/s | Contacts/env | GPU memory [MB] |
|---|---:|---:|---:|---:|
| pad-void-pad | 188.4 | 21,736 | 64.0 | 12,132 |
| pad-joint-pad | 117.6 | 34,841 | 44.6 | 11,872 |
| continuous pad | 183.5 | 22,326 | 58.9 | 12,196 |

측정 조건: B set에는 학습 태스크가 등록되어 있지 않아 평가 태스크(`CoDe-Finger-Walk-{V1B,V1RB,V1CB}-Eval`, 물리 설정은 같음: sim dt 1/120 s, decimation 4)를 사용했다. 100 control step warm-up 후 동기화한 300 step을 측정했다. 측정 중 다른 세션의 CPU 최적화 작업 4개가 nice 19로 실행 중이었다.

Continuous coverage는 이 benchmark에서 동일 CFL의 discrete pad 대비 비용을 늘리지 않았다. 2R-DD는 더 빠르며, 접촉 수도 적다. Scripted motion의 접촉 수는 학습 정책과 다를 수 있다. Full-hand PPO 학습 처리량이나 모든 policy의 비용을 측정한 것은 아니다. [Track E2](../experimental/numerical_benchmark.md#e2-손-환경의-계산-비용-2026-12-11).

## 6. Mechanical realization

Remote actuation frees space; polycentric articulation can make the space usable. Keep in Touch에서 이미 제시한 pad clearance 자체를 새 기여로 세지 않는다.

CFL run_004와 link-line-axis revolute (z=0)의 동일 P3-u6 bridge 비교: planar extensible elastica, TPU E=26 MPa, width 20 mm, wall 0.8 mm, no external contact load.

| Metric | CFL | Revolute z=0 |
|---|---:|---:|
| Peak strain at q=104° | 11.7% | 12.8% |
| Parasitic torque at q=90° | 2.6 N·mm | 7.9 N·mm |
| Parasitic torque at q=104° | 1.4 N·mm | 9.6 N·mm |
| Object-facing bulge at q=60° | 1.8 mm | 3.6 mm |
| Computed flexion range | 150° | 107° |

Peak strain은 비슷하다. Axis를 pad 면 쪽으로 내리면 revolute의 bridge kinematics는 개선될 수 있지만 실제 pin/servo packaging 제약을 만족해야 한다. z=0 revolute는 8 mm pin과 1 mm wall을 가정한 최소 축 높이 z=+1보다도 후한 비교이다. 이 분석은 2R-DD housing의 공간 점유를 포함한 실제 cover 시험이 아니고 2R-remote에 더 가깝다. Revolute 전용 bridge optimization 및 외부 contact load는 아직 없다.

## 7. 결론과 남은 검증

**Study 1 design principle: control where contact occurs before optimizing how contact is represented.**

Continuous PIP coverage는 물체가 노출된 rigid joint structure에 닿는 경로를 줄이며(시뮬레이터에서 pad와 rigid의 접촉 강성이 같으므로 이는 노출의 감소이다), 시험한 point-contact hand에서 계산 비용을 크게 높이지 않았다. CFL은 동일 cover 비교에서 일부 기구적 장점을 보인다. 이 결과를 근거로 coverage를 다음 설계의 기준으로 유지하되, continuous surface 자체가 physical fidelity 또는 numerical stability를 보장하지는 않는다.

남은 검증은 exploratory sweep이 아니라 Study 1의 제한된 closure 항목으로 관리한다.

- 실제 bridge의 하중 지지 stiffness, 변형, 제작 및 ROM 검증.
- Packaging 제약을 만족하는 2R-remote 및 그에 적합한 compliant cover의 공정한 비교; 2R-DD와 공간 비교.
- 직접 하중을 맞춘 full-hand 비교 및 rounded discrete-pad baseline이 필요한지 확인.
- MCP termination의 한계를 명시. 움직이는 collider seam의 수치적 응답은 후속 contact representation 연구에 연결.

현재는 simulation/load-path 결과를 정식 study로 승격한 상태이며 hardware validation까지 완료되었다는 뜻은 아니다.

## 8. Reproducibility and source records

Evidence snapshot: b46aaa6ba28980d9ca26a37d8988bbf82c16d1c5. 원본 JSON과 figure의 canonical 경로는 그대로 유지한다(중복 복사 없음).

| Result | Data | Script / source |
|---|---|---|
| Load paths | [setB_load_path.json](../data/setB_load_path.json) | sim/isaaclab/scripts/stay_in_touch/load_path.py |
| Load bins | [setB_matched_load.json](../data/setB_matched_load.json) | sim/isaaclab/scripts/stay_in_touch/matched_load.py |
| Penetration | [setB_depth_support.json](../data/setB_depth_support.json), [grasp_pinch_depth.json](../data/grasp_pinch_depth.json), [grasp_squeeze_depth.json](../data/grasp_squeeze_depth.json) | independent audit; [findings](../experimental/findings.md) |
| Parameters | [setB_load_path_contact_parameters.json](../data/setB_load_path_contact_parameters.json) | [Track A](../experimental/geometry.md) |
| Joint press | [newton19_joint_press.json](../data/newton19_joint_press.json), [newton19_joint_press_rigid_object.json](../data/newton19_joint_press_rigid_object.json) | sim/newton19/joint_press.py |
| Cost | [hand_cost.json](../data/hand_cost.json) | sim/isaaclab/scripts/stay_in_touch/hand_cost.py |
| Bridge | [articulation_bridge.json](../data/articulation_bridge.json), [articulation_elastica.json](../data/articulation_elastica.json) | design/scripts/stay_in_touch/articulation_bridge.py, articulation_elastica.py |

Original track write-ups remain historical evidence: [A](../experimental/geometry.md), [D](../experimental/mechanical_realizability.md), [E](../experimental/numerical_benchmark.md). The promoted Study 1 interpretation lives here.
