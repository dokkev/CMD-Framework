# Study 1 formulation — Contact coverage and load paths

2026-12-11. SiT의 첫 번째 정식 study. 탐색 결과를 사후 정리한 formulation이며 사전등록한 실험 계획은 아니다. 방향은 [North Star](../../../paper-iros/north-star.md), 측정 결과는 [study1.md](study1.md).

## 질문

물체가 관절 주변의 rigid structure에 닿지 않도록 접촉면을 설계할 수 있는가? 연속적인 PIP contact coverage는 point-contact simulation에서 하중 경로를 어떻게 바꾸며, 그 이점을 얻는 데 기구적·계산 비용이 얼마나 드는가?

## 비교

| Surface | Articulation | Joint-facing surface |
|---|---|---|
| pad-void-pad | CFL | proximal/distal pad 사이 void |
| pad-joint-pad | 2R-DD | PIP servo housing |
| continuous pad | CFL | proximal/distal pad를 잇는 PIP cover |

CFL 두 면의 비교는 동일 기구에서 contact interface를 바꾸는 비교이다. 2R-DD는 기구도 바뀌는 architecture baseline이다. 2R-remote는 full-hand simulation baseline에 아직 없으며, 기구 해석에서만 fixed-axis motion을 비교한다.

기존 B 세트(폭 19 mm, 중앙 두께 4 mm, 반타원 단면)와 기존 양방향 1 mm dome 세트의 결과를 서로 구분한다. 특정 pad 단면이 최종 설계라는 전제는 없다.

## 평가 항목

- Rigid normal impulse fraction: 물체가 받은 전체 수직 접촉 충격량 중 rigid 구조가 준 비율. PIP와 MCP를 분리한다. 학습 접촉 모델에서 pad와 rigid의 normal 응답이 같으므로([Study 0 §2.1](../study0/study0.md)) 이 비율과 mixed support는 노출(어느 구조에 닿는가)을 재며, 재질 차이에 따른 하중 분담이 아니다.
- Mixed support: 하중이 0.05 N을 넘는 step 중 pad와 rigid가 각각 5% 넘게 부담한 step의 비율.
- Independent overlap: hand collision surface samples와 물체의 해석적 SDF를 이용해 측정한 rigid overlap; episode별 최대값과 임계 초과 비율을 보고한다.
- Pad backing reached: deepest point에서 overlap이 국소 pad 두께에 도달하는지. Dome 비교의 4 mm threshold는 별도로 명시한다.
- Load-conditioned comparison: 기존 trajectory의 total normal load 구간별 비교. Controlled external load 실험과 구분한다.
- Numerical cost: 같은 병렬 환경 수에서 control-step time, throughput, contact count, GPU memory.
- Mechanical realization: 동일한 pad endpoint, bridge material 및 형상에서 peak strain, parasitic articulation torque, outward bulging, 계산 가능 flexion 범위. 실제 contact loading과 최적화한 대안의 비교는 별도 검증이다.

## 가설과 반증 기준

- S1-H1: PIP coverage는 scripted motion에서 PIP rigid load와 mixed support를 줄인다. MCP의 노출이나 정상적인 rigid contact 자체를 오류로 간주하지 않는다.
- S1-H2: 차이는 단순히 낮아진 하중만으로 설명되지 않는다. 공통 load bin과 controlled-load 단면을 함께 검토한다. 서로 다른 task/pose 분포의 영향을 남은 한계로 기록한다.
- S1-H3: continuous coverage의 계산 비용은 동일 CFL의 discrete pad와 비슷하다. 접촉점 수나 비용이 크게 늘면 이 주장을 좁힌다.
- S1-H4: CFL은 packaging 제약 아래 연속 interface의 구현 비용을 일부 줄일 수 있다. 모든 strain/torque/ROM 지표에서 우월하다는 가설은 아니다. Revolute에 적합한 cover를 허용한다.

Study 1은 contact exposure/load path의 연구이다. Contact fidelity 전체, through-pad failure의 제거, numerical stability의 보장, learned policy의 물리적 타당성 및 sim-to-real transfer는 별개 검증이다.
