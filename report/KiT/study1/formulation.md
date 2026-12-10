# Study 1 formulation

Study 1's design problem. The model and shared definitions are in `report/KiT/study0/formulation.md`. Split from the former `problem_formulation.md` (2026-12-10); section numbers (A.x) are kept so that citations in code and reports still find their place.

### A.6.2. Study 1: pad 두께와 요구 flexion에 따른 최대 coverage

Study 1의 질문은 하나이다. Contact interface의 두께와 요구 flexion이 주어졌을 때, 각 구조에서 최적화한 손가락은 contact coverage를 얼마나 확보하는가.

**조건의 격자.** Pad 두께 $h$(두 pad 같은 두께)와 요구 flexion $q_{\mathrm{req}}$의 격자에서 평가한다. 값은 config에서 정하고 결과와 함께 보고한다(본 실험: $h\in\{3,5,7,9\}$ mm, $q_{\mathrm{req}}\in\{90^\circ,120^\circ,150^\circ\}$).

**최적화.** 격자의 각 조건에서 구조 $K$의 morphology를 최적화한다. 목적함수는 원기둥 기준 pad coverage $\bar C_{\mathrm{pad}}$(A.5.1) 그대로이며 바꾸지 않는다.

$$
\boxed{
\bar C^\star_K(h,q_{\mathrm{req}})=\max_{M\in\mathcal M_K}\;\bar C_{\mathrm{pad}}(M)
\quad\text{s.t.}\quad
\text{study goal}(q_{\mathrm{req}}),\;\;h_1=h_2=h
}
$$

- 이것은 A.6.1의 native 설계 탐색을 두께마다 반복하는 것이다. 탐색 공간, 제약, 탐색 예산은 A.6.1과 같다. Pad의 길이와 위치는 설계 변수이고, 두께만 조건으로 준다.
- $h=5$ mm의 결과는 A.6.1의 native 설계 $M_0^K(q_{\mathrm{req}})$ 자체이다.
- 설계를 찾지 못한 조건은 값을 두지 않고 그 사실을 보고한다.

**보고.** 구조마다 $q_{\mathrm{req}}$별 곡선 $h\mapsto\bar C^\star_K(h,q_{\mathrm{req}})$를 보고한다. 그림에서는 pad coverage $(\ell_1+\ell_2)/L_f$를 함께 보여, 손가락 길이 가운데 pad가 차지하는 비율로 읽을 수 있게 한다(목적함수는 $\bar C_{\mathrm{pad}}$). 각 최적 설계의 pad 길이, $q_{\max}$, $MA_{\mathrm{wc}}$, 외형 $\mathbf d$를 표로 남긴다.

**Study 0의 확인.** 각 최적 설계에 대해 설계의 pad로 계산한 정확한 clearance의 최솟값이 0에 가까운지(H0.1), $\bar C_{\mathrm{pad}}$가 직접 계산한 값과 같은지(H0.2), 두께와 요구 flexion에 따른 $G$의 변화가 H0.3을 따르는지 본다. Clearance가 남는 설계는 pad가 한계가 아니거나 탐색이 한계에 닿지 못한 것이므로 그 수와 이유를 보고한다.

**해석.** 곡선이 높은 구조는 같은 크기의 손가락에서 더 많은 접촉면을 확보한다. 두께가 늘 때 곡선이 덜 떨어지는 구조는 두꺼운 interface를 쓰는 데 드는 비용이 작다. 요구 flexion이 클 때 곡선이 덜 떨어지는 구조는 깊이 굽혀도 접촉면을 유지한다. 각 점은 그 조건만을 위해 설계한 손가락이므로, 이 곡선은 구조가 그 조건에서 낼 수 있는 상한이다. 손가락 하나로 여러 두께를 쓰는 경우는 Study 2에서 본다. 이 결과는 2차원 측면 모델에서의 비교이다.

**고정된 손가락에 module을 다는 규칙.** 손가락을 그대로 두고 contact interface만 바꿔 다는 평가(2026-11-20까지의 Study 1·Study 2 정의, 지금은 보조 자료)는 다음 규칙을 쓴다. 기준 morphology에서 mechanism, actuation, structure $(K,A_0^K,S_0^K)$는 그대로 두고 contact interface의 치수만 바꾼다. 장착 위치 $\mathbf p_i$는 탐색하지 않고 정해진 장착 규칙으로 결정한다. 각 pad는 바깥 끝(proximal pad는 MCP 쪽, distal pad는 손끝 쪽)에 맞춰 놓는다. 깊이는 자기 phalanx의 joint 하드웨어와 겹치지 않는 가장 얕은 위치로 하되, 그 phalanx 구조가 받칠 수 있는 범위 안이어야 한다. 이런 위치가 없으면 module을 장착할 수 없다. Spacer는 쓰지 않는다. Study 1과 Study 2의 탐색에서 pad의 깊이도 같은 규칙(가장 얕은 깊이, spacer 없음)을 따른다. 이렇게 얻은 morphology를 다음과 같이 쓴다.

$$
M^K(c)=\big(K,\;C(c),\;A_0^K,\;S_0^K\big),

$$

2026-11-20까지 Study 1은 native 설계에 module 목록 $\mathcal C_{\mathrm{cat}}$을 이 규칙으로 달아 수용 여부를 세는 실험이었다(`report/KiT/study1/`). 그 결과는 보조 자료로 남긴다.
