# Study 2 formulation

Study 2's redesign problem. The model and shared definitions are in `report/KiT/study0/formulation.md`. Split from the former `problem_formulation.md` (2026-12-10); section numbers (A.x) are kept so that citations in code and reports still find their place.

### A.6.3. Study 2: interface가 바뀌어도 proximal phalanx에서 본 distal 접촉점의 경로를 지킬 수 있는가

Study 1은 접촉면을 얼마나 확보하는가를 묻고, Study 2는 그 접촉면이 서로에 대해 어떻게 움직이는지를 묻는다. 더 두꺼운 contact interface를 쓰려고 손가락을 다시 설계할 때, proximal phalanx에서 본 distal 접촉점의 경로(아래의 $\mathbf c(M,q)$, 줄여서 접촉점 경로)를 기존 손가락과 같게 유지할 수 있는가, 그리고 그때 coverage는 얼마나 남는가. Contact interface를 독립 변수로 다루려면 접촉이 일어나는 면의 운동이 유지되어야 하고, 뼈대의 운동은 그 수단이다. 이 실험에서는 접촉점 경로가 처음으로 설계의 목표가 된다. Study 0의 H0.4가 결과를 예측한다.

**기준 손가락과 새 interface.** 구조 $K$와 요구 flexion $q_{\mathrm{req}}$마다, Study 1에서 가장 얇은 두께 $h_0$에 최적화한 설계 $M_0=M^\star_K(h_0)$를 기준 손가락으로 둔다(본 실험 $h_0=3$ mm). 새 interface는 Study 1의 격자에서 더 두꺼운 두께 $h>h_0$이다. 얇은 쪽으로 바꾸는 경우는 다루지 않는다. 기존 손가락에 그대로 달 수 있어 다시 설계할 이유가 없기 때문이다.

**기준 좌표계.** Proximal phalanx에 붙어 MCP에서 함께 도는 좌표계 $\mathcal F_p$를 쓴다. 원점은 MCP 축에서 proximal contact face에 내린 수선의 발, $x$축은 face를 따라 손끝 쪽, $z$축은 face의 법선이다. Proximal contact face는 이 좌표계에서 고정된 직선 $z=0$이다.

**접촉점 경로와 그 자코비안.** Distal contact face 위의 손끝 아래 점을 $\mathcal F_p$에서 본 위치를 $\mathbf c(M,q)$라 한다. 이 경로는 flexion $q$로 매개화되며 시간의 함수가 아니다. 그 자코비안은 다음과 같다.

$$
\mathbf J(M,q)=\frac{d}{dq}\begin{bmatrix}\mathbf c(M,q)\\ \varphi(M,q)\end{bmatrix}=\begin{bmatrix}\mathbf c'(M,q)\\ 1\end{bmatrix}
$$

두 face는 어느 설계에서나 $q$만큼 돌므로($\varphi=q$, 명제 4) 한 점의 경로가 distal face의 자세를 정하고, 설계는 $\mathbf c'(M,q)$로만 다르다. $\mathbf c'$는 distal face가 proximal face에 대해 도는 순간 회전 중심(pole)의 위치와 같은 정보다. $\mathbf J$는 $\mathcal F_p$에서 본, 점 $\mathbf c$에서의 손가락 contact Jacobian(Montana 1988; Murray, Li, Sastry 1994)의 PIP 열이다.

**접촉점이 움직여도 같은 열이다.** 표준 contact Jacobian은 물체와 실제로 닿는 점에서 쓰고, 그 점은 물체가 구르거나 미끄러지면 face 위를 움직인다. 그래도 지키는 대상은 같다. $\varphi=q$이므로 distal face 위의 임의의 점 $\mathbf x$에서 PIP 열은
$$
\mathbf J_{\mathbf x}(q)=\begin{bmatrix}R_{\pi/2}\big(\mathbf x(q)-\hat{\mathbf p}(q)\big)\\ 1\end{bmatrix}
$$
이다($\hat{\mathbf p}(q)$: $\mathcal F_p$에서 본 순간 회전 중심). 또 유한 pole로 쓰면 $\mathbf x(q)=R_q\mathbf x(0)+(I-R_q)\mathbf p(q)$이므로, 두 설계에서 대응하는 점의 차이는
$$
\Delta\mathbf x(q)=R_q\,\Delta\mathbf x(0)+(I-R_q)\,\Delta\mathbf p(q)
$$
이다. $q=0$에서 두 distal face는 같은 방향(축이 일직선)이므로 $\Delta\mathbf x(0)$은 평행이동이고 face 위의 모든 점에 같다. 따라서 이 차이는 점에 따르지 않는다. 두 설계의 pole 경로와 $q=0$의 위치가 같으면, 접촉점이 distal face의 어디에 있든 그 점의 PIP 열이 같다. $\mathbf c$는 그 대표점이고, 점(과 $\mathcal F_p$ 원점)을 고르는 규칙은 시작 오프셋 $\Delta\mathbf c(0)$에만 들어간다. Pole은 한 점이 아니라 flexion마다 하나인 경로이며, 고정 축에서만 한 점이다.

MCP 열은 지렛대에 proximal contact face의 깊이가 들어간다. pin이 링크 선 위에 있으면 이 깊이가 interface 두께만큼 바뀌고, pin을 링크 선 밖으로 옮겨 pad를 더 깊이 달면 일정 두께까지 지킬 수 있다(아래의 "face의 자리", report/KiT/legacy/ssot_2026-12-10/research-objective.md §8.3). Servo 각에서 $q$로 가는 전달(속도와 MA)은 포함하지 않는다. 그것은 mechanism마다 다르며 재설계로 바뀔 수 있고, 따로 기록하고 제어로 보상한다. 반대로 $\mathbf c(q)$의 변화는 관절 명령으로 보상할 수 없다. 모든 설계에서 $\varphi=q$이므로 두 face가 주어진 상대 각도에 이르는 굽힘은 설계와 관계없이 같고, 그 굽힘에서 남는 위치 차이가 $\Delta\mathbf c$이다.

**그 변화.**

$$
\Delta_{\mathrm{contact}}(M,M_0)=\max_{q\in[0,\,q_{\mathrm{req}}]}\big\|\mathbf c(M,q)-\mathbf c(M_0,q)\big\|
$$

$\mathbf c(M,q)-\mathbf c(M_0,q)=[\mathbf c(M,0)-\mathbf c(M_0,0)]+\int_0^q\big(\mathbf c'(M,s)-\mathbf c'(M_0,s)\big)\,ds$이다. 그래서 $q=0$의 자세가 같으면, $\Delta_{\mathrm{contact}}=0$과 $[0,q_{\mathrm{req}}]$에서 $\mathbf J$가 같다는 것은 동치이다. 일반적으로 $\Delta_{\mathrm{contact}}\le\|\Delta\mathbf c(0)\|+\int_0^{q_{\mathrm{req}}}\|\Delta\mathbf J\|\,dq$이다. 원점을 proximal contact face 위에 두므로 pad 깊이의 차이 자체는 $\Delta_{\mathrm{contact}}$에 들어가지 않는다. 단위는 mm이며, 코드는 $L_f$로 나눈 값을 `contact_change`로 기록한다.

뼈대의 운동 변화 $\Delta_{\mathrm{skel}}$은 같은 식을 proximal 링크 선(MCP 축을 원점으로 하는 링크 좌표계)에서 본 손끝 $\mathbf r_C$의 경로로 잰 것이며(코드의 `skeleton_change`는 $L_f$로 나눈 값) 함께 보고한다.

**두 변화는 같은 pole의 변화를 서로 다른 기준에서 본 것이다.** 접촉점과 손끝은 모두 distal phalanx 위의 점이므로 같은 상대 운동($\mathbf J$의 pole)을 따른다. $q=0$에서의 변위를 회전 $R_q$와 유한 pole $\mathbf p(q)$로 쓰면(Study 0, 명제 4), $q=0$에서 같은 자리에 있던 점은 두 손가락에서 $\lVert\Delta\mathbf x(q)\rVert=2\sin\tfrac q2\,\lVert\Delta\mathbf p(q)\rVert$만큼 벌어지며, 이 값은 점에 따르지 않는다. 그래서

$$
\lVert\Delta\mathbf c(q)\rVert=2\sin\tfrac q2\,\big\lVert\Delta\mathbf p_{\mathrm{face}}(q)\big\rVert,\qquad
\lVert\Delta\mathbf r_C(q)\rVert=2\sin\tfrac q2\,\big\lVert\Delta\mathbf p_{\mathrm{link}}(q)\big\rVert,\qquad
\Delta\mathbf p_{\mathrm{face}}=\Delta\mathbf p_{\mathrm{link}}-\Delta d\,\mathbf e_z
$$

이다. $\Delta\mathbf p_{\mathrm{face}}$는 proximal contact face에서, $\Delta\mathbf p_{\mathrm{link}}$는 proximal 링크 선(뼈대)에서 본 pole의 변화이고, $\Delta d$는 face 깊이의 변화(가장 얕은 장착에서 $\Delta h$)이다. 등식은 $q=0$의 위치가 같을 때 성립하고, 그 차이($\lVert\Delta\mathbf c(0)\rVert$, $\lVert\Delta\mathbf r_C(0)\rVert$)만큼 어긋난다. 따라서 $\Delta_{\mathrm{contact}}$를 지킨다는 것은 pole을 contact face에 대해 지키는 것이고, $\Delta_{\mathrm{skel}}$을 지킨다는 것은 pole을 뼈대에 대해 지키는 것이다. pad가 $\Delta d$만큼 깊어지면 둘을 함께 지킬 수 없다. 고정 축은 pole이 뼈대에 붙어 있어 $\Delta\mathbf p_{\mathrm{link}}$를 0 가까이 둘 수밖에 없으므로 $\lVert\Delta\mathbf p_{\mathrm{face}}\rVert\ge\Delta d$이고, 이것이 따름정리(H0.4)의 하한이다. 어느 구조든 삼각부등식으로 $\lVert\Delta\mathbf p_{\mathrm{face}}\rVert+\lVert\Delta\mathbf p_{\mathrm{link}}\rVert\ge|\Delta d|$이므로, $q=0$의 위치가 같을 때 $\Delta_{\mathrm{contact}}+\Delta_{\mathrm{skel}}\ge2\sin(q_{\mathrm{req}}/2)\,|\Delta d|$이다(합 하한). 같은 두께에서 두 변화는 서로 맞바뀌므로, 둘 중 무엇이 측정 오차를 예측하는지는 한쪽을 고정한 partial 상관으로만 가를 수 있다.

**face의 자리 (2026-11-27).** 위의 합 하한은 두 face의 깊이 변화가 같을 때($\Delta d$)의 식이다. 일반적으로 링크 선에서 잰 proximal face의 깊이 변화를 $\Delta d_p$, distal face의 깊이 변화를 $\Delta d_d$라 한다. 같은 접촉점 경로를 MCP 축의 링크 선(proximal 링크 좌표계 $\mathcal F_1$, MCP가 돌려도 강체로 함께 돈다)에서 보면
$$
\mathbf c_1(M,q)=\mathbf c(M,q)-d_p(M)\,\mathbf e_z,\qquad
\Delta_{\mathrm{MCP}}(M,M_0)=\max_{q}\big\|\mathbf c_1(M,q)-\mathbf c_1(M_0,q)\big\|
$$
이다. 두 기준의 차이는 상수 $\Delta d_p\,\mathbf e_z$이므로 모든 $q$에서
$$
\Delta_{\mathrm{contact}}+\Delta_{\mathrm{MCP}}\ge|\Delta d_p|,\qquad \Delta_{\mathrm{MCP}}\le\Delta_{\mathrm{contact}}+|\Delta d_p|
$$
이다. 접촉점 경로와 proximal face의 자리를 함께 지키면 MCP에서 본 경로도 지켜진다. 또 $\mathcal F_1$에서 접촉점과 손끝은 $\mathbf c_1-\mathbf r_C=R_q(0,-d_d)$만큼 떨어져 있으므로 $\Delta_{\mathrm{MCP}}+\Delta_{\mathrm{skel}}\ge|\Delta d_d|$이다($\Delta_{\mathrm{skel}}$은 링크 선에서 잰다). MCP에서 본 접촉점 경로와 손끝 경로는 distal face 깊이 변화만큼 함께 지킬 수 없다.

장착 규칙상 pin A가 링크 선 위에 있으면 proximal pad는 링크 선 아래 3 mm(pin 하우징)에서 시작하므로 $d_p=3+h$이고 $\Delta d_p=h-h_0$이다. A의 높이 $a_z$와 B의 높이 $b_z$를 탐색 변수로 풀면(관절축 정렬 제약을 끈다) 하우징이 링크 선 위로 가서 장착을 0까지 줄일 수 있고, $\Delta d_p\ge\max(0,\,h-(3+h_0))$이다. 이것은 spacer가 아니다. pad는 자기 두께의 가장 얕은 깊이에 달리고, 비켜나는 것은 pin이다. CFL에서는 distal phalanx가 도는 점이 링크 전체로 정해지고 pin에 묶이지 않으므로 pin을 옮겨도 접촉점 경로를 다시 맞출 수 있다. 고정 축은 pin이 곧 회전 중심이라 같은 방법을 쓰면 축이 face에서 멀어진다.

**자리와 운동을 함께 지키는 재설계(탐색 단계, 2026-11-27).** $a_z,b_z$를 풀고 같은 study goal 아래에서 $(\Delta_{\mathrm{MCP}},\Delta_{\mathrm{contact}},-\bar C_{\mathrm{pad}})$의 front를 구한 뒤, $\bar C_{\mathrm{pad}}\ge0.70$인 설계 중 $\max(\Delta_{\mathrm{contact}},\Delta_{\mathrm{MCP}})$가 가장 작은 것을 고른다. 결과와 이 정식화를 Study 2 파이프라인에 넣는 일의 상태는 report/KiT/legacy/ssot_2026-12-10/research-objective.md R2.1에 있다.

**다시 설계.** 두께 $h$에서 두 목적을 함께 최적화한다.

$$
\boxed{
\min_{M\in\mathcal M_K}\ \Big(\Delta_{\mathrm{contact}}(M,M_0),\ -\bar C_{\mathrm{pad}}(M)\Big)
\quad\text{s.t.}\quad
\text{study goal}(q_{\mathrm{req}}),\;\;h_1=h_2=h
}
$$

- 탐색 공간, 제약, 장착 규칙은 Study 1과 같다(가장 얕은 깊이, spacer 없음). 목적함수의 coverage도 Study 1의 원기둥 기준 $\bar C_{\mathrm{pad}}$ 그대로이다.
- Coverage의 하한은 두지 않는다. 결과는 front이며, 접촉점 경로를 얼마나 지키면 coverage가 얼마나 남는지를 그대로 보인다.
- Study 1의 설계 $M^\star_K(h)$는 이 탐색의 초기해이므로 front의 coverage 쪽 끝은 $\bar C^\star_K(h)$보다 낮지 않다. 더 높게 나오면 Study 1의 탐색이 최적에 못 미친 것이므로 그 값을 함께 보고한다.

**보고.** 구조, $q_{\mathrm{req}}$, 두께마다
- front $\{(\Delta_{\mathrm{contact}},\bar C_{\mathrm{pad}})\}$;
- 변화가 가장 작은 설계의 $\Delta_{\mathrm{contact}}^{\min}$과 그 coverage, coverage가 가장 높은 설계의 coverage와 그 $\Delta_{\mathrm{contact}}$;
- 고정 축의 하한 $2\sin(q_{\mathrm{req}}/2)\,(h-h_0)$ (A.6.0 H0.4);
- Study 1의 설계 $M^\star_K(h)$의 $\Delta_{\mathrm{contact}}$(접촉점 경로를 목표로 주지 않았을 때의 값);
- 뼈대의 변화 $\Delta_{\mathrm{skel}}$, pad 길이, $q_{\max}$, $MA_{\mathrm{wc}}$.

결과는 seed를 바꿔 반복해 front를 합친다.

**확인하는 것 (H0.4, H2).**
- 고정 축(2R-remote)은 어떤 다시 설계로도 $\Delta_{\mathrm{contact}}$가 하한보다 작아지지 않는다. Front는 그 하한의 한 점으로 모인다.
- 2R-DD와 RCJ는 장착 깊이를 줄인 만큼만 하한보다 작다.
- CFL은 하한보다 훨씬 작은 $\Delta_{\mathrm{contact}}$로 다시 설계되며, 그때 coverage는 $\bar C^\star_K(h)$에 가깝다(접촉점 경로를 지키는 것과 pad 길이를 지키는 것은 같은 조건이므로). 두께가 늘면서 이것이 어디까지 성립하는지가 결과이다.

**해석.** $\Delta_{\mathrm{contact}}^{\min}$이 작고 그때의 coverage가 높은 구조는, interface가 두꺼워져도 접촉점 경로와 접촉면의 양을 함께 지키도록 다시 설계할 수 있다. 이때 바뀌는 것은 mechanism 내부와 뼈대의 운동 $\Delta_{\mathrm{skel}}$이다. Front가 하한의 한 점에 모이는 구조는 interface가 두꺼워지면 접촉점 경로가 반드시 바뀐다. 해를 찾지 못했다는 것은 주어진 탐색 범위와 예산 안에서 찾지 못했다는 뜻이며, $\Delta_{\mathrm{contact}}^{\min}$은 찾은 값이지 증명된 최솟값이 아니다. 이 결과는 2차원 측면 모델, 두 pad의 두께가 같은 경우, 장착 규칙(spacer 없음) 안에서의 비교이다. 얇은 pad를 spacer로 가장 두꺼운 pad의 깊이까지 올려 달면 어느 구조에서나 접촉점 경로가 유지된다. 그러나 이것은 interface가 쓸 공간을 기능 없는 받침으로 채우고, 얇은 interface마다 깊은 설계의 coverage만 남기며(120°에서 3 mm를 9 mm 설계에 달면 CFL 8.6 %p, 2R-remote 18.2 %p 손실), 쓸 수 있는 가장 두꺼운 interface를 미리 정해야 한다. 그래서 spacer는 비교 대상이 아니라 요구조건으로 배제한다. 모든 interface는 자기 두께의 가장 얕은 깊이에 달고, 그 조건 아래에서 접촉점 경로의 변화를 최소화한다.
