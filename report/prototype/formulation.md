# Prototype formulation: the unified optimization problem

The prototype's optimization problem. Its quantities (A.5.1-A.5.3) are defined in `report/KiT/study0/formulation.md`. Split from the former `problem_formulation.md` (2026-12-10); section numbers (A.x) are kept so that citations in code and reports still find their place.

### A.5.4. 통합 최적화 문제

Prototype 설계는 2목적 최적화 문제로 정식화된다.

$$
\boxed{
\begin{aligned}
\underset{M}{\operatorname{maximize}}
\quad&
\big(\bar C_{\mathrm{pad}}(M),\;MA_{\mathrm{wc}}(M)\big)\\[8pt]
\text{subject to}\quad&
K=K_{\mathrm{CFL}},\\
&
\mathbf m_{\min}\leq\mathbf m(M)\leq\mathbf m_{\max},\\
&
\mathcal F_{\mathrm{static}}(M),\quad
\mathcal F_{\mathrm{motion}}(M),\\
&
\gamma_{\min}\leq\gamma(M,\mathbf q)\leq\gamma_{\max}\quad\forall\,\mathbf q\in\mathcal Q_{\mathrm{req}},\\
&
MA_{\mathrm{wc}}(M)\geq MA_{\min}
\end{aligned}
}
$$

$\mathcal F_{\mathrm{static}}$과 $\mathcal F_{\mathrm{motion}}$은 형상 $\mathcal G(M,\mathbf q)$로 판정하는 기하학적 조건이다. 앞의 것은 기준 자세에서 손가락이 조립된다는 것을, 뒤의 것은 요구 운동 구간 전체에서 self-collision이 없다는 것을 뜻한다(A.4). Transmission angle과 mechanical advantage 조건은 같은 구간에서 힘 전달이 안정적이고 충분하다는 것을 뜻한다(A.5.2). $MA_{\mathrm{wc}}\ge MA_{\min}$은 최악의 경우 전달비 $\left|dq_2/d\theta_{\mathrm{pip}}\right|$가 $1/MA_{\min}$ 이하라는 것과 같다. Motion feasibility와 transmission angle 조건을 함께 만족하는 것은 $q_{\max}(M)\ge q_{\mathrm{req}}$와 같다.

두 목적은 서로 맞선다. Pad를 길게 두어 coverage를 늘리는 링크 배치와, 요구 운동 구간 전체에서 PIP actuator의 토크를 손끝까지 잘 전하는 링크 배치는 일반적으로 같지 않다. 따라서 해는 하나의 설계가 아니라 Pareto front이며, 제작할 설계는 그 위에서 고른다. $MA_{\min}$은 front가 쓸모없는 전달까지 내려가지 않게 하는 하한으로 남는다.

결과 설계의 $q_{\max}$는 제약을 얼마나 여유 있게 만족하는지를 보여 주는 값으로 함께 보고한다.
