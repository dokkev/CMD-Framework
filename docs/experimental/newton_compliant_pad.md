# Newton 변형 pad로 본 pull-out의 effect distortion (VBD, XPBD) — 음성 결과

2026-12-02. 코드 `sim/isaaclab/scripts/study3_measurement/newton_compliant_pad.py`, 로그 `sim/isaaclab/logs/study3/newton_compliant/`,
데이터 `report/KiT/study3/data/newton_compliant_pad.json`.

## 결론 먼저

**Table I에 넣을 행이 없다.** VBD와 XPBD 모두에서, pad를 진짜 변형체(사면체 FEM)로 둔 어떤 구성도 Gate 0을 통과한
grasp를 만들지 못했다(VBD 0/168, XPBD 0/1 environment; 전부 O 손의 feasibility run). 쌍이 하나도 없으므로 E는 정의되지
않는다. 원인은 조정 가능한 parameter가 아니라 Newton 1.6.1에서 변형 pad를 관절 손가락에 붙이는 방법이 없다는 점과,
그 대안들이 이 grasp(마찰로 끼워 잡는 wedge grasp)를 유지하지 못한다는 점이다. XPBD는 그와 별개로 사전에 정한 재료
검사에서 탈락한다.

| solver | material check (전단 강성 / 선형탄성) | Gate 0 통과 | Table I 행 |
|---|---|---|---|
| VBD | 1.02 (통과) | 0/168 | 없음 |
| XPBD | 0.003–0.010 (탈락), 기본 relaxation 0.9에서는 발산 | 0/1 | 없음 |

비교용 현재 Table I (E %, CoDe/Skeleton/Coverage): MJWarp μ 10/222/124; MJWarp soft pad 10/208/129; Drake point 8/86/72;
Drake hydro 13/388/254; Drake soft pad hydro 17/490/347. 이 실험은 여기에 붙일 숫자를 내지 못했다.

## 사전에 정한 gate (실행 전 코드에 고정, 이후 완화하지 않음)

gate 상수와 재료 검사의 통과 기준은 첫 Newton run 전에 스크립트에 넣었고 바꾸지 않았다. 이 문서 자체는 feasibility run
뒤에 썼다(full run은 하지 않았다: 아래 참고).

- Gate 0 (`two_pad_wrench`와 동일): 각 pad의 normal force ≥ 0.2 N, 정지(settle 마지막 10 step에서 속도 < 2 mm/s, spin < 0.1 rad/s),
  두 pad 법선 사이 각과 flexion의 차 ≤ 2°.
- loop 잔차 ≤ 1 mm (시작부터 F_limit까지). kinematic finger에서는 closure table로 자세를 만들기 때문에 자명하게 만족(잔차 < 1e-6 mm)한다.
- 상태가 유한할 것.
- pad: 뒤집힌 사면체 없음(min J > 0), pad가 원통에 0.5 mm 넘게 파고들지 않을 것.
- 재료 검사(solver 단위): 7 mm pad 블록(41 × 19 mm)을 위아래 고정하고 두께의 2 %만큼 전단했을 때, solver 자신의 element
  energy로 계산한 반력이 선형탄성 G·A/t의 ±25 % 안.
- 쌍과 E: `paper-rss/figures/table_signed.py`의 `isaac_friction`과 같은 규칙(네 run이 모두 gate를 통과하고 F_limit이 있으며
  |D_O| > 0인 placement–direction 쌍; E = median |D_H − D_O| / |D_O|; 쌍 < 10이면 †). 해상도는 하중 한 step(손가락 하나당 0.022 N).

## 설정

- 장면: 손가락 하나(middle). `two_pad_wrench`의 세 손가락은 같은 형상이고 각각 하중의 1/3을 받으므로, 원통 길이 70/3 mm,
  질량 50/3 g, 하중 속도·상한·contact-loss 기준을 1/3로 두면 손가락 하나의 측정이 같다(F_limit은 손가락 하나 기준).
  placement는 e17(`two_pad_grasps.json`), environment마다 Newton world 하나.
- pad: 설명 파일의 pad 상자(O 3 mm, 재설계 7 mm)를 채우는 사면체 격자, 길이 방향 약 1.25 mm, 폭 4칸, 두께 방향 약 1.75 mm
  (O 2층, 7 mm 4층). 딱딱한 pad collider는 끔.
- 재료(모든 손 공통): LUMO-Framework가 SolverVBD로 검증한 silicone(Smooth-On Solaris; μ 98.5 kPa, λ 9.75 MPa, ν ≈ 0.495,
  990 kg/m³, 감쇠 10 Pa·s; E ≈ 0.29 MPa). 접촉도 LUMO 값(3e4 N/m, 0.282 N·s/m, margin 0.1 mm, iteration 10). 첫 시도는
  E 0.5 MPa, ν 0.45였다.
- 마찰: VBD는 particle–shape 쌍을 √(μ_p μ_s), XPBD는 (μ_p + μ_s)/2로 섞는다. 원통은 μ = 1로 두고 particle 쪽을 VBD μ², XPBD
  2μ − 1로 두어 쌍의 계수가 정확히 1.3 / 2.0이 되게 했다(원통과 손의 강체 접촉 마찰은 두 조건에서 같음).

## 시도와 결과 (시간 순)

1. **손 관절을 solver 안에 둔 경우(`--finger dynamic`), mounting layer를 kinematic으로 두고 반력을 명시적으로 phalanx에 가함.**
   Newton에는 VBD·XPBD 어느 쪽에도 particle을 강체에 붙이는 기능이 없어서 이렇게 했다. 접촉 전에도 반력이 substep마다
   부호를 바꾸며 3–20배씩 커져 발산했다. dt를 1/6000 s까지 줄이기, 반력 저역통과, 구조 관절 강성 1e8, servo armature
   (export의 0.0031 kg·m², MuJoCo-Warp가 쓰는 값)를 body 관성으로 넣기 모두 효과가 없었다. 무거운 pad 층을 가벼운 강체에
   명시적으로 묶는 결합 자체가 불안정하다.
2. **Newton의 실험적 `SolverCoupledADMM.add_body_particle_attachment`** (손 entry와 pad+원통 entry, 둘 다 VBD): 안정했고
   four-bar loop 잔차는 0.1–0.6 µm로 2026-11-21의 VBD loop 문제는 이 느린 동작에서 재현되지 않았다. 그러나 pad 힘이 5 s 동안
   0.16 → 0.9 N으로 계속 기어 올라 준정적 평형에 이르지 못했고, release 뒤 원통이 움직이지 않는 비물리적 상태가 되었다.
3. **LUMO 방식(`--finger kinematic`, coordinator 제안):** phalanx를 손 자신의 closure table로 자세를 정한 kinematic body로 두고,
   pad mounting layer를 매 substep 두 state buffer 모두에서 phalanx 자세로 되돌린다(LUMO의 fixed boundary). 여기서 확인한 것:
   - VBD 재료는 맞다: 전단 강성 1.02 × 선형탄성.
   - 원통을 pad에 누르는 시험: vertex 접촉은 누른 힘(5, 20 N)을 3 % 안에서 재현한다. LUMO의 full-surface 접촉은 같은 설정을
     두 번 돌렸을 때 한 번은 20 N에서 원통이 pad를 뚫고 지나갔다(비결정적 tunnelling). 그래서 vertex 접촉으로 바꿨다.
   - D6 관절에 달린 강체에는 VBD의 particle 접촉력이 작용하지 않는다(20 N에서 pad를 통과). 원통은 자유 강체로 두고, 붙잡는 동안은
     정적 body(역질량 0), release는 질량을 1e4배에서 30 step 동안 원래 값으로 줄이는 방식으로 대신했다.
   - 정역학: 두 pad만으로 원통을 잡으려면 q0 + 5° ≥ 180° − 2·atan μ (μ 1.3에서 75.2°)여야 한다. MuJoCo-Warp 기준 run에서도
     q0 ≥ 85°만 Gate 0을 통과한다. 그래서 q0 < 70°는 돌리지 않았다(이 쌍들은 어차피 쌍에 들어갈 수 없다).
   - **position hold** (coordinator 제안, 명령 모델이 impedance에서 위치 유지로 바뀜): 5° 과잉 굽힘이 distal pad에 약 300 N을
     만들고(J 0.55), release 때 원통이 손바닥 쪽(−x)으로 튀어나가 접촉을 잃는다. 기준(MJWarp)의 grasp 힘은 손가락 하나당
     0.5–3 N이므로 이 명령 모델은 다른 regime이다. 같은 setpoint에서 재설계마다 pad 압착이 다르다는 점은 남지만, grasp가 하나도
     서지 않으므로 의미를 따질 단계에 이르지 못했다.
   - **준정적 impedance** (K_q 5 N·m/rad, MCP는 servo kp; 매 control step 측정한 pad 힘에 맞춰 flexion과 MCP 각을 relax):
     pad 내부 응력이 울려서(접촉이 없는데도 mounting node에 최대 28 N) 그 힘이 impedance로 들어가 흔들렸다. pad 감쇠 100 Pa·s,
     힘 필터, relax 0.1–0.5, substep 30으로 울림은 줄었지만, 붙잡는 동안 proximal pad 하중이 0이라 release 때 원통이 proximal pad를
     따라 −x로 미끄러져 나간다. μ 2.0, q0 100°와 110°에서도 같다. 기준에서는 release 동안 손가락이 동역학적으로 따라가며 proximal pad
     하중이 생겨 wedge가 잠기는데, 이 준정적 대체로는 그 과정이 재현되지 않는다.
4. **XPBD:** soft body pass가 Jacobi라 기본 relaxation(0.9)에서는 고정 node가 있는 pad가 정지 상태에서도 발산한다(블록이 166 m
   이동). relaxation ≤ 0.1에서 안정하지만, Newton XPBD의 사면체 제약 C = tr(FᵀF) − 3은 미소 변형에서 전단 강성이 0이라(순수 전단에서
   C = γ², 에너지 ∝ γ⁴) 전단 강성이 선형탄성의 0.3–1 %다. 사전에 정한 재료 검사 탈락으로 pull-out은 돌리지 않았다(dynamic finger
   초기 run 1개는 비유한 상태).

## gate 통과율과 시간

- VBD: 168 environment(30개 run, 전부 O, μ 1.3 위주, μ 2.0 일부) 중 Gate 0 통과 0. kinematic finger 구성에서는 loop·finite·pad
  gate는 거의 모두 통과(40/40, 40/40, 39–40/40)하고 탈락은 전부 "pads"(release 뒤 접촉 상실)와 그에 딸린 "angle"이다.
  dynamic finger 구성은 finite 탈락.
- XPBD: 1/1 탈락(비유한), 재료 검사 탈락.
- 시간: kinematic finger, 40 environment run 하나(release에서 grasp가 빠지면 하중 단계가 곧 끝남)가 약 20 s(substep 10)–60 s(substep 30).
  grasp가 섰다면 손가락당 26.7 N까지 ramp가 40 s(1200 control step)라 hand × μ × radius 16 run에 solver당 약 1–2 h로 예상했으나
  여기까지 가지 못했다.

## 판정

- **VBD:** 재료와 접촉 자체는 검증을 통과하지만(전단 1.02, 누름 3 %), (a) 변형 pad를 관절 손가락에 두 방향으로 붙이는 안정한 방법이 없고
  (명시적 결합은 발산, ADMM은 평형에 이르지 못함), (b) 손가락을 kinematic으로 두면 기준과 같은 마찰 wedge grasp가 release를
  넘기지 못한다. Table I 행으로 쓸 수 없다.
- **XPBD:** 재료가 고무가 아니다(전단 강성이 거의 0). Table I 행으로 쓸 수 없다.

논문에 쓸 수 있는 문장은 "Newton의 변형 pad(VBD, XPBD)로는 이 pull-out을 검증된 상태로 돌릴 수 없었다" 정도이며, 그 근거는 위 세 가지
(결합 방법 부재, wedge grasp 미재현, XPBD 재료)다.

## 다음에 해볼 만한 것 (하지 않음)

- 손가락 동역학을 다른 solver(MuJoCo-Warp)에 두고 pad만 VBD에 두는 coupled 구성(`code_isaaclab.physics.coupled_vbd_cfg`, 2026-11-08에는
  가벼운 자유 강체가 튕겨 나감)을 ADMM attachment로 다시 시도. 단 그러면 "VBD 행"이 아니라 혼합 solver다.
- release를 D6 drive 대신 원통 자체에 implicit 스프링을 거는 방식으로 바꾸려면 VBD가 관절 달린 강체에 particle 접촉을 적용해야 한다
  (현재 미지원으로 보임; 재현 스크립트는 로그의 scratch 시험과 같은 구성).

## 추가 시도 (2026-12-02 오후): ADMM attachment 진단과 XPBD 대안 재료

coordinator 요청(제한 시간 약 2.5 h). 계획: SolverCoupledADMM attachment로 관절 손가락(자체 PD/impedance, MJWarp와 같은
K_q 5 N·m/rad)에 VBD pad를 붙이고, 먼저 **고정된 원통**에 pad를 누른 채 pad normal force가 0.5 s 동안 2 % 안에서 평탄해지는지
본 뒤에만 release와 ramp로 간다. gate는 바꾸지 않았다.

probe 구성: O, μ 1.3, q0 100°(통과 가능한 placement), 방향 −z, 원통은 hold 동안 정적 body(역질량 0, D6 대신 자유 강체),
hold 300 control step(10 s). 손 형상 collider는 원통과 충돌하지 않게 하고 pad만 닿게 했다. 진단 변수: 명령 q(105°) 대 측정 q,
MCP 각, distal pad normal force, attachment gap(mounting particle과 body 위 대응점 사이 최대 거리). 기록:
`sim/isaaclab/logs/study3/newton_compliant/admm_probes/*.txt`.

| probe | attach k [N/m/node] | ADMM iter / ρ / Baumgarte | substep | hold 중 attachment gap | distal pad force | 측정 q (명령 105°) |
|---|---|---|---|---|---|---|
| probe1 | 1e4 | 5 / 50 / 0.01 | 10 | 1.8 → 6.7 mm | 1 → 17 → 7 → 28 → 5 N (요동) | 104.98° |
| k6 | 1e6 | 5 / 50 / 0.01 | 10 | 1.7 → 4.6 mm | 1 → 16 → 6 → 11 N | 104.98° |
| k6i20 | 1e6 | 20 / 500 / 0.01 | 10 | 접촉 전 0.05 mm, 접촉 후 3.5 → 9.7 mm | 39 → 13 → 26 N | 104.5° |
| k5i20 | 1e5 (kd 1) | 20 / 500 / 0.01 | 10 | 3.0 → 4.4 mm | 28 → 18 → 20 N | 104.5° |
| b05 | 1e5 | 20 / 500 / 0.05 | 10 | 4.4 → 11.6 mm | 16 → 29 → 50 → 72 → 90 N (단조 증가) | 105.5 → 106.8° |
| b1s30 | 1e5 | 20 / 500 / 0.1 | 30 | 접촉 전에 이미 7.6 mm | – | – |
| b3 | 1e6 | 20 / 500 / 0.3 | 10 | close 중 55 mm, 이후 NaN | – | – |
| b8 | 1e6 | 10 / 500 / 0.8 | 10 | NaN | – | – |

진단(어느 쪽 원인인가):
- **impedance drive 적분 아님:** 측정 q가 명령 105°에서 0.5° 안에 머문다. pad가 10–40 N을 받는다면 K_q 5 N·m/rad에서 손가락은
  수 도 열려야 하는데 열리지 않는다. pad 힘이 손가락에 전달되지 않는다는 뜻이다(b05에서는 오히려 명령보다 더 굽힘).
- **원인은 attachment 자체:** pad가 원통에 닿는 순간 mounting particle이 phalanx 위의 제자리에서 mm 단위로 떨어져 나간다
  (pad 두께가 3 mm인데 gap 3–12 mm). Newton의 ADMM body–particle attachment는 속도 수준 제약에 Baumgarte 위치 보정을 더한
  것인데(`attach_rp_compute_u_target_kernel`: u = (baumgarte/dt)·gap), 보정이 작으면(0.01–0.05) 위치 오차가 쌓여 pad가 손가락에서
  미끄러지고 pad 힘이 평탄해지지 않으며(b05는 90 N까지 단조 증가), 크게 하면(0.1–0.8) 접촉 전에 이미 벌어지거나 발산한다.
  attachment 강성(1e4–1e6/node), ADMM iteration(5–20), penalty ρ(50–500), dt(1/300–1/900 s)는 이 결과를 바꾸지 않았다.
- **pad 감쇠 부족 아님:** pad 재료와 접촉은 kinematic 부착 시험에서 이미 검증됐다(전단 1.02, 누름 3 %). 힘이 커지는 것은 pad가
  손가락에서 밀려나며 원통 쪽으로 쌓이기 때문이다.

따라서 0.5 s 동안 2 % 안에서 평탄해지는 구성을 찾지 못했고, 사전 계획대로 release와 ramp로 가지 않았다. O의 Gate 0 통과가 없으므로
CoDe, Skeleton, Coverage 실행도 하지 않았다.

### XPBD 대안 재료

Newton 1.6.1의 `SolverXPBD`는 사면체에 `solve_tetrahedra` 하나만 쓴다(`solver_xpbd.py`). 그 제약은 C_dev = tr(FᵀF) − 3,
C_vol = det F − 1 + a이고, 선택할 수 있는 다른 에너지(Neo-Hookean, StVK)나 생성자 옵션은 없다. `add_soft_mesh`, `add_soft_grid`는
k_mu, k_lambda, k_damp만 받는다. `kernels.py`에는 `solve_tetrahedra2`(C = √(tr − 3), Macklin식 Neo-Hookean 변형)가 있지만
어디에서도 호출되지 않는 죽은 코드라서 설정으로 켤 수 없다. 그러므로 **이 Newton 버전의 XPBD는 재료 검사를 통과할 수 없다.**
여기서 멈췄다.

### 갱신된 판정

| solver | E (CoDe / Skeleton / Coverage) | 쌍 | Gate 0 통과 | 결정적 원인 |
|---|---|---|---|---|
| VBD | 정의 안 됨 / 정의 안 됨 / 정의 안 됨 | 0 / 0 / 0 | 0/168 (+ ADMM probe 8개, 어느 것도 hold에서 평탄해지지 않아 release 전에 중단) | 관절 손가락에 pad를 붙이는 유일한 Newton 기능(ADMM attachment)이 접촉 하중에서 pad를 붙잡지 못함(gap 3–12 mm, 힘 미수렴, 보정을 키우면 발산). kinematic 손가락으로 대체하면 마찰 wedge grasp가 release를 넘기지 못함 |
| XPBD | 정의 안 됨 | 0 | 0/1 | 사면체 제약의 미소 전단 강성이 0이고(재료 검사 0.3–1 %), 다른 에너지를 고를 방법이 없음 |
