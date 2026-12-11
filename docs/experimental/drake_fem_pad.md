# Drake FEM pad로 본 pull-out의 effect distortion (e21fem)

2026-12-02. 코드 `sim/drake/two_pad_fem.py`, 로그 `sim/drake/logs/dk_<hand>_mu<mu>_fem-e21fem_r<rho>.json`,
데이터 `report/KiT/study3/data/drake_fem_pad.json`.

## 결론 먼저

**Table I 후보 행으로 쓸 수 있다.** 사전에 정한 FEM sanity gate는 e21 Gate 0을 통과한 모든 run에서 통과했다(solver failure 0,
뒤집힌 사면체 0, 최대 부착 drift 0.035 mm, 준정적 편차 최대 1.1 %, 접촉면 법선 오차 최대 0.04°). Gate 0 탈락은 모두 e21형
(두 pad 미접촉 또는 각도)으로 낮은 q0(80–90°)와 높은 q0(110–115°)에 몰려 있다. 순서는 다른 Drake 행과 같다(CoDe가 가장 작음).

| 설정 | CoDe (`mrmid_free`) | Skeleton (`conv_e25`) | Coverage (`U`) |
|---|---|---|---|
| **Drake FEM pad (이번)** E % (쌍) | **21** (34) | **159** (31) | **103** (31) |
| signed bias 중앙값 % | −21 | +158 | +102 |
| \|bias\| 사분위 25/75 % | 14 / 27 | 130 / 171 | 84 / 111 |
| O effect D_O 중앙값 (N, ×3) | 4.50 | 4.47 | 4.47 |
| 비교: Drake point / hydro / soft pad hydro | 8 / 13 / 17 | 86 / 388 / 490 | 72 / 254 / 347 |

주의할 점: (1) time step 2 ms(e21 1 ms). probe에서 D_O가 1 ms 대비 −4 %로 세 방향에 고르게 이동했다. (2) noise floor(O의
setpoint +0.05° run)는 재지 않았다. (3) 쌍 수는 31–34로 e21(~50)보다 적다. 대부분의 +x pull은 80 N 상한까지 event가 없어서
F_limit이 없고, 범위가 q0 ≥ 70°이기 때문이다. (4) settle 끝 pad 힘은 O에서 중앙값 5.6 N(손가락 하나)으로 e21 point(~1 N)나
hydro(~2 N)보다 크다. LUMO 재료의 3 mm pad가 그 contact 모델들보다 단단하다는 뜻이고, 손마다 재료는 같다.

## 사전에 정한 gate (full run 전에 이 문서와 코드에 고정, 이후 완화하지 않음)

- **Gate 0 (e21 그대로):** settle 끝에서 각 pad의 normal force ≥ 0.2 N, 정지(settle 마지막 10 step에서 원통 속도 < 2 mm/s,
  spin < 0.1 rad/s), 두 pad 법선 사이 각과 측정 flexion의 차 ≤ 4°. 로그의 `gate0.e21`.
- **FEM sanity (settle 끝에서, 하나라도 실패하면 그 run은 Gate 0 탈락으로 취급):**
  - solver failure 없음(e21과 달리 작은 time step으로 재시도하지 않는다), 뒤집힌 사면체 없음(모든 사면체 부피비 > 0).
  - pad 부착 drift < 0.2 mm: distal pad의 mounting face vertex(고정 구속 대상)가 phalanx에서 있어야 할 자리에서 벗어난 최대 거리.
    proximal pad는 phalanx가 world에 용접되어 있어 wall boundary condition(변위 0)으로 붙였으므로 drift는 정의상 0.
  - 준정적 pad force: settle 마지막 0.5 s(15 env step) 동안 각 pad normal force의 (max − min) / |mean| ≤ 2 %.
  - contact normal 타당성: 각 pad에서 접촉면(contact mesh)의 면적 가중 평균 법선이 원통의 반경 방향(접촉점 → 원통 축)과
    15° 이내, 그리고 pad가 원통에 주는 합력이 friction cone 안(|f_t| / f_n ≤ 1.05 μ).
- **ramp 중:** 10 env step마다와 event 시점에 drift < 0.2 mm, 부피비 > 0을 계속 검사. 실패하면 그 run은 F_limit 없음(event `fem_fail`).
- **쌍과 E:** `sim/drake/analyze.py::error`(= `paper-rss/figures/table_signed.py::drake`)와 동일. 네 run(O·H × μ 1.3·2.0)이 모두
  Gate 0(위 FEM gate 포함)을 통과하고 F_limit이 있으며 |D_O| > 0인 (radius, placement, direction) 쌍에서
  E = median |D_H − D_O| / |D_O|, D = F_limit(2.0) − F_limit(1.3). bias = median (D_H − D_O) / D_O.
- **placement 범위(사전 지정):** q0 ≥ 70° (두 radius). 두 pad 정적 hold 조건 q0 + 5° ≥ 180° − 2 atan μ가 μ 1.3에서 q0 ≥ 70.2°를
  요구하고, e21 point/hydro에서 Gate 0을 통과한 placement가 사실상 모두 이 범위에 있다(쌍은 μ 1.3 run이 있어야 생기므로
  q0 < 70°는 쌍을 만들 수 없다).
- **실행 순서(사전 지정):** O를 먼저 모든 key(두 radius × q0 ≥ 70° × 네 방향, 두 μ)에서 돌리고, 재설계 손은 O의 두 μ run이 모두
  gate를 통과하고 F_limit이 있으며 D_O ≠ 0인 key에서만 돌린다(`--pairable_only`). 쌍은 O의 두 run 없이 생기지 않으므로 E는
  전체 key를 돌린 것과 같다. 재설계 손의 gate 통과율은 이 key 집합 위의 값이다.
- **수치 설정(probe 뒤, full run 전에 고정):** time step 2 ms, 사면체 해상도 4 mm. O, ρ 15 mm, q0 95°, 세 방향, 두 μ의 probe에서
  D_O는 1 ms 대비 2 ms가 −4 %(세 방향 모두), 5 ms가 −12 ~ −15 %였고, 해상도 3 mm는 4 mm 대비 settle 힘 −2.5 %였다.
  1 ms는 run당 약 4분(2 ms의 2배)이라 예산(~3 h)에 들어가지 않는다. e21(강체 point/hydro)은 1 ms다.

## 설정

- 장면: e21(`sim/drake/two_pad_drake.py`, limit task)과 동일. 손가락 하나, O의 impedance setpoint q0 + 5°(K_Q 5 N·m/rad,
  D_Q 0.08 N·m·s/rad), 원통 hold → close(40 step) → hold(30) → release → settle(120 step, 1/30 s) → 하중 ramp(2/3 N/s, 상한 80/3 N,
  F_limit은 ×3 보고), event는 slip(> 10 mm/s) / loss(< 0.2/3 N) / collapse(5 mm). 원통과 pad만 충돌.
- pad: 각 손 설명 파일의 pad 상자(footprint, 두께, mount; O 3 mm, 재설계 7 mm, 폭 19 mm)를 구조 격자 사면체(Kuhn 6분할,
  해상도 4 mm, 두께 방향 최소 2층; O proximal pad 513 → 216 vertex)로 만든 Drake `DeformableModel` FEM body. distal pad는
  `AddFixedConstraint`로 distal phalanx의 mounting face에, proximal pad는 phalanx가 world에 용접되어 있어(SAP는 속도 없는
  clique에 구속을 받지 않음) mounting face vertex를 wall boundary condition(변위 0)으로 고정. 강체 pad collider 없음.
- 재료(모든 손 공통): LUMO silicone, E = 0.294 MPa, ν = 0.495(μ 98.5 kPa, λ 9.75 MPa), 990 kg/m³, linear corotated, Rayleigh
  stiffness damping 0.01 s. (stiffness damping 0에서는 probe에서 env step(1/30 s)당 60 s로 사실상 멈춤.)
- 마찰: 원통에도 pad와 같은 μ를 주어 어떤 결합 규칙에서도 쌍의 계수가 μ(e21과 같은 방식). 원통은 rigid hydroelastic
  표현(해상도 0.5 mm)으로 deformable–rigid 접촉에 참여.
- solver: SAP, time step 2 ms(위 probe 참고).

## 결과

### gate 통과율 (run 수 기준, 두 radius 합)

재설계 손은 `--pairable_only`로 O에서 쌍이 될 수 있는 50 key에서만 돌렸다.

| 손 / μ | runs | e21 Gate 0 | + FEM sanity (= gate0.pass) | F_limit 있음 | ramp 중 fem_fail | solver fail |
|---|---|---|---|---|---|---|
| O 1.3 | 80 | 60 | 60 | 50 | 0 | 0 |
| O 2.0 | 80 | 80 | 80 | 70 | 0 | 0 |
| CoDe 1.3 | 50 | 38 | 38 | 37 | 0 | 0 |
| CoDe 2.0 | 50 | 34 | 34 | 34 | 0 | 0 |
| Skeleton 1.3 | 50 | 32 | 32 | 31 | 0 | 0 |
| Skeleton 2.0 | 50 | 32 | 32 | 31 | 0 | 0 |
| Coverage 1.3 | 50 | 32 | 32 | 31 | 0 | 0 |
| Coverage 2.0 | 50 | 32 | 32 | 31 | 0 | 0 |

FEM gate가 e21 Gate 0을 통과한 run을 떨어뜨린 경우는 없다(attach/invert/quasi-static/normals 실패 모두 0). Gate 0 탈락
사유는 O μ 1.3에서 q0 70–75°(정적 불가능 영역), 재설계에서 q0 80–90°의 한 pad 미접촉(`pads`)과 Skeleton·Coverage의
q0 110–115° 각도 조건(`angle`)이다. O의 F_limit 없음은 대부분 +x(80 N까지 event 없음)다.

### E

위 결론 표. E = median |D_H − D_O| / |D_O|, 정의와 쌍 규칙은 `analyze.error` 그대로이고 로그는
`analyze.load_drake(h, mu, "fem", "e21fem", r)`로 읽힌다. CoDe는 effect를 줄여서 보고(bias −21 %), Skeleton·Coverage는
부풀려서 보고한다(+158 %, +102 %).

### wall time

- O: 160 run, 8 worker, 4995 s(83 min). +x run은 하중 상한까지 가서 run당 ~500 s, 나머지는 ~100–150 s.
- 재설계: 300 run, 8868 s(148 min). 후반은 사용자 요청으로 4 core, nice 19로 돌았다.
- 합계 약 3.8 h(목표 ~3 h 초과). probe 비용은 별도(약 40분).

### probe와 점검 로그 (`sim/drake/logs/`)

- `dk_O_mu{1.3,2}_fem-probe-dt{5e-3,2e-3,1e-3}_r15.json`: time step 수렴(O, q0 95°, +x−z/−z/−x).
  D_O (N): 1 ms 4.53/3.87/5.27, 2 ms 4.33/3.73/5.07, 5 ms 3.93/3.40/4.47.
- `dk_{U,mrmid_free}_mu1.3_fem-probe-7mm_r15.json`: 7 mm pad 동작 확인.
- `dk_{O,U}_mu{1.3,2}_hydro-dt5chk_r15.json`: 강체 hydro e21을 5 ms로 다시 돌린 것. F_limit이 1 ms 대비 중앙값 4–17 % 달라졌고
  (r 15 E_U 314 % → 235 %), 그래서 5 ms를 쓰지 않았다.
- 실행 로그: `e21fem_O.out`, `e21fem_H.out`.

## 판정

후보 행으로 넣을 수 있다. 사전에 정한 gate는 모두 그대로 적용했고 완화하지 않았다. 재료는 모든 손에서 같고, 손마다 다른 것은
pad 기하뿐이다. 행 값은 **CoDe 21 % / Skeleton 159 % / Coverage 103 %** (쌍 34/31/31)다. Table I에 넣을 경우 표시해야 할 한계는
time step 2 ms(1 ms 대비 D_O −4 %), noise floor 미측정, 쌍 수가 e21보다 적다는 점이다. 확장(noise floor, 1 ms 부분집합, 다른
radius)은 손마다 placement 몇 개로 시작해서 검토 뒤에 키운다.

## e23fem: grasp acquisition with FEM pads (probe only, 2026-12-03; not run)

`sim/drake/two_pad_fem_acq.py` runs experiment 23's pullin task on two_pad_fem's FEM pads (O, CoDe, Skeleton,
Coverage; offsets 3/6 mm, loads 1.5 N, spin damping 2.0, r 15/20, mu 1.3/2.0). Pre-set FEM gate: no solver failure,
no inverted tetrahedron and attached vertices within ATTACH_MM at the end of the hold; pairs by analyze_roll's pullin
rule.

Probe (4 placements, r 15, offset 3, both mu; ~7 s per run on 4 workers):
- Without a seat, the instant tip load slid the cylinder off the soft pad's end before its normal force built
  (normal 0.3 N at the first step against 0.5 N tip load per finger).
- With a 1/3 s seat under the face load alone: O (3 mm pad) still expelled the cylinder at the first step (likely an
  initial overlap between the rigid cylinder and the FEM mesh); Skeleton (7 mm) held it, drew it 11-15 mm, but
  inverted tetrahedra in every run (vol ratio -0.08 to -0.24), so the FEM gate failed 8/8.
- Stopped before any full run: the contact initialisation and mesh need debugging, not an unattended batch. The probe
  logs (tag probe23fem) were kept out of the analysis.
