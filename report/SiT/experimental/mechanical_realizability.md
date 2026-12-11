# Track D — 기구적 구현 가능성 (2026-12-10)

> D3/D3b는 [Study 1](../study1/study1.md#6-mechanical-realization)의 정식 근거로 승격했다. 이 문서는 원본 해석 기록이며 남은 기구 검증은 Study 1 closure로 관리한다.

## D3. 브리지가 받아들여야 하는 운동

### 질문

같은 pad(끝 위치, 두께)를 두고 CFL과 고정축(revolute) 관절 중 어느 쪽이 연속 브리지에 더 쉬운 운동을 주는가?
2R-DD와 2R-remote는 축이 같으면 운동이 같고, 간극을 무엇이 채우는지(2R-DD는 서보 하우징)만 다르다. 그래서 이 절은
"운동"만 비교하고, "공간"은 따로 다룬다.

### 방법

CFL은 프로토타입 run_004의 실제 4절 운동(`output/stay_in_touch/bridge/trajectory.json`). revolute는 같은 pad를
q = 0에서 같은 자리에 두고 축 높이만 바꿨다(간극 중앙 x = 50.65 mm; z = 0은 링크 선, −4는 pad 받침면, −8은 pad 면,
+4는 링크 선보다 등 쪽). 굴곡 q마다:

- chord: 브리지가 잇는 두 pad 면 끝 사이 거리 (q = 0에서 L0 = 21.7 mm)
- chord ratio: chord ÷ (길이 L0의 띠가 상대 회전만큼 고르게 휠 때의 chord). 1보다 작으면 브리지가 접히거나 압축돼야 한다
- misfit: 고르게 휜 띠의 끝과 실제 distal pad 끝 사이 거리
- 단단한 4 mm pad끼리 겹치기 시작하는 q

스크립트 `design/scripts/stay_in_touch/articulation_bridge.py`, 데이터 `report/SiT/data/articulation_bridge.json`.

### 결과

칸: chord ratio / misfit [mm].

| articulation | rigid pads overlap from [deg] | q 30 | q 60 | q 90 | q 120 |
|---|---|---|---|---|---|
| CFL run_004 | 156.0 | 0.68 / 6.9 | 0.41 / 12.4 | 0.19 / 15.9 | 0.05 / 17.3 |
| revolute, axis on the link line (2R-DD finger: z 0) | 108 | 0.78 / 4.6 | 0.52 / 9.9 | 0.21 / 15.5 | 0.17 / 21.0 |
| revolute, axis at the mounts (z -4) | 140 | 0.88 / 2.6 | 0.71 / 5.9 | 0.50 / 9.8 | 0.22 / 14.0 |
| revolute, axis at the faces (z -8) | none ≤ 180 | 0.98 / 0.5 | 0.91 / 1.9 | 0.79 / 4.2 | 0.60 / 7.1 |
| revolute, axis 4 mm dorsal of the link line (z +4) | 85 | 0.69 / 6.7 | 0.33 / 13.9 | 0.08 / 21.2 | 0.55 / 27.9 |

### 읽기

> 해석은 [SiT Study 1](../study1/study1.md#interpretations-moved-from-the-experimental-records-2026-12-11)로 옮겼다 (2026-12-11). 이 문서는 raw 데이터와 세부를 남긴다.

### 다른 설명과 빠진 것

> 해석은 [SiT Study 1](../study1/study1.md#interpretations-moved-from-the-experimental-records-2026-12-11)로 옮겼다 (2026-12-11). 이 문서는 raw 데이터와 세부를 남긴다.

## D3b. 같은 브리지를 elastica로 풀면

### 방법

기존 브리지 모델(`bridge_elastica.py`: 평면 신장 elastica, TPU E = 26 MPa, 폭 20 mm, 벽 0.8 mm; 곧은 P1과 등 쪽으로
3·6 mm 휘어 든 P3 두 가지)을 그대로 두고, 움직임만 CFL과 revolute로 바꿨다. revolute 축은 링크 선(z = 0; 8 mm 핀과
1 mm 벽이면 축은 받침면 위 z = +1 이상이어야 하므로 z = 0도 이미 후한 값)과, 실현 불가능한 상한으로 받침면(z = −4).
단단한 pad가 겹치기 전까지만 계산했다. 스크립트 `design/scripts/stay_in_touch/articulation_elastica.py`, 데이터
`report/SiT/data/articulation_elastica.json`.

### 결과

칸: 최대 재료 변형률 / 관절 토크 [N·mm] (E 26 MPa 기준) / 브리지가 pad 면 아래(물체 쪽)로 튀어나온 깊이 [mm].

| 운동 | 브리지 | 계산 끝 [deg] | q 60 | q 90 | q 104 | 끝까지의 최대 |
|---|---|---|---|---|---|---|
| CFL run_004 | P1 | 150 | 19.4% / 14.6 / 1.9 | 23.1% / 7.8 / 0.6 | 24.2% / 3.6 / 0.1 | 24.6% / 24.7 / 3.0 |
| CFL run_004 | P3-u3 | 150 | 13.6% / 9.2 / 1.8 | 16.7% / 5.1 / 0.6 | 17.6% / 2.5 / 0.1 | 18.0% / 10.8 / 2.3 |
| CFL run_004 | P3-u6 | 150 | 8.9% / 4.7 / 1.8 | 11.1% / 2.6 / 0.6 | 11.7% / 1.4 / 0.1 | 12.0% / 5.2 / 2.0 |
| revolute, axis on the link line (z 0) | P1 | 107 | 16.7% / 17.2 / 3.7 | 22.6% / 22.5 / 1.1 | 25.9% / 26.3 / 0.0 | 26.4% / 26.6 / 3.9 |
| revolute, axis on the link line (z 0) | P3-u3 | 107 | 11.2% / 10.3 / 3.7 | 16.3% / 14.8 / 1.1 | 19.1% / 17.7 / 0.0 | 19.5% / 18.0 / 3.9 |
| revolute, axis on the link line (z 0) | P3-u6 | 107 | 7.1% / 5.0 / 3.6 | 10.8% / 7.9 / 1.1 | 12.8% / 9.6 / 0.0 | 13.1% / 9.7 / 3.8 |
| revolute, axis at the mounts (z -4, infeasible bound) | P1 | 139 | 11.9% / 9.1 / 5.8 | 16.0% / 11.8 / 5.1 | 18.1% / 13.4 / 3.9 | 23.9% / 18.3 / 5.8 |
| revolute, axis at the mounts (z -4, infeasible bound) | P3-u3 | 139 | 7.1% / 4.6 / 5.7 | 10.6% / 7.0 / 5.1 | 12.3% / 8.2 / 3.9 | 17.2% / 12.1 / 5.8 |
| revolute, axis at the mounts (z -4, infeasible bound) | P3-u6 | 139 | 3.9% / 2.0 / 5.6 | 6.4% / 3.4 / 5.1 | 7.7% / 4.2 / 3.9 | 11.2% / 6.4 / 5.7 |

### 읽기

> 해석은 [SiT Study 1](../study1/study1.md#interpretations-moved-from-the-experimental-records-2026-12-11)로 옮겼다 (2026-12-11). 이 문서는 raw 데이터와 세부를 남긴다.

### 한계

- 평면 모델, 한 재료(TPU), 한 벽 두께. 접촉 하중(물체가 브리지를 누르는 경우)은 넣지 않았다.
- revolute에 맞춰 최적화한 브리지 모양을 따로 찾지 않았다(두 운동에 같은 세 후보). revolute에 유리한 모양이 있을 수 있다.
- 2R-DD는 간극을 서보 하우징이 차지해 이 브리지 자체를 둘 수 없다. 이 비교는 2R-remote에 해당한다.

### 다음

1. 같은 elastica 모델로 CFL과 2R-remote(핀 크기 제약을 지킨 가장 낮은 축)의 최대 변형률과 기생 토크를 비교.
2. 간극 아래 빈 공간의 면적을 굴곡각마다 비교(2R-DD는 하우징을 뺀 값).
3. 가동 범위를 맞춘 비교: 같은 120°에서 각 구조의 브리지 비용, 같은 브리지 제약에서 각 구조의 최대 굴곡.
