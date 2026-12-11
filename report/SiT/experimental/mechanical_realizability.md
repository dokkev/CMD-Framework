# Track D — 기구적 구현 가능성 (2026-12-10)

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

- **브리지 운동만 보면 CFL이 더 쉽지 않다.** 축이 링크 선(2R-DD와 같은 높이)에 있는 revolute와 CFL은 misfit이 비슷하고
  (q 90°에서 15.5 대 15.9 mm), 축이 pad 쪽으로 내려올수록 revolute가 확실히 쉬워진다. 축이 pad 면에 있으면
  q 120°에서도 misfit 7.1 mm, chord ratio 0.60이다. pad 면에 축이 있는 관절이 브리지에는 가장 쉬운 운동이다.
- **CFL의 이점은 가동 범위다.** 같은 단단한 pad로 CFL은 156°까지 겹치지 않고, 링크 선 축 revolute는 108°에서
  겹친다. 이것은 Keep in Touch의 간극·극 배치 결과와 같은 이야기라 SiT의 새 기여가 아니다.
- **revolute의 축을 pad 쪽으로 내리는 데에는 실제 제약이 있다.** 핀 반지름(프로토타입 4 mm)과 벽 두께만큼 축은 pad
  받침면보다 등 쪽에 있어야 하고, 2R-DD는 서보 축이 곧 관절 축이라 서보 크기 때문에 더 높다. z = −4, −8 행은 그
  제약을 무시한 상한이다. 2R-remote는 서보가 없으므로 축을 핀 크기가 허락하는 데까지 내릴 수 있다.
- 즉 지금 자료로는 **"CFL이 연속 브리지를 기구적으로 더 쉽게 만든다"는 가설을 지지하지 않는다.** 브리지에 쉬운 운동은
  축이 접촉면에 가까울 때 나오고, 그것은 CFL만의 성질이 아니다.

### 다른 설명과 빠진 것

- misfit은 "고르게 휘는 얇은 띠"라는 한 가지 브리지 모델에 대한 값이다. 안쪽으로 접히는 브리지, 받침이 있는 브리지는
  다른 요구를 받는다. 기존 elastica 해석(`design/scripts/stay_in_touch/bridge_elastica.py`)을 같은 revolute 운동에
  돌려야 공정한 비교가 된다.
- 간극 아래의 공간(브리지가 접혀 들어갈 자리)을 비교하지 않았다. 2R-DD는 그 자리를 서보 하우징이 차지하고, 2R-remote와
  CFL은 비어 있다. "공간"의 비교가 이 절의 "운동" 비교와 따로 필요하다.
- 기생 토크, 접촉 강성, 노출된 rigid 면적은 계산하지 않았다.

### 다음

1. 같은 elastica 모델로 CFL과 2R-remote(핀 크기 제약을 지킨 가장 낮은 축)의 최대 변형률과 기생 토크를 비교.
2. 간극 아래 빈 공간의 면적을 굴곡각마다 비교(2R-DD는 하우징을 뺀 값).
3. 가동 범위를 맞춘 비교: 같은 120°에서 각 구조의 브리지 비용, 같은 브리지 제약에서 각 구조의 최대 굴곡.
