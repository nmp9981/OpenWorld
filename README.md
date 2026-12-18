# 저궤도 위성 궤도 전파·궤도결정 시뮬레이터 검증(V&V)

지구 저궤도 위성의 궤도를 예측하고, 지상국 관측으로 궤도를 추정하는 시뮬레이터를 만들고 검증했다. 이 프로젝트의 결과물은 코드보다 **검증 보고서**다. 요구사항 16개를 정하고, 자동 시험 85개로 판정했다. Unity 장면의 계산부도 시험 10개로 검증 결과와 대조했다. 마지막 모듈(M7)에서는 실제 위성 TLE와 공식 SGP4 검증 자료로 외부 기준과 대조했다.

| 항목 | 내용 |
|---|---|
| 결과 | 요구사항 16개 모두 충족. 자동 시험 95개(검증 85개 + 시각화 10개) 통과, 판정 줄 412개 PASS |
| 근거 | 커밋 `d21618a`의 깨끗한 체크아웃에서 M0~M7 전체를 한 번에 실행(2026-12-18) |
| 최종 보고서 | [final-verification-report.pdf](OpenWorld/docs/final-verification-report.pdf) (6쪽) · [Markdown 판](OpenWorld/docs/final-verification-report.md) |
| 구현 | Unity 6, C#. 물리·수학 함수는 외부 라이브러리 없이 순수 C#(double)으로 작성 |
| 역할 | 수식 유도·검증 설계·기준값 확인: 본인 / 코드 구현: AI 도구(Claude) |

---

## 무엇을 검증했나

| 모듈 | 내용 | 대표 결과 |
|---|---|---|
| M0 기반 | 수학 함수, 시간계(UTC↔TT), 좌표 변환(GCRS↔ITRS) | 수학 함수 1 ulp. 좌표 변환은 IAU 공식 구현 ERFA 검사값과 일치 |
| M1 2체 전파 | RK4·RK45 등 적분기, 궤도요소 변환 | 1일 전파 위치 오차 최대 8.1 mm (요구 1 m) |
| M2 J2 섭동 | 지구 편평도에 의한 궤도면 회전 | 수치 결과가 1차 해석식과 0.2% 안에서 일치 |
| M3 지상 관측 | 방위각·고도각·거리·거리 변화율 | 45자리 기준값과 double 반올림 수준으로 일치 |
| M4 궤도결정 | 배치 최소제곱 | 잡음 0에서 참값 복원 4×10⁻¹⁰ km. 몬테카를로 100회 평균 NEES 6.60 (기대 6) |
| M5 추적 필터 | 확장 칼만 필터(EKF) | 같은 자료의 배치 해와 0.027σ 안에서 일치. 평균 NEES 6.25 |
| M6 모델 오차 | 필터 모델에 항력이 빠졌을 때의 대응 | 오차 검출(NIS), 공정 잡음, 탄도계수 추정 세 방법 비교 |
| M7 TLE/SGP4 | 실제 위성 궤도요소(TLE) 해석과 저궤도 SGP4 전파 | 공식 검증 출력 158행과 위치 7.3×10⁻⁹ km 이내로 일치. ISS에서 수치 전파기와 24시간 차이 4.0 km, 통과 시각 차이 0.37초 이하 |
| VZ 시각화 | Unity 장면 계산부가 위 모듈 결과를 그대로 보여 주는지 | 통과 표·비교 궤적·EKF 시연이 M1~M7 기준과 일치(28/28). 통과 표 최대 고각 결함 1개 발견·수정 |

NEES·NIS는 추정 오차와 필터가 스스로 계산한 불확도가 맞는지 보는 통계량이다. 필터가 일관되면 카이제곱 분포를 따른다.

## 대표 그림

**궤도 예측 정확도 (M1)**: 1일 전파 동안 해석해 대비 위치 오차. 세 궤도 모두 허용오차 1 m보다 100배 이상 작다.

![M1 위치 오차](OpenWorld/docs/results/figures/M1_20261209-043824_fig1_position_error.png)

**지상국 관측 (M3)**: 한 번 통과하는 동안의 고도각·방위각·거리·거리 변화율.

![M3 통과 관측량](OpenWorld/docs/results/figures/M3_20261213-164855_fig1_pass.png)

**모델 오차와 필터 (M6)**: 항력을 모르는 필터(F0)는 실제 오차를 크게 과소평가한다. 탄도계수를 함께 추정하는 필터(F2)는 NEES가 카이제곱 분포를 따른다.

![M6 NEES 비교](OpenWorld/docs/results/figures/M6_20261217-000644_fig2_nees.png)

**실제 위성 TLE (M7)**: ISS TLE에서 출발한 이 프로젝트의 수치 전파기(2체 + J2)와 SGP4의 위치 차이. 24시간 뒤 진행 방향 −3.33 km는 상수 세트 차이 −1.18 km와 SGP4 항력 −2.27 km로 나뉜다.

![M7 SGP4 대 수치 전파기](OpenWorld/docs/results/figures/M7_20261218-030618_fig1_rsw.png)

## 궤도 예측 시각화

검증한 전파기·관측 모델·EKF를 그대로 써서, 궤도요소를 넣으면 24시간 궤도와 지상국 통과를 예측하는 Unity 장면을 만들었다. 장면은 `OpenWorld/Assets/Orbit/Scene/OrbitCalculate.unity`다.

[![시연 영상 (67초)](OpenWorld/docs/images/orbit-viz/orbit-demo-thumb.jpg)](OpenWorld/docs/images/orbit-viz/orbit-demo.mp4)

시연 영상(67초, 1280×720 MP4, 그림을 누르면 열린다)은 실행 파일이 정해진 순서대로 여섯 장면을 재생하며 녹화한 것이다. 장면은 궤도요소 예측, 지상국 통과, EKF 24시간 추적, 배치 궤도결정 초기화(M4), 대기 항력과 필터 모델 F0·F1·F2(M6), 실제 ISS TLE(M7) 순서다. 자막의 숫자는 녹화할 때 계산한 결과에서 읽어 쓴다.

![궤도 예측 시각화 동작](OpenWorld/docs/images/orbit-viz/orbit-viz.gif)

첫 통과(T+00:29~00:35, 최대 고도각 33.5°)부터 120배속으로 24분을 녹화했다. 위성(노란 점)이 지상국(빨간 점) 위를 지나는 동안 초록 시선이 보이고, 왼쪽 아래 EKF 그래프에 갱신이 쌓인다.

| 화면 | 내용 |
|---|---|
| 3D 지구·궤도·위성 | 지구 자전, 현재부터 한 주기의 예측 궤도선, 위성 위치. 지상국에서 위성이 보이면 시선을 초록 선으로 표시 |
| 입력 | 궤도요소 모드: 근지점·원지점 고도, 경사각, 승교점 적경, 근지점 인수, 진근점 이각, J2 사용 여부. TLE 모드: TLE 두 줄. 공통: 예측 기간, 지상국 위치와 최소 고도각, EKF 사전 오차 σ, 배치 궤도결정 초기화 여부. 궤도요소 모드: 대기 항력(탄도계수 B)과 EKF 필터 모델(F0·F1·F2) |
| 통과 예측 표 | AOS(보이기 시작)·TCA(최근접)·LOS(사라짐) 시각과 최대 고도각. 줄을 누르면 그 통과로 이동 |
| EKF 추적 | 통과 중 합성 관측으로 필터를 돌려 실제 위치 오차와 필터의 3σ를 함께 그림. 선택하면 첫 통과의 배치 궤도결정으로 필터를 시작 |

![지상국 통과 중 화면](OpenWorld/docs/images/orbit-viz/pass.png)

세 번째 통과의 최근접 시각(T+17:07:34) 화면이다. 고도각 41.6°, 통과 표에 「← 지금」이 표시된다.

기본 입력(고도 400 km 원궤도, 경사각 51.6°, 지상국 36°N 127°E)에서 24시간 동안 통과 5회를 예측한다. EKF 위치 오차는 사전 1,010 m에서 마지막 갱신 4.5 m(3σ 14.7 m)로 줄고, 159회 갱신 중 오차가 3σ를 넘은 경우는 없다. 이 장면은 시연용이며, 화면 계산부가 검증 결과를 그대로 보여 주는지는 시각화 시험 VZ-01~10으로 판정한다(최종 보고서 9장).

### 실행 파일

Unity 없이 실행되는 Windows 64비트 실행 파일(`OrbitViewer.exe`)을 만들 수 있다. 장면은 OrbitCalculate 하나만 들어간다. 압축 크기는 약 37 MB다.

```powershell
& "C:\Program Files\Unity\Hub\Editor\6000.3.14f1\Editor\Unity.exe" -batchmode -quit -projectPath <저장소>\OpenWorld -executeMethod OrbitViewerBuild.BuildWindows -buildOutput D:\OrbitViewer
```

편집기에서는 메뉴 Orbit → Build Orbit Viewer (Windows)로 만든다. 빌드 스크립트는 `OpenWorld/Assets/Orbit/Scripts/Visualization/Editor/OrbitViewerBuild.cs`다. 실행 중 조작은 오른쪽 버튼 끌기(시점 회전), 휠(확대·축소), F12(화면 저장, 실행 파일 옆 `docs/images/orbit-viz`)다. 화면 배치는 1920×1080에 맞췄다.

시연 영상은 실행 인자 `-demoRecord <폴더>`로 다시 만든다. 프레임 간격을 1/30초로 고정해 저장하므로 컴퓨터 속도와 상관없이 같은 영상이 나온다. 녹화가 끝나면 프로그램이 스스로 닫힌다. 녹화 순서는 `OpenWorld/Assets/Orbit/Scripts/Visualization/OrbitDemoRecorder.cs`에 있다.

```powershell
D:\OrbitViewer\OrbitViewer.exe -popupwindow -screen-fullscreen 0 -screen-width 1920 -screen-height 1080 -demoRecord D:\OrbitDemoFrames
```

```powershell
ffmpeg -framerate 30 -i D:\OrbitDemoFrames\frame_%05d.jpg -vf "scale=1280:720:in_range=full:out_range=tv,format=yuv420p" -c:v libx264 -crf 24 orbit-demo.mp4
```

### TLE 모드 (실제 위성)

입력 패널에서 「TLE (SGP4)」를 고르면 TLE 두 줄로 실제 위성의 궤도와 지상국 통과를 예측한다. M7에서 검증한 TLE 해석기·SGP4·GMST82 변환을 그대로 쓴다. 시각 0은 TLE 기점이고 화면 시각은 UTC다. 같은 기점 상태에서 수치 전파(2체 + J2) 궤도를 분홍 선으로 함께 그리고, SGP4와의 위치 차이를 R(반지름)·S(진행)·W(궤도면 수직)로 보여 준다.

![TLE 모드 ISS 통과](OpenWorld/docs/images/orbit-viz/tle.png)

기본값인 ISS TLE(기점 2026-12-17 09:14:42 UTC)의 네 번째 통과(최대 고각 78.0°) 중 화면이다(그림은 표본 최대값을 쓰던 이전 판이라 77.6°로 표시된다). 24시간 동안 통과 4회를 예측하며, AOS·LOS는 M7 관찰 O-3과 0.1 s 이내, TCA와 최대 고각은 O-3과 같다(VZ-04). 수치 전파와 SGP4의 차이는 24시간 뒤 3.4 km(진행 방향 −3.3 km)로 관찰 O-1과 같다. EKF 시연은 기점과 첫 통과가 9.4시간 떨어져 있어 첫 관측 시각에서 시작한다(기점에서 시작하면 사전 공분산이 수십 km로 커져 거짓 수렴한다). 극운동과 UT1 − UTC는 넣지 않았다.

### 배치 궤도결정 초기화 (M4)

「첫 통과 배치 궤도결정으로 EKF 시작」을 켜면 실제 운용 순서인 「초기 궤도결정 → 추적」으로 동작한다. 첫 통과의 관측만으로 M4에서 검증한 배치 최소제곱을 풀고, 그 해와 공분산으로 EKF를 시작해 둘째 통과부터 추적한다. 첫 통과 관측은 EKF에 다시 넣지 않는다.

![배치 초기화 비교](OpenWorld/docs/images/orbit-viz/batch-init.png)

사전 오차를 20 km, 20 m/s로 키운 비교다(궤도요소 모드 기본 궤도, 24시간 끝 근처). EKF만 쓰면 첫 갱신의 선형화가 깨져 실제 오차 78 m인데 3σ는 17 m로 나온다(거짓 수렴, 159회 중 136회가 3σ 초과). 배치 초기화는 첫 통과 35개 시각(관측 105개)으로 4회 반복해 수렴하고(잔차 J 98.6, 기대값 99), 위치 오차 40 m·3σ 206 m에서 EKF를 시작한다. 이후 124회 갱신에서 3σ를 넘은 경우는 없고 마지막 오차는 4.4 m다. M5 보고서에 적은 「큰 초기 오차에서 EKF 발산」 한계를 배치 초기화로 피할 수 있다는 뜻이다.

### 대기 항력과 필터 모델 (M6)

궤도요소 모드에서 「대기 항력 포함」을 켜면 M6에서 검증한 단일 지수 대기(ρ₀ 3.725e-12 kg/m³ at 400 km, H 58.515 km, 지구와 함께 도는 대기)와 탄도계수 B로 궤도를 전파한다. 분홍 선은 같은 초기 상태의 항력 없는 궤도이고, 항력 궤도와 같은 RK4 10 s로 전파해 차이에는 항력 효과만 남는다. 기본 궤도(400 km, B 0.011 m²/kg)는 24시간 뒤 항력 없는 궤도보다 진행 방향으로 14.0 km 뒤처진다. 상태 패널의 「무항력 − 항력」 줄에서 RSW 차이를 볼 수 있다.

EKF 시연의 참값에도 항력이 들어가고, 필터 모델은 M6의 세 가지 가운데 고른다.

![항력 필터 비교](OpenWorld/docs/images/orbit-viz/drag-filters.png)

| 필터 | 내용 | 24시간 끝 근처(T+23:35) |
|---|---|---|
| F0 항력 모름 | 2체 + J2 6상태, 공정 잡음 없음 | 오차 1347 m, 3σ 17 m, NIS 563. 거짓 수렴 |
| F1 공정 잡음 | F0에 백색 가속도 잡음 q 2e-14 km²/s³ | 오차 33 m, 3σ 125 m. 일관하지만 3σ가 크다 |
| F2 B 추정 | 항력 포함 7상태, B 사전 σ 2% | 오차 10 m, 3σ 20 m. B 추정 0.010956 ± 0.000033 |

세 필터는 같은 관측을 쓴다. 결과는 M6 보고서의 결론(F0는 NIS로 모델 오차가 드러나고, F1은 일관하지만 불확도가 과대하며, F2가 가장 정확하다)과 같은 방향이다. F2에 배치 초기화를 함께 켜면 첫 통과 배치는 B에만 사전 정보를 주고 위치·속도는 무정보로 둔다.

## 검증 방법

모듈마다 같은 세 단계를 거쳤다.

1. **정답지**: 코드를 쓰기 전에 식, 기준값, 허용오차를 문서로 고정한다. 식은 직접 유도하고 손계산으로 확인했다.
2. **받아쓰기**: 기준값을 재현하는 최소한의 코드를 쓴다.
3. **채점**: 자동 시험으로 판정하고, 결과 표(기준값·측정값·허용오차·판정·원인 분석)를 파일로 남긴다.

기준값은 Python `decimal` 45자리로 따로 계산했다. 허용오차는 정답지 단계에서 정했고, 시험을 통과시키려고 늘린 적은 없다. 채점에서 코드 결함 4종을 찾아 고쳤고, 받아쓰기 전에 정답지 결함 4건을 찾아 바로잡았다(보고서 6장).

## 범위와 한계

- 관측은 모두 합성 자료다. 실제 위성 자료는 ISS TLE 1개만 썼고, 실제 위성 위치(GPS 궤도력 등)와는 대조하지 않았다.
- SGP4는 저궤도(주기 225분 미만)만 다룬다. 심우주 TLE는 거절한다.
- 태양·달 인력, 태양 복사압, J3 이상 중력장은 범위 밖이다.
- 1일보다 긴 전파는 검증하지 않았다.
- 외부 기준과 직접 대조한 것은 좌표 변환·GMST(ERFA)와 SGP4(Vallado 외 2006 공식 출력)다. 나머지는 같은 식을 독립 계산한 기준값과 비교했다.

## 문서

| 문서 | 내용 |
|---|---|
| [verification-plan.md](OpenWorld/docs/verification-plan.md) | 검증 계획서, 요구사항 정의 |
| [traceability.md](OpenWorld/docs/traceability.md) | 요구사항 ↔ 시험 추적표 |
| [final-verification-report.pdf](OpenWorld/docs/final-verification-report.pdf) | 최종 검증 보고서 |
| `OpenWorld/docs/m0~m7-answer-key.md` | 모듈별 정답지 |
| `OpenWorld/docs/m0~m7-grading-report.pdf` | 모듈별 채점 보고서 |
| [docs/results](OpenWorld/docs/results) | 실행 결과(Markdown·CSV)와 그림 |
| [docs/reference](OpenWorld/docs/reference) | 기준값 생성기·그림 스크립트(Python) |

## 코드 위치

| 경로 | 내용 |
|---|---|
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Propagation` | 궤도 전파기, 섭동 |
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Observation` | 지상국 관측 모델 |
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Estimation` | 배치 궤도결정, 칼만 필터 |
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Sgp4` | TLE 해석, 저궤도 SGP4, GMST·TEME 변환 |
| `OpenWorld/Assets/Orbit/Scripts/Test/Editor/M0~M7` | 모듈별 자동 시험 |
| `OpenWorld/Assets/Orbit/Scripts/Visualization` | 궤도 예측 시각화 (OrbitCalculate 장면) |

## 시험 실행

Unity 6000.3.14f1이 필요하다. 같은 프로젝트를 연 편집기는 닫고 실행한다.

```powershell
& "C:\Program Files\Unity\Hub\Editor\6000.3.14f1\Editor\Unity.exe" -batchmode -projectPath <저장소>\OpenWorld -runTests -testPlatform EditMode -testFilter "M0FoundationTests;M1TwoBodyTests;M2J2Tests;M3ObservationTests;M4OrbitDeterminationTests;M5KalmanFilterTests;M6DragModelErrorTests;M7Sgp4Tests;VisualizationTests" -testResults $env:TEMP\orbit_all.xml -logFile $env:TEMP\orbit_all.log
```

결과는 `OpenWorld/docs/results`에 쌓인다. 자세한 재현 방법은 최종 보고서 8장에 있다.

## 저장소의 다른 폴더

`Assets` 아래의 `ChaosSystem`, `Liquid`, `ProjectileMotion`, `SolarSystem` 등은 궤도 검증과 별개인 물리 실험이다. 검증 범위에 들어가지 않는다.
