# 저궤도 위성 궤도 전파·궤도결정 시뮬레이터 검증(V&V)

지구 저궤도 위성의 궤도를 예측하고, 지상국 관측으로 궤도를 추정하는 시뮬레이터를 만들고 검증했다. 이 프로젝트의 결과물은 코드보다 **검증 보고서**다. 요구사항 15개를 정하고, 자동 시험 75개로 판정했다.

| 항목 | 내용 |
|---|---|
| 결과 | 요구사항 15개 모두 충족. 자동 시험 75개 통과, 판정 줄 311개 PASS |
| 근거 | 커밋 `c4098cd`의 깨끗한 체크아웃에서 M0~M6 전체를 한 번에 실행(2026-12-17) |
| 최종 보고서 | [final-verification-report.pdf](OpenWorld/docs/final-verification-report.pdf) (5쪽) · [Markdown 판](OpenWorld/docs/final-verification-report.md) |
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

NEES·NIS는 추정 오차와 필터가 스스로 계산한 불확도가 맞는지 보는 통계량이다. 필터가 일관되면 카이제곱 분포를 따른다.

## 대표 그림

**궤도 예측 정확도 (M1)**: 1일 전파 동안 해석해 대비 위치 오차. 세 궤도 모두 허용오차 1 m보다 100배 이상 작다.

![M1 위치 오차](OpenWorld/docs/results/figures/M1_20261209-043824_fig1_position_error.png)

**지상국 관측 (M3)**: 한 번 통과하는 동안의 고도각·방위각·거리·거리 변화율.

![M3 통과 관측량](OpenWorld/docs/results/figures/M3_20261213-164855_fig1_pass.png)

**모델 오차와 필터 (M6)**: 항력을 모르는 필터(F0)는 실제 오차를 크게 과소평가한다. 탄도계수를 함께 추정하는 필터(F2)는 NEES가 카이제곱 분포를 따른다.

![M6 NEES 비교](OpenWorld/docs/results/figures/M6_20261217-000644_fig2_nees.png)

## 검증 방법

모듈마다 같은 세 단계를 거쳤다.

1. **정답지**: 코드를 쓰기 전에 식, 기준값, 허용오차를 문서로 고정한다. 식은 직접 유도하고 손계산으로 확인했다.
2. **받아쓰기**: 기준값을 재현하는 최소한의 코드를 쓴다.
3. **채점**: 자동 시험으로 판정하고, 결과 표(기준값·측정값·허용오차·판정·원인 분석)를 파일로 남긴다.

기준값은 Python `decimal` 45자리로 따로 계산했다. 허용오차는 정답지 단계에서 정했고, 시험을 통과시키려고 늘린 적은 없다. 채점에서 코드 결함 4종을 찾아 고쳤고, 받아쓰기 전에 정답지 결함 3건을 찾아 바로잡았다(보고서 6장).

## 범위와 한계

- 관측은 모두 합성 자료다. 실제 관측 데이터, TLE/SGP4와는 대조하지 않았다.
- 태양·달 인력, 태양 복사압, J3 이상 중력장은 범위 밖이다.
- 1일보다 긴 전파는 검증하지 않았다.
- 외부 기준과 직접 대조한 것은 좌표 변환(ERFA)뿐이다. 나머지는 같은 식을 독립 계산한 기준값과 비교했다.

## 문서

| 문서 | 내용 |
|---|---|
| [verification-plan.md](OpenWorld/docs/verification-plan.md) | 검증 계획서, 요구사항 정의 |
| [traceability.md](OpenWorld/docs/traceability.md) | 요구사항 ↔ 시험 추적표 |
| [final-verification-report.pdf](OpenWorld/docs/final-verification-report.pdf) | 최종 검증 보고서 |
| `OpenWorld/docs/m0~m6-answer-key.md` | 모듈별 정답지 |
| `OpenWorld/docs/m0~m6-grading-report.pdf` | 모듈별 채점 보고서 |
| [docs/results](OpenWorld/docs/results) | 실행 결과(Markdown·CSV)와 그림 |
| [docs/reference](OpenWorld/docs/reference) | 기준값 생성기·그림 스크립트(Python) |

## 코드 위치

| 경로 | 내용 |
|---|---|
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Propagation` | 궤도 전파기, 섭동 |
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Observation` | 지상국 관측 모델 |
| `OpenWorld/Assets/Orbit/Scripts/Runtime/Estimation` | 배치 궤도결정, 칼만 필터 |
| `OpenWorld/Assets/Orbit/Scripts/Test/Editor/M0~M6` | 모듈별 자동 시험 |

## 시험 실행

Unity 6000.3.14f1이 필요하다. 같은 프로젝트를 연 편집기는 닫고 실행한다.

```powershell
& "C:\Program Files\Unity\Hub\Editor\6000.3.14f1\Editor\Unity.exe" -batchmode -projectPath <저장소>\OpenWorld -runTests -testPlatform EditMode -testFilter "M0FoundationTests;M1TwoBodyTests;M2J2Tests;M3ObservationTests;M4OrbitDeterminationTests;M5KalmanFilterTests;M6DragModelErrorTests" -testResults $env:TEMP\orbit_all.xml -logFile $env:TEMP\orbit_all.log
```

결과는 `OpenWorld/docs/results`에 쌓인다. 자세한 재현 방법은 최종 보고서 8장에 있다.

## 저장소의 다른 폴더

`Assets` 아래의 `ChaosSystem`, `Liquid`, `ProjectileMotion`, `SolarSystem` 등은 궤도 검증과 별개인 물리 실험이다. 검증 범위에 들어가지 않는다.
