using System;
using System.Diagnostics;
using System.Globalization;
using NUnit.Framework;

/// <summary>
/// M6 항력 모델 오차와 필터의 대응 검증. 기준값·허용오차는 docs/m6-answer-key.md 5장을 따른다.
/// 참값 궤도에만 항력을 넣고 같은 관측으로 세 필터를 돌린다.
///  F0: 항력 없음, Q = 0 (모델 오차를 NIS 로 검출해야 한다)
///  F1: 항력 없음, 백색 가속도 잡음 q (SNC)
///  F2: 항력 포함 7상태 (B 추정), Q = 0
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M6_<시각>.md, .csv, _series.csv
/// System.Math 는 기준값 쪽 계산(각도 환산, 비교용 제곱근·로그)에만 쓴다 (Q-02).
/// 통계 시험의 시드는 정답지 1.5절에 고정돼 있다. 실패해도 시드를 바꾸지 않는다.
/// </summary>
[TestFixture]
public class M6DragModelErrorTests
{
    // ── 판정 기준 (정답지 5장) ──
    const double TolDragRel = 1e-13;            // M6-01 ① a_d 상대
    const double TolDragPartial = 1e-12;        // M6-01 ① 편미분 max|차|/max|성분|
    const double TolDiffOrder = 0.15;           // M6-01 ② log₂ 오차 비 = 2 ± 0.15
    const double DiffStepR1 = 1.0, DiffStepR2 = 0.5;        // km
    const double DiffStepV1 = 1e-3, DiffStepV2 = 5e-4;      // km/s
    const double TolFinalPosKm = 1e-7;          // M6-02, 04 ①, 06 ②
    const double TolFinalVelKmS = 1e-10;
    const double TolNoDragNisRel = 1e-6;        // M6-03 ①
    const double TolCovarianceNorm = 1e-8;      // M6-04 ①, 06 ②
    const double TolQdRel = 1e-15;              // M6-04 ②
    const double TolFirstSigma = 1e-6;          // M6-06 ①
    const double TolFirstCovNorm = 1e-10;       // M6-06 ①
    const double TolBSigma = 1e-5;              // M6-06 ②
    const double TolBatchSigma = 1e-5;          // M6-07 ①
    const double TolFilterVsBatch = 0.5;        // M6-07 ②
    const double TolFilterVsBatchCov = 1e-2;    // M6-07 ②
    const double SigmaBound = 3.0;              // M6-05 ③, 08 ③
    const double Nees6Single9973 = 20.062;      // 자유도 6 카이제곱 99.73% 분위수
    const double Nees7Single9973 = 21.846;      // 자유도 7 (관찰 O-1)

    const double Deg = Math.PI / 180.0;

    // ── 조건 (정답지 1장) ──
    const double Step = 10.0;
    const int StepCount = 8640;
    const double MaskDeg = 10.0;
    const double SigmaRange = 0.010;            // km
    const double SigmaAngleDeg = 0.01;
    const ulong SeedBase = 20261217UL;          // 시드 = SeedBase + k (정답지 1.5절)
    static readonly double[] Offset = { 1.0, -1.0, 1.0, 1.0, -1.0, 1.0, 1.0 };   // 결정적 시험 사전 오차 방향 (1.4절)

    VerificationReport report;
    RangeAzElModel model;
    ExponentialDrag drag;
    double sigmaAngle;

    int[] epochSteps;
    double[] truthMeasurements;
    double[] truthInitial = new double[7];
    double[] truthFinal = new double[7];         // 위치·속도·B (B 는 상수)

    DragCase noiseFree;
    DragCase noisy0;
    MonteCarloSet monteCarlo;

    /// <summary>한 관측 자료(사전 정보 + 관측값)에 대한 세 필터와 7상태 배치 결과</summary>
    sealed class DragCase
    {
        public string Label;
        public double[] Measurements;
        public double[] PriorState = new double[7];      // 위치·속도·B. F0·F1 은 앞 6개만 쓴다
        public double[] PriorSigma = new double[7];
        public KalmanFilterResult F0;
        public KalmanFilterResult F1;
        public KalmanFilterResult F2;
        public BatchResult Batch;
        public double[] BatchAtEnd = new double[7];
        public double[,] BatchCovAtEnd = new double[7, 7];
    }

    /// <summary>필터 하나의 몬테카를로 요약</summary>
    sealed class MonteCarloSummary
    {
        public int Runs;
        public int Valid;
        public double NeesMean;
        public double NisMean;
        public int Diverged;
        public int OutsideNees;
        public double Seconds;
        public double[] SigmaSum = new double[3];       // t_f 위치 σ 의 합 (평균용)
        public double PositionErrorSquareSum;           // t_f 위치 오차 |e|² 의 합 (RMS 용)
        public double NeesSum;
        public double NisSum;
        public int NisCount;
    }

    sealed class MonteCarloSet
    {
        public MonteCarloSummary F0 = new MonteCarloSummary();
        public MonteCarloSummary F1 = new MonteCarloSummary();
        public MonteCarloSummary F2 = new MonteCarloSummary();
    }

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M6", "항력 모델 오차와 필터의 대응");
        report.AddRunInfo("상수 세트", "μ = 398600.4418 km³/s², Rₑ = 6378.1363 km, J2 = 1.08262668e-3. 지상국 WGS84. ωₑ = 7.292115146706979e-5 rad/s");
        report.AddRunInfo("참값 항력", "단일 지수 대기 ρ₀ = 3.725e-12 kg/m³ (h₀ = 400 km), H = 58.515 km, 구면 고도, 자전 대기, B = 0.011 m²/kg 상수 (Q-60)");
        report.AddRunInfo("필터", "F0: 2체 + J2, Q = 0. F1: 2체 + J2, SNC q = 2e-14 km²/s³ (Q-62). F2: 2체 + J2 + 항력 7상태, B 사전 σ 2% (Q-61). 모두 M5 EKF (조셉, 대칭화)");
        report.AddRunInfo("사전 정보", "P₀ = diag((30 m)², (3 cm/s)², (0.02 B)²). 결정적 시험 x̄₀ = 참값 + σ ⊙ (1, −1, 1, 1, −1, 1, 1), 통계 시험 x̄₀ = 참값 + σ ⊙ g");
        report.AddRunInfo("난수", "GaussianRandom(Box–Muller) ← RandomD(PCG32) 시드 20261217 + k. 사전 오차 7개 → 관측 시각 순서로 ρ, Az, El. 세 필터가 같은 자료 (Q-64)");
        report.AddRunInfo("비교 대상", "7상태 사전정보 포함 배치 (BatchOrbitDetermination + DragVariationalPropagator)");
        report.AddRunInfo("기준값", "docs/m6-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M6/M6ReferenceData.cs (자동 생성)");

        GroundStation station = new GroundStation(new Geodetic(36.0 * Deg, 127.0 * Deg, 0.0));
        model = new RangeAzElModel(station, EarthConstants.RotationRate);
        sigmaAngle = SigmaAngleDeg * Deg;
        drag = new ExponentialDrag(M6ReferenceData.Rho0, M6ReferenceData.H0, M6ReferenceData.ScaleHeight,
                                   EarthConstants.Radius, EarthConstants.RotationRate);
        BuildTruth();
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        UnityEngine.Debug.Log("M6 결과 파일: " + path);
    }

    /// <summary>항력 있는 참값 궤적을 한 번 적분해 관측 시각(고각 > 10°), 잡음 없는 관측값, t_f 상태를 만든다</summary>
    void BuildTruth()
    {
        for (int i = 0; i < 6; i++) truthInitial[i] = M4ReferenceData.TrueState[i];
        truthInitial[6] = M6ReferenceData.BTrue;

        DragVariationalPropagator propagator = NewDragPropagator();
        int[] stepsBuffer = new int[StepCount + 1];
        double[] valuesBuffer = new double[3 * (StepCount + 1)];
        double[] y = new double[3];
        int count = 0;

        double[] s = AugmentedState.Create(truthInitial, 7);
        for (int k = 0; k <= StepCount; k++)
        {
            Observation o = model.Predict(k * Step, new Vector3D(s[0], s[1], s[2]), y);
            if (o.Elevation / Deg > MaskDeg)
            {
                stepsBuffer[count] = k;
                valuesBuffer[3 * count] = y[0];
                valuesBuffer[3 * count + 1] = y[1];
                valuesBuffer[3 * count + 2] = y[2];
                count++;
            }
            if (k < StepCount) propagator.Step(s, Step);
        }

        epochSteps = new int[count];
        truthMeasurements = new double[3 * count];
        Array.Copy(stepsBuffer, epochSteps, count);
        Array.Copy(valuesBuffer, truthMeasurements, 3 * count);
        for (int i = 0; i < 7; i++) truthFinal[i] = s[i];
    }

    // ───────────────────────── M6-01 ─────────────────────────
    [Test]
    public void M6_01_DragAccelerationAndPartials()
    {
        int start = report.Rows.Count;
        double[] a = new double[3];
        double[,] dr = new double[3, 3];
        double[,] dv = new double[3, 3];
        double[] db = new double[3];
        drag.Evaluate(truthInitial, M6ReferenceData.BTrue, a, dr, dv, db);

        double worst = 0.0;
        for (int i = 0; i < 3; i++) worst = Math.Max(worst, Math.Abs(a[i] - M6ReferenceData.DragAccelAtStart[i]) / Math.Abs(M6ReferenceData.DragAccelAtStart[i]));
        report.Add("M6-01", "① 초기 상태의 항력 가속도 a_d (식 (2.3))", "기준", "표 1 (45자리)",
                   "(" + Sci(a[0]) + ", " + Sci(a[1]) + ", " + Sci(a[2]) + ") km/s² / 성분 최대 상대 차이 " + Sci(worst),
                   "상대 " + Sci(TolDragRel), worst <= TolDragRel);

        double drGap = MatrixRelativeGap(dr, M6ReferenceData.DragDrAtStart);
        double dvGap = MatrixRelativeGap(dv, M6ReferenceData.DragDvAtStart);
        report.Add("M6-01", "① ∂a_d/∂r (식 (2.4))", "기준", "표 1 (45자리)", "max|차|/max|성분| " + Sci(drGap), Sci(TolDragPartial), drGap <= TolDragPartial);
        report.Add("M6-01", "① ∂a_d/∂v (식 (2.4))", "기준", "표 1 (45자리)", "max|차|/max|성분| " + Sci(dvGap), Sci(TolDragPartial), dvGap <= TolDragPartial);

        double bGap = 0.0;
        for (int i = 0; i < 3; i++) bGap = Math.Max(bGap, Math.Abs(db[i] - a[i] / M6ReferenceData.BTrue) / Math.Abs(db[i]));
        report.AddObservation("M6-01 ∂a/∂B = (" + Num(db[0], 12) + ", " + Num(db[1], 12) + ", " + Num(db[2], 12) + ") (정답지 표 1: 2.9306616825e-08, −5.07605493389e-08, −8.25136041078e-08). "
            + "|a_d| = " + Num(Math.Sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), 12) + " km/s² (H-01 1.11334e-9).");

        // ② 중심차분 차수
        double er1 = DragDifferenceError(dr, 0, DiffStepR1);
        double er2 = DragDifferenceError(dr, 0, DiffStepR2);
        double orderR = Math.Log(er1 / er2, 2.0);
        report.Add("M6-01", "② ∂a_d/∂r vs 위치 중심차분 차수 (h = 1, 0.5 km)", "성질", "이론 2",
                   "log₂ 오차 비 " + Fix(orderR, 4) + " / 상대 오차 " + Sci(er1) + ", " + Sci(er2), "±" + Fix(TolDiffOrder, 2), Math.Abs(orderR - 2.0) <= TolDiffOrder);
        double ev1 = DragDifferenceError(dv, 3, DiffStepV1);
        double ev2 = DragDifferenceError(dv, 3, DiffStepV2);
        double orderV = Math.Log(ev1 / ev2, 2.0);
        report.Add("M6-01", "② ∂a_d/∂v vs 속도 중심차분 차수 (h = 1, 0.5 m/s)", "성질", "이론 2",
                   "log₂ 오차 비 " + Fix(orderV, 4) + " / 상대 오차 " + Sci(ev1) + ", " + Sci(ev2), "±" + Fix(TolDiffOrder, 2), Math.Abs(orderV - 2.0) <= TolDiffOrder);
        AssertRowsPass(start);
    }

    /// <summary>offset(0: 위치, 3: 속도) 성분을 축마다 ±h 옮긴 중심차분과 해석 행렬의 max|차|/max|성분|</summary>
    double DragDifferenceError(double[,] analytic, int offset, double h)
    {
        double[] plus = new double[3];
        double[] minus = new double[3];
        double[] shifted = new double[6];
        double diff = 0.0, scale = 0.0;
        for (int j = 0; j < 3; j++)
        {
            for (int i = 0; i < 6; i++) shifted[i] = truthInitial[i];
            shifted[offset + j] += h;
            drag.Evaluate(shifted, M6ReferenceData.BTrue, plus, null, null, null);
            shifted[offset + j] -= 2.0 * h;
            drag.Evaluate(shifted, M6ReferenceData.BTrue, minus, null, null, null);
            for (int i = 0; i < 3; i++)
            {
                double numeric = (plus[i] - minus[i]) / (2.0 * h);
                diff = Math.Max(diff, Math.Abs(numeric - analytic[i, j]));
                scale = Math.Max(scale, Math.Abs(analytic[i, j]));
            }
        }
        return diff / scale;
    }

    static double MatrixRelativeGap(double[,] got, double[] want)
    {
        double diff = 0.0, scale = 0.0;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                diff = Math.Max(diff, Math.Abs(got[i, j] - want[3 * i + j]));
                scale = Math.Max(scale, Math.Abs(want[3 * i + j]));
            }
        return diff / scale;
    }

    // ───────────────────────── M6-02 ─────────────────────────
    [Test]
    public void M6_02_TruthWithDrag()
    {
        int start = report.Rows.Count;
        double posErr = Norm3(truthFinal, M6ReferenceData.TrueFinalState, 0);
        double velErr = Norm3(truthFinal, M6ReferenceData.TrueFinalState, 3);
        report.Add("M6-02", "항력 있는 참값 t = 86400 s 위치 (DragVariationalPropagator)", "기준", "표 2", Sci(posErr) + " km",
                   Sci(TolFinalPosKm) + " km", posErr <= TolFinalPosKm);
        report.Add("M6-02", "항력 있는 참값 t = 86400 s 속도", "기준", "표 2", Sci(velErr) + " km/s",
                   Sci(TolFinalVelKmS) + " km/s", velErr <= TolFinalVelKmS);
        report.Add("M6-02", "관측 시각 수 (고각 > 10°)", "기준", "표 2", epochSteps.Length + "개, 첫 스텝 " + epochSteps[0],
                   M6ReferenceData.UpdateCount + "개, 첫 스텝 " + M6ReferenceData.FirstUpdateStep,
                   epochSteps.Length == M6ReferenceData.UpdateCount && epochSteps[0] == M6ReferenceData.FirstUpdateStep);

        // 판정 밖: 항력 없는 참값과의 차이 (H-03)
        VariationalPropagator plain = NewPropagator();
        double[] s = VariationalPropagator.InitialAugmentedState(M4ReferenceData.TrueState);
        for (int k = 0; k < StepCount; k++) plain.Step(s, Step);
        double[] d = { truthFinal[0] - s[0], truthFinal[1] - s[1], truthFinal[2] - s[2] };
        double speed = Math.Sqrt(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);
        double along = (d[0] * s[3] + d[1] * s[4] + d[2] * s[5]) / speed;
        double radial = Math.Sqrt(truthFinal[0] * truthFinal[0] + truthFinal[1] * truthFinal[1] + truthFinal[2] * truthFinal[2])
                      - Math.Sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
        report.AddObservation("M6-02 항력 없는 참값과의 t_f 차이: 진행 방향 " + Num(along, 8) + " km (정답지 " + Num(M6ReferenceData.AlongTrackShift, 8)
            + ", H-03 손계산 약 14.0), 반지름 " + Num(radial, 8) + " km (정답지 −0.18182835, H-02 손계산 −0.184).");
        AssertRowsPass(start);
    }

    // ───────────────────────── M6-03 ─────────────────────────
    [Test]
    public void M6_03_NoDragFilterDetectsModelError()
    {
        int start = report.Rows.Count;
        KalmanFilterResult r = NoiseFree().F0;
        double rel = Math.Abs(r.NisSum - M6ReferenceData.NoDragNisSum) / M6ReferenceData.NoDragNisSum;
        report.Add("M6-03", "① 잡음 0 F0 의 NIS 합 (갱신 " + r.UpdateCount + "회)", "기준", "표 3 (45자리) " + Num(M6ReferenceData.NoDragNisSum, 9),
                   Num(r.NisSum, 9) + " / 상대 차이 " + Sci(rel), "상대 " + Sci(TolNoDragNisRel), !r.Diverged && rel <= TolNoDragNisRel);
        report.Add("M6-03", "① 잡음 0 F0 의 NIS 합이 χ²(396) 상한을 넘음 (모델 오차 검출)", "성질", "실패해야 통과",
                   Num(r.NisSum, 9), "> " + Fix(M6ReferenceData.NisSumUpper, 3), r.NisSum > M6ReferenceData.NisSumUpper);

        MonteCarloSummary s = MonteCarlo().F0;
        report.Add("M6-03", "② F0 몬테카를로 평균 NIS (N = " + s.Runs + ")", "통계", "구간 위로 벗어나야 통과", Fix(s.NisMean, 4),
                   "> " + Fix(M6ReferenceData.NisMeanUpper, 6), s.NisMean > M6ReferenceData.NisMeanUpper);

        string ratios = "";
        for (int i = 0; i < 6; i++) ratios += (i > 0 ? ", " : "") + StateName(i) + " " + Fix((r.State[i] - truthFinal[i]) / Math.Sqrt(r.Covariance[i, i]), 2);
        report.AddObservation("M6-03 잡음 0 F0 의 (x̂ − 참값)/√Pᵢᵢ at t_f: " + ratios + " (정답지 표 3: −288.81, 189.21, 276.54, −324.67, −325.63, −312.28). 최대 NIS "
            + Num(MaxOf(r.Nis), 6) + " (정답지 7296.37). F0 몬테카를로 평균 NEES " + Num(s.NeesMean, 4) + " (탐색 3.06e7).");
        for (int e = 0; e < epochSteps.Length; e++) report.AddSeriesPoint("M6 nis", "F0 잡음0", epochSteps[e] * Step, r.Nis[e]);
        AssertRowsPass(start);
    }

    // ───────────────────────── M6-04 ─────────────────────────
    [Test]
    public void M6_04_ProcessNoiseFilterReference()
    {
        int start = report.Rows.Count;
        KalmanFilterResult r = NoiseFree().F1;
        double posErr = Norm3(r.State, M6ReferenceData.SncFinalState, 0);
        double velErr = Norm3(r.State, M6ReferenceData.SncFinalState, 3);
        report.Add("M6-04", "① 잡음 0 F1 t = 86400 s 위치", "기준", "표 3", Sci(posErr) + " km", Sci(TolFinalPosKm) + " km", !r.Diverged && posErr <= TolFinalPosKm);
        report.Add("M6-04", "① 잡음 0 F1 t = 86400 s 속도", "기준", "표 3", Sci(velErr) + " km/s", Sci(TolFinalVelKmS) + " km/s", !r.Diverged && velErr <= TolFinalVelKmS);
        double cov = CovarianceGap(r.Covariance, M6ReferenceData.SncFinalCov, 6);
        report.Add("M6-04", "① 잡음 0 F1 t = 86400 s P (36성분)", "기준", "표 3", "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(cov), Sci(TolCovarianceNorm), cov <= TolCovarianceNorm);

        // ② Q_d 성분 (H-04). 기준값은 q Δt³/3, q Δt²/2, q Δt 를 십진으로 계산해 double 로 반올림한 값
        double[,] qd = new double[6, 6];
        OrbitKalmanFilter.WhiteAccelerationNoise(M6ReferenceData.ProcessNoise, Step, qd);
        double[] want = { 6.6666666666666667e-12, 1e-12, 2e-13 };
        double worst = 0.0;
        int nonZero = 0;
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++)
            {
                int ai = i % 3, aj = j % 3;
                if (ai != aj)
                {
                    if (qd[i, j] != 0.0) nonZero++;
                    continue;
                }
                double target = i < 3 && j < 3 ? want[0] : (i >= 3 && j >= 3 ? want[2] : want[1]);
                worst = Math.Max(worst, Math.Abs(qd[i, j] - target) / target);
            }
        }
        report.Add("M6-04", "② Q_d 성분 (q = 2e-14, Δt = 10 s)", "기준", "H-04: 6.6667e-12, 1e-12, 2e-13",
                   "(" + Num(qd[0, 0], 17) + ", " + Num(qd[0, 3], 17) + ", " + Num(qd[3, 3], 17) + ") / 최대 상대 차이 " + Sci(worst) + " / 축끼리 0 아닌 성분 " + nonZero + "개",
                   "상대 " + Sci(TolQdRel) + ", 축끼리 0", worst <= TolQdRel && nonZero == 0);

        string ratios = "";
        for (int i = 0; i < 6; i++) ratios += (i > 0 ? ", " : "") + StateName(i) + " " + Fix((r.State[i] - truthFinal[i]) / Math.Sqrt(r.Covariance[i, i]), 5);
        report.AddObservation("M6-04 잡음 0 F1 의 (x̂ − 참값)/√Pᵢᵢ at t_f: " + ratios + " (정답지 표 3: −0.80101, 0.75340, 0.78050, −0.82656, −0.83352, −0.83484). NIS 합 "
            + Num(r.NisSum, 8) + " (정답지 " + Num(M6ReferenceData.SncNisSum, 8) + ").");
        AssertRowsPass(start);
    }

    // ───────────────────────── M6-05 ─────────────────────────
    [Test]
    public void M6_05_ProcessNoiseFilterStatistics()
    {
        int start = report.Rows.Count;
        MonteCarloSummary s = MonteCarlo().F1;
        report.Add("M6-05", "① F1 몬테카를로 평균 NIS (" + s.Runs + "회 × " + epochSteps.Length + "갱신)", "통계", "χ²(39600)/13200 99.73% 구간 (기대 3)",
                   Fix(s.NisMean, 6) + (s.Diverged > 0 ? " / 발산 " + s.Diverged + "회" : ""),
                   "[" + Fix(M6ReferenceData.NisMeanLower, 6) + ", " + Fix(M6ReferenceData.NisMeanUpper, 6) + "]",
                   s.Diverged == 0 && s.NisMean >= M6ReferenceData.NisMeanLower && s.NisMean <= M6ReferenceData.NisMeanUpper);
        report.Add("M6-05", "② F1 몬테카를로 t_f 평균 NEES (자유도 6)", "통계", "상한만 (과신하지 않음, Q-62)",
                   Fix(s.NeesMean, 4), "≤ " + Fix(M6ReferenceData.Nees6MeanUpper, 4), s.Diverged == 0 && s.NeesMean <= M6ReferenceData.Nees6MeanUpper);

        KalmanFilterResult r = Noisy0().F1;
        for (int i = 0; i < 6; i++)
        {
            double err = r.State[i] - truthFinal[i];
            double sigma = Math.Sqrt(r.Covariance[i, i]);
            report.Add("M6-05", "③ F1 잡음 실행 k = 0: t_f " + StateName(i) + " 추정 오차", "통계", "0 ± 3√Pᵢᵢ",
                       Sci(err) + " " + Unit(i) + " (" + Fix(err / sigma, 3) + "σ, √Pᵢᵢ = " + Sci(sigma) + ")",
                       "|오차| ≤ 3√Pᵢᵢ", !r.Diverged && Math.Abs(err) <= SigmaBound * sigma);
        }
        report.AddObservation("M6-05 F1 몬테카를로: NEES > " + Fix(Nees6Single9973, 3) + " 인 실행 " + s.OutsideNees + "회, 계산 시간 " + Fix(s.Seconds, 1) + " s. "
            + "k = 0 NIS 합 " + Num(r.NisSum, 6) + ", NEES " + Fix(Nees(r), 3) + ".");
        for (int e = 0; e < epochSteps.Length; e++) report.AddSeriesPoint("M6 nis", "F1 k0", epochSteps[e] * Step, r.Nis[e]);
        AssertRowsPass(start);
    }

    // ───────────────────────── M6-06 ─────────────────────────
    [Test]
    public void M6_06_DragFilterReference()
    {
        int start = report.Rows.Count;
        KalmanFilterResult r = NoiseFree().F2;

        // ① 첫 갱신
        double xWorst = 0.0;
        int xIndex = 0;
        for (int i = 0; i < 7; i++)
        {
            double d = Math.Abs(r.FirstPosteriorState[i] - M6ReferenceData.Ekf7FirstPosteriorState[i]) / Math.Sqrt(M6ReferenceData.Ekf7FirstPosteriorCov[8 * i]);
            if (d > xWorst) { xWorst = d; xIndex = i; }
        }
        report.Add("M6-06", "① 잡음 0 F2 첫 갱신 x̂⁺ (스텝 " + r.FirstUpdateStep + ", 정답지 " + M6ReferenceData.FirstUpdateStep + ")", "기준", "표 3 (45자리)",
                   "max|차|/√P⁺ᵢᵢ " + Sci(xWorst) + " (" + StateName(xIndex) + ")", Sci(TolFirstSigma),
                   r.FirstUpdateStep == M6ReferenceData.FirstUpdateStep && xWorst <= TolFirstSigma);
        double pFirst = CovarianceGap(r.FirstPosteriorCovariance, M6ReferenceData.Ekf7FirstPosteriorCov, 7);
        report.Add("M6-06", "① 잡음 0 F2 첫 갱신 P⁺ (49성분)", "기준", "표 3 (45자리)", "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(pFirst), Sci(TolFirstCovNorm), pFirst <= TolFirstCovNorm);

        // ② t_f
        double posErr = Norm3(r.State, M6ReferenceData.Ekf7FinalState, 0);
        double velErr = Norm3(r.State, M6ReferenceData.Ekf7FinalState, 3);
        double bErr = Math.Abs(r.State[6] - M6ReferenceData.Ekf7FinalState[6]) / Math.Sqrt(M6ReferenceData.Ekf7FinalCov[48]);
        report.Add("M6-06", "② 잡음 0 F2 t = 86400 s 위치 (갱신 " + r.UpdateCount + "회)", "기준", "표 3", Sci(posErr) + " km", Sci(TolFinalPosKm) + " km", !r.Diverged && posErr <= TolFinalPosKm);
        report.Add("M6-06", "② 잡음 0 F2 t = 86400 s 속도", "기준", "표 3", Sci(velErr) + " km/s", Sci(TolFinalVelKmS) + " km/s", !r.Diverged && velErr <= TolFinalVelKmS);
        report.Add("M6-06", "② 잡음 0 F2 t = 86400 s B", "기준", "표 3 " + Num(M6ReferenceData.Ekf7FinalState[6], 12),
                   Num(r.State[6], 12) + " / |차|/√P_BB " + Sci(bErr), Sci(TolBSigma) + " σ", !r.Diverged && bErr <= TolBSigma);
        double cov = CovarianceGap(r.Covariance, M6ReferenceData.Ekf7FinalCov, 7);
        report.Add("M6-06", "② 잡음 0 F2 t = 86400 s P (49성분)", "기준", "표 3", "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(cov), Sci(TolCovarianceNorm), cov <= TolCovarianceNorm);

        string ratios = "";
        for (int i = 0; i < 7; i++) ratios += (i > 0 ? ", " : "") + StateName(i) + " " + Fix((r.State[i] - truthFinal[i]) / Math.Sqrt(r.Covariance[i, i]), 5);
        report.AddObservation("M6-06 잡음 0 F2 의 (x̂ − 참값)/√Pᵢᵢ at t_f: " + ratios + " (정답지 표 3: 0.17538, −0.14987, −0.20748, 0.17414, 0.19839, 0.19746, 0.17434). NIS 합 "
            + Num(r.NisSum, 8) + " (정답지 " + Num(M6ReferenceData.Ekf7NisSum, 8) + "). 첫 갱신 NIS " + Num(r.FirstNis, 10) + " (정답지 0.1005749273).");
        AssertRowsPass(start);
    }

    // ───────────────────────── M6-07 ─────────────────────────
    [Test]
    public void M6_07_DragFilterVsBatch()
    {
        int start = report.Rows.Count;
        DragCase c = NoiseFree();
        double worst = 0.0;
        int index = 0;
        for (int i = 0; i < 7; i++)
        {
            double d = Math.Abs(c.Batch.Estimate[i] - M6ReferenceData.Batch7Converged[i]) / Math.Sqrt(M6ReferenceData.Batch7ConvergedCov[8 * i]);
            if (d > worst) { worst = d; index = i; }
        }
        report.Add("M6-07", "① 7상태 배치 수렴해 x̂₀ (잡음 0, " + c.Batch.Iterations + "회 반복, 정답지 " + M6ReferenceData.Batch7Iterations + "회)", "기준",
                   "표 4 (45자리)", "max|차|/√Pᵢᵢ " + Sci(worst) + " (" + StateName(index) + ")", Sci(TolBatchSigma), c.Batch.Converged && worst <= TolBatchSigma);

        AddFilterVsBatchRows(c);
        AddFilterVsBatchRows(Noisy0());
        report.AddObservation("O-4 잡음 0 실행: F2 NIS 합 " + Num(c.F2.NisSum, 6) + ", 7상태 배치 마지막 J " + Num(c.Batch.Cost, 6) + " (정답지 6.92406, 6.93153).");
        AssertRowsPass(start);
    }

    void AddFilterVsBatchRows(DragCase c)
    {
        double worst = 0.0;
        string detail = "";
        for (int i = 0; i < 7; i++)
        {
            double d = (c.F2.State[i] - c.BatchAtEnd[i]) / Math.Sqrt(c.F2.Covariance[i, i]);
            worst = Math.Max(worst, Math.Abs(d));
            detail += (i > 0 ? ", " : "") + Fix(d, 4);
        }
        report.Add("M6-07", "② " + c.Label + ": (F2 − 배치 수렴해의 t_f 전파)/√P_F2", "성질", "0 (M5 식 (2.13))",
                   "(" + detail + "), 최대 " + Fix(worst, 4) + (c.Batch.Converged ? "" : " / 배치 미수렴"),
                   "7성분 모두 ≤ " + Fix(TolFilterVsBatch, 1), !c.F2.Diverged && c.Batch.Converged && worst <= TolFilterVsBatch);
        double cov = CovarianceGap(c.F2.Covariance, Flatten(c.BatchCovAtEnd), 7);
        report.Add("M6-07", "② " + c.Label + ": P_F2(t_f) vs Φ P_배치 Φᵀ", "성질", "0", "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(cov), Sci(TolFilterVsBatchCov), cov <= TolFilterVsBatchCov);
    }

    // ───────────────────────── M6-08 ─────────────────────────
    [Test]
    public void M6_08_DragFilterStatistics()
    {
        int start = report.Rows.Count;
        MonteCarloSummary s = MonteCarlo().F2;
        report.Add("M6-08", "① F2 몬테카를로 t_f 평균 NEES (N = " + s.Runs + ", 자유도 7)", "통계", "χ²(700)/100 99.73% 구간 (기대 7)",
                   Fix(s.NeesMean, 4) + (s.Diverged > 0 ? " / 발산 " + s.Diverged + "회" : ""),
                   "[" + Fix(M6ReferenceData.Nees7MeanLower, 4) + ", " + Fix(M6ReferenceData.Nees7MeanUpper, 4) + "]",
                   s.Diverged == 0 && s.NeesMean >= M6ReferenceData.Nees7MeanLower && s.NeesMean <= M6ReferenceData.Nees7MeanUpper);
        report.Add("M6-08", "② F2 몬테카를로 평균 NIS", "통계", "χ²(39600)/13200 99.73% 구간 (기대 3)", Fix(s.NisMean, 6),
                   "[" + Fix(M6ReferenceData.NisMeanLower, 6) + ", " + Fix(M6ReferenceData.NisMeanUpper, 6) + "]",
                   s.Diverged == 0 && s.NisMean >= M6ReferenceData.NisMeanLower && s.NisMean <= M6ReferenceData.NisMeanUpper);

        KalmanFilterResult r = Noisy0().F2;
        for (int i = 0; i < 7; i++)
        {
            double err = r.State[i] - truthFinal[i];
            double sigma = Math.Sqrt(r.Covariance[i, i]);
            report.Add("M6-08", "③ F2 잡음 실행 k = 0: t_f " + StateName(i) + " 추정 오차", "통계", "0 ± 3√Pᵢᵢ",
                       Sci(err) + " " + Unit(i) + " (" + Fix(err / sigma, 3) + "σ, √Pᵢᵢ = " + Sci(sigma) + ")",
                       "|오차| ≤ 3√Pᵢᵢ", !r.Diverged && Math.Abs(err) <= SigmaBound * sigma);
        }
        int dof = 3 * epochSteps.Length;
        report.Add("M6-08", "③ F2 잡음 실행 k = 0 의 NIS 합 (자유도 " + dof + ")", "통계", "χ²(" + dof + ") 99.73% 구간",
                   Fix(r.NisSum, 4), "[" + Fix(M6ReferenceData.NisSumLower, 4) + ", " + Fix(M6ReferenceData.NisSumUpper, 4) + "]",
                   !r.Diverged && r.NisSum >= M6ReferenceData.NisSumLower && r.NisSum <= M6ReferenceData.NisSumUpper);

        string prior = "";
        DragCase c = Noisy0();
        for (int i = 0; i < 7; i++) prior += (i > 0 ? ", " : "") + Fix((c.PriorState[i] - truthInitial[i]) / c.PriorSigma[i], 3);
        report.AddObservation("M6-08 F2 몬테카를로: NEES > " + Fix(Nees7Single9973, 3) + " 인 실행 " + s.OutsideNees + "회 (기대 0.27회), 계산 시간 " + Fix(s.Seconds, 1)
            + " s. k = 0 사전 오차 g = (" + prior + "), NEES " + Fix(Nees(r), 3) + ".");
        for (int e = 0; e < epochSteps.Length; e++) report.AddSeriesPoint("M6 nis", "F2 k0", epochSteps[e] * Step, r.Nis[e]);
        AssertRowsPass(start);
    }

    // ───────────────────────── M6-09 ─────────────────────────
    [Test]
    public void M6_09_DragFilterCovariancePositiveAndShrinking()
    {
        int start = report.Rows.Count;
        AddShrinkRow(NoiseFree());
        AddShrinkRow(Noisy0());
        AssertRowsPass(start);
    }

    void AddShrinkRow(DragCase c)
    {
        KalmanFilterResult r = c.F2;
        bool pass = !r.Diverged && r.UpdateCount == epochSteps.Length && r.NonPositiveUpdates == 0 && r.MaxDiagonalRatio <= 1.0;
        report.Add("M6-09", c.Label + ": F2 모든 갱신 뒤 P 콜레스키 성공, P⁺ᵢᵢ ≤ P⁻ᵢᵢ", "성질", "M5 H-07",
                   "갱신 " + r.UpdateCount + "회, 콜레스키 실패 " + r.NonPositiveUpdates + "회, max P⁺ᵢᵢ/P⁻ᵢᵢ " + Num(r.MaxDiagonalRatio, 8),
                   "실패 0, 비 ≤ 1", pass);
    }

    // ───────────────────────── M6-10 ─────────────────────────
    [Test]
    public void M6_10_Reproducible()
    {
        int start = report.Rows.Count;
        DragCase first = Noisy0();
        DragCase second = MakeData(0);
        second.F1 = RunF1(second, M6ReferenceData.ProcessNoise);
        second.F2 = RunF2(second, M6ReferenceData.BPriorFraction);
        AddSameRow("F1", first.F1, second.F1);
        AddSameRow("F2", first.F2, second.F2);
        AssertRowsPass(start);
    }

    void AddSameRow(string name, KalmanFilterResult a, KalmanFilterResult b)
    {
        int n = a.StateSize;
        int mismatches = 0;
        for (int i = 0; i < n; i++)
        {
            if (!SameBits(a.State[i], b.State[i])) mismatches++;
            for (int j = 0; j < n; j++)
                if (!SameBits(a.Covariance[i, j], b.Covariance[i, j])) mismatches++;
        }
        if (!SameBits(a.NisSum, b.NisSum)) mismatches++;
        report.Add("M6-10", "같은 시드(k = 0)로 " + name + " 두 번 실행: x̂ " + n + " + P " + (n * n) + " + NIS 합 1 = " + (n + n * n + 1) + "개 값", "재현", "첫 실행",
                   "비트가 다른 값 " + mismatches + "개", "0개", mismatches == 0);
    }

    // ───────────────────────── 관찰 ─────────────────────────
    [Test]
    public void M6_O1_BPriorScaleObservation()
    {
        double[] fractions = { 0.1, 0.25, 0.5 };
        for (int fi = 0; fi < fractions.Length; fi++)
        {
            MonteCarloSummary s = RunMonteCarloF2(fractions[fi]);
            report.AddObservation("O-1 F2 B 사전 σ " + Num(fractions[fi] * 100.0, 3) + "%, N = " + s.Runs + ": 평균 NEES " + Num(s.NeesMean, 6) + ", 평균 NIS " + Num(s.NisMean, 6)
                + ", NEES > " + Fix(Nees7Single9973, 3) + " 인 실행 " + s.OutsideNees + "회, 발산 " + s.Diverged + "회 (평균에서 뺌), 계산 시간 " + Fix(s.Seconds, 1) + " s.");
            report.AddSeriesPoint("M6 o1 nees_mean", "fraction", fractions[fi], s.NeesMean);
        }
        report.AddSeriesPoint("M6 o1 nees_mean", "fraction", M6ReferenceData.BPriorFraction, MonteCarlo().F2.NeesMean);
    }

    [Test]
    public void M6_O2_ProcessNoiseScaleObservation()
    {
        double[] scales = { 0.5, 1.0, 2.0, 4.0 };
        for (int si = 0; si < scales.Length; si++)
        {
            MonteCarloSummary s = scales[si] == 1.0 ? MonteCarlo().F1 : RunMonteCarloF1(scales[si] * M6ReferenceData.ProcessNoise);
            report.AddObservation("O-2 F1 q = " + Num(scales[si] * M6ReferenceData.ProcessNoise, 3) + " km²/s³ (" + Num(scales[si], 3) + "배), N = " + s.Runs
                + ": 평균 NIS " + Num(s.NisMean, 6) + ", 평균 NEES " + Num(s.NeesMean, 6) + ", t_f 위치 σ 평균 (" + DescribeSigma(s) + ") m, 계산 시간 " + Fix(s.Seconds, 1) + " s.");
            report.AddSeriesPoint("M6 o2 nis_mean", "q", scales[si] * M6ReferenceData.ProcessNoise, s.NisMean);
            report.AddSeriesPoint("M6 o2 nees_mean", "q", scales[si] * M6ReferenceData.ProcessNoise, s.NeesMean);
        }
    }

    [Test]
    public void M6_O3_AccuracyComparison()
    {
        MonteCarloSet set = MonteCarlo();
        MonteCarloSummary[] list = { set.F0, set.F1, set.F2 };
        string[] names = { "F0", "F1", "F2" };
        for (int i = 0; i < 3; i++)
        {
            MonteCarloSummary s = list[i];
            double rms = Math.Sqrt(s.PositionErrorSquareSum / s.Valid) * 1000.0;
            report.AddObservation("O-3 " + names[i] + " (N = " + s.Valid + "): t_f 위치 σ 평균 (" + DescribeSigma(s) + ") m, 실제 위치 오차 RMS " + Num(rms, 5)
                + " m, 평균 NEES " + Num(s.NeesMean, 5) + ", 평균 NIS " + Num(s.NisMean, 5) + ".");
        }
    }

    [Test]
    public void M6_O5_BEstimateHistory()
    {
        KalmanFilterResult r = NoiseFree().F2;
        string text = "";
        int first = 0;
        for (int e = 1; e <= epochSteps.Length; e++)
        {
            if (e < epochSteps.Length && epochSteps[e] == epochSteps[e - 1] + 1) continue;
            int last = e - 1;
            if (text.Length > 0) text += "; ";
            text += "통과 " + Num(epochSteps[first] * Step, 6) + "~" + Num(epochSteps[last] * Step, 6) + " s 끝: B " + Num(r.PosteriorStates[last, 6], 8)
                  + ", σ_B " + Sci(r.PosteriorSigmas[last, 6]) + " (" + Fix(r.PosteriorSigmas[last, 6] / M6ReferenceData.BTrue * 100.0, 3) + "%)";
            first = e;
        }
        for (int e = 0; e < epochSteps.Length; e++)
        {
            report.AddSeriesPoint("M6 o5 b", "잡음0", epochSteps[e] * Step, r.PosteriorStates[e, 6]);
            report.AddSeriesPoint("M6 o5 sigma_b", "잡음0", epochSteps[e] * Step, r.PosteriorSigmas[e, 6]);
        }
        report.AddObservation("O-5 잡음 0 F2 의 B 추정 과정 (사전 0.01122 ± 2.2e-4, 참값 0.011): " + text + ". 첫 갱신 뒤 σ_B " + Sci(r.PosteriorSigmas[0, 6])
            + " (정답지 2.200e-4).");
    }

    // ───────────────────────── 실행 도움 함수 ─────────────────────────
    DragCase NoiseFree()
    {
        if (noiseFree == null)
        {
            DragCase c = new DragCase();
            c.Label = "잡음 0";
            c.Measurements = truthMeasurements;
            for (int i = 0; i < 7; i++)
            {
                c.PriorSigma[i] = M6ReferenceData.PriorSigma[i];
                c.PriorState[i] = truthInitial[i] + c.PriorSigma[i] * Offset[i];
            }
            c.F0 = RunF0(c);
            c.F1 = RunF1(c, M6ReferenceData.ProcessNoise);
            c.F2 = RunF2(c, M6ReferenceData.BPriorFraction);
            CompleteBatch(c);
            noiseFree = c;
        }
        return noiseFree;
    }

    DragCase Noisy0()
    {
        if (noisy0 == null)
        {
            DragCase c = MakeData(0);
            c.F0 = RunF0(c);
            c.F1 = RunF1(c, M6ReferenceData.ProcessNoise);
            c.F2 = RunF2(c, M6ReferenceData.BPriorFraction);
            CompleteBatch(c);
            noisy0 = c;
        }
        return noisy0;
    }

    /// <summary>
    /// 실행 번호 k: 시드 20261217 + k 로 ① 사전 오차 g 7개 ② 관측 잡음(시각마다 ρ, Az, El) 을 뽑는다 (정답지 1.5절).
    /// 사전 상태는 B 사전 σ 2% 기준으로 채운다. 다른 σ_B 는 RunF2 가 g₇ 로 다시 만든다
    /// </summary>
    DragCase MakeData(int k)
    {
        GaussianRandom rng = new GaussianRandom(SeedBase + (ulong)k);
        DragCase c = new DragCase();
        c.Label = "잡음 실행 k = " + k;
        for (int i = 0; i < 7; i++)
        {
            c.PriorSigma[i] = M6ReferenceData.PriorSigma[i];
            c.PriorState[i] = truthInitial[i] + c.PriorSigma[i] * rng.Next();
        }
        c.Measurements = new double[truthMeasurements.Length];
        for (int e = 0; e < epochSteps.Length; e++)
        {
            c.Measurements[3 * e] = truthMeasurements[3 * e] + SigmaRange * rng.Next();
            c.Measurements[3 * e + 1] = truthMeasurements[3 * e + 1] + sigmaAngle * rng.Next();
            c.Measurements[3 * e + 2] = truthMeasurements[3 * e + 2] + sigmaAngle * rng.Next();
        }
        return c;
    }

    KalmanFilterResult RunF0(DragCase c)
    {
        return RunF1(c, 0.0);
    }

    /// <summary>항력 없는 6상태 필터. q = 0 이면 F0</summary>
    KalmanFilterResult RunF1(DragCase c, double q)
    {
        OrbitKalmanFilter f = new OrbitKalmanFilter(NewPropagator(), model, Step, StepCount, epochSteps, c.Measurements, SigmaRange, sigmaAngle);
        f.ProcessNoise = q;
        double[] prior = new double[6];
        for (int i = 0; i < 6; i++) prior[i] = c.PriorState[i];
        return f.Run(prior, DiagonalCovariance(c.PriorSigma, 6));
    }

    /// <summary>항력 포함 7상태 필터. B 사전 σ = fraction × B_true, 사전 B = B_true + σ_B g₇ (g₇ 는 2% 기준에서 거꾸로 구한다)</summary>
    KalmanFilterResult RunF2(DragCase c, double fraction)
    {
        double[] prior = new double[7];
        double[] sigma = new double[7];
        for (int i = 0; i < 7; i++)
        {
            prior[i] = c.PriorState[i];
            sigma[i] = c.PriorSigma[i];
        }
        if (fraction != M6ReferenceData.BPriorFraction)
        {
            double g = (c.PriorState[6] - truthInitial[6]) / c.PriorSigma[6];
            sigma[6] = fraction * M6ReferenceData.BTrue;
            prior[6] = truthInitial[6] + sigma[6] * g;
        }
        OrbitKalmanFilter f = new OrbitKalmanFilter(NewDragPropagator(), model, Step, StepCount, epochSteps, c.Measurements, SigmaRange, sigmaAngle);
        return f.Run(prior, DiagonalCovariance(sigma, 7));
    }

    /// <summary>7상태 사전정보 포함 배치, 수렴해의 t_f 전파와 Φ P Φᵀ</summary>
    void CompleteBatch(DragCase c)
    {
        BatchOrbitDetermination batch = new BatchOrbitDetermination(NewDragPropagator(), model, Step, StepCount, epochSteps, c.Measurements, SigmaRange, sigmaAngle);
        batch.SetPrior(c.PriorState, c.PriorSigma);
        c.Batch = batch.Run(c.PriorState);

        DragVariationalPropagator p = NewDragPropagator();
        double[] s = AugmentedState.Create(c.Batch.Estimate, 7);
        for (int k = 0; k < StepCount; k++) p.Step(s, Step);
        double[,] phi = new double[7, 7];
        for (int i = 0; i < 7; i++)
        {
            c.BatchAtEnd[i] = s[i];
            for (int j = 0; j < 7; j++) phi[i, j] = AugmentedState.Phi(s, 7, i, j);
        }
        double[,] temp = new double[7, 7];
        for (int i = 0; i < 7; i++)
            for (int j = 0; j < 7; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < 7; k++) sum += phi[i, k] * c.Batch.Covariance[k, j];
                temp[i, j] = sum;
            }
        for (int i = 0; i < 7; i++)
            for (int j = 0; j < 7; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < 7; k++) sum += temp[i, k] * phi[j, k];
                c.BatchCovAtEnd[i, j] = sum;
            }
    }

    MonteCarloSet MonteCarlo()
    {
        if (monteCarlo == null)
        {
            MonteCarloSet set = new MonteCarloSet();
            int runs = M6ReferenceData.MonteCarloRuns;
            for (int k = 0; k < runs; k++)
            {
                DragCase c = MakeData(k);
                Stopwatch watch = Stopwatch.StartNew();
                KalmanFilterResult r0 = RunF0(c);
                set.F0.Seconds += watch.Elapsed.TotalSeconds;
                watch.Restart();
                KalmanFilterResult r1 = RunF1(c, M6ReferenceData.ProcessNoise);
                set.F1.Seconds += watch.Elapsed.TotalSeconds;
                watch.Restart();
                KalmanFilterResult r2 = RunF2(c, M6ReferenceData.BPriorFraction);
                set.F2.Seconds += watch.Elapsed.TotalSeconds;
                Accumulate(set.F0, r0, k, "F0");
                Accumulate(set.F1, r1, k, "F1");
                Accumulate(set.F2, r2, k, "F2");
            }
            Finish(set.F0, runs);
            Finish(set.F1, runs);
            Finish(set.F2, runs);
            monteCarlo = set;
        }
        return monteCarlo;
    }

    MonteCarloSummary RunMonteCarloF1(double q)
    {
        MonteCarloSummary s = new MonteCarloSummary();
        int runs = M6ReferenceData.MonteCarloRuns;
        Stopwatch watch = Stopwatch.StartNew();
        for (int k = 0; k < runs; k++) Accumulate(s, RunF1(MakeData(k), q), k, null);
        Finish(s, runs);
        s.Seconds = watch.Elapsed.TotalSeconds;
        return s;
    }

    MonteCarloSummary RunMonteCarloF2(double fraction)
    {
        MonteCarloSummary s = new MonteCarloSummary();
        int runs = M6ReferenceData.MonteCarloRuns;
        Stopwatch watch = Stopwatch.StartNew();
        for (int k = 0; k < runs; k++) Accumulate(s, RunF2(MakeData(k), fraction), k, null);
        Finish(s, runs);
        s.Seconds = watch.Elapsed.TotalSeconds;
        return s;
    }

    /// <summary>실행 하나를 요약에 더한다. series 가 null 이 아니면 그림용 점도 남긴다</summary>
    void Accumulate(MonteCarloSummary s, KalmanFilterResult r, int k, string series)
    {
        s.NisSum += r.NisSum;
        s.NisCount += r.UpdateCount;
        if (r.Diverged)
        {
            s.Diverged++;
            return;
        }
        double nees = Nees(r);
        if (double.IsNaN(nees))
        {
            s.Diverged++;
            return;
        }
        s.NeesSum += nees;
        s.Valid++;
        double single = r.StateSize == 7 ? Nees7Single9973 : Nees6Single9973;
        if (nees > single) s.OutsideNees++;
        double e2 = 0.0;
        for (int i = 0; i < 3; i++)
        {
            s.SigmaSum[i] += Math.Sqrt(r.Covariance[i, i]);
            double e = r.State[i] - truthFinal[i];
            e2 += e * e;
        }
        s.PositionErrorSquareSum += e2;
        if (series != null)
        {
            report.AddSeriesPoint("M6 mc nees", series, k, nees);
            report.AddSeriesPoint("M6 mc nis_sum", series, k, r.NisSum);
        }
    }

    static void Finish(MonteCarloSummary s, int runs)
    {
        s.Runs = runs;
        s.NeesMean = s.Valid > 0 ? s.NeesSum / s.Valid : double.NaN;
        s.NisMean = s.NisCount > 0 ? s.NisSum / s.NisCount : double.NaN;
    }

    static string DescribeSigma(MonteCarloSummary s)
    {
        string text = "";
        for (int i = 0; i < 3; i++) text += (i > 0 ? ", " : "") + Num(s.SigmaSum[i] / s.Valid * 1000.0, 5);
        return text;
    }

    /// <summary>NEES ε = eᵀ P⁻¹ e, e = x̂(t_f) − 참값(t_f). 상태 크기는 결과를 따른다. P 가 양의 정부호가 아니면 NaN</summary>
    double Nees(KalmanFilterResult r)
    {
        int n = r.StateSize;
        double[,] inverse = new double[n, n];
        if (!NormalEquations.CholeskyInverse(r.Covariance, n, inverse)) return double.NaN;
        double[] e = new double[n];
        for (int i = 0; i < n; i++) e[i] = r.State[i] - truthFinal[i];
        double sum = 0.0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) sum += e[i] * inverse[i, j] * e[j];
        return sum;
    }

    static VariationalPropagator NewPropagator()
    {
        return new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
    }

    DragVariationalPropagator NewDragPropagator()
    {
        // 적분기는 작업 배열을 품고 있어 실행마다 새로 만든다
        return new DragVariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2, drag);
    }

    static double[,] DiagonalCovariance(double[] sigma, int n)
    {
        double[,] p = new double[n, n];
        for (int i = 0; i < n; i++) p[i, i] = sigma[i] * sigma[i];
        return p;
    }

    /// <summary>max |Pᵢⱼ − 기준ᵢⱼ| / √(기준ᵢᵢ 기준ⱼⱼ). 기준은 n×n 행 우선</summary>
    static double CovarianceGap(double[,] got, double[] want, int n)
    {
        double worst = 0.0;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double scale = Math.Sqrt(want[(n + 1) * i] * want[(n + 1) * j]);
                worst = Math.Max(worst, Math.Abs(got[i, j] - want[n * i + j]) / scale);
            }
        }
        return worst;
    }

    static double[] Flatten(double[,] m)
    {
        int n = m.GetLength(0);
        double[] a = new double[n * n];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) a[n * i + j] = m[i, j];
        return a;
    }

    static double MaxOf(double[] values)
    {
        double worst = double.NegativeInfinity;
        for (int i = 0; i < values.Length; i++) worst = Math.Max(worst, values[i]);
        return worst;
    }

    static bool SameBits(double a, double b)
    {
        return BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }

    static double Norm3(double[] a, double[] b, int offset)
    {
        double dx = a[offset] - b[offset], dy = a[offset + 1] - b[offset + 1], dz = a[offset + 2] - b[offset + 2];
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    static string StateName(int i)
    {
        string[] names = { "x", "y", "z", "vx", "vy", "vz", "B" };
        return names[i];
    }

    static string Unit(int i)
    {
        if (i < 3) return "km";
        return i < 6 ? "km/s" : "m²/kg";
    }

    void AssertRowsPass(int startIndex)
    {
        string failed = "";
        for (int i = startIndex; i < report.Rows.Count; i++)
            if (!report.Rows[i].Pass) failed += "\n  " + report.Rows[i].Id + " " + report.Rows[i].Item + " : " + report.Rows[i].Measured;
        Assert.IsTrue(failed.Length == 0, "FAIL 판정 줄:" + failed);
    }

    static string Sci(double x) { return x.ToString("0.00E+00", CultureInfo.InvariantCulture); }
    static string Num(double x, int digits) { return x.ToString("G" + digits, CultureInfo.InvariantCulture); }
    static string Fix(double x, int digits) { return x.ToString("F" + digits, CultureInfo.InvariantCulture); }
}
