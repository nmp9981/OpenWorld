using System;
using System.Diagnostics;
using System.Globalization;
using NUnit.Framework;

/// <summary>
/// M5 확장 칼만 필터 궤도 추적 검증. 기준값·허용오차는 docs/m5-answer-key.md 5장을 따른다.
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M5_<시각>.md, .csv, _series.csv
/// System.Math 는 기준값 쪽 계산(각도 환산, 비교용 제곱근)에만 쓴다 (Q-02).
/// 통계 시험(M5-06~09)의 시드는 정답지 1.5절에 고정돼 있다. 실패해도 시드를 바꾸지 않는다.
/// </summary>
[TestFixture]
public class M5KalmanFilterTests
{
    // ── 판정 기준 (정답지 5장) ──
    const double TolLinearRel = 1e-12;          // M5-01
    const double TolStateSigma = 1e-6;          // M5-02 ①②, M5-03 ① (max|차|/√Pᵢᵢ)
    const double TolCovarianceNorm = 1e-8;      // M5-02 ①②, M5-03 ② (max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ))
    const double TolFirstGainRel = 1e-10;       // M5-03 ①
    const double TolFirstCovNorm = 1e-10;       // M5-03 ①
    const double TolFinalPosKm = 1e-7;          // M5-03 ②
    const double TolFinalVelKmS = 1e-10;        // M5-03 ②
    const double TolBatchSigma = 1e-5;          // M5-04 ①
    const double TolFilterVsBatch = 0.5;        // M5-04 ② (Q-52)
    const double TolFilterVsBatchCov = 1e-2;    // M5-04 ③
    const double SigmaBound = 3.0;              // M5-06
    const double NeesSingle9973 = 20.062;       // 관찰 O-1: 자유도 6 카이제곱 99.73% 분위수

    const double Deg = Math.PI / 180.0;

    // ── 쌍둥이 실험 조건 (정답지 1장, M4 와 같음) ──
    const double Step = 10.0;
    const int StepCount = 8640;
    const double MaskDeg = 10.0;
    const double SigmaRange = 0.010;            // km
    const double SigmaAngleDeg = 0.01;
    const ulong SeedBase = 20261216UL;          // 시드 = SeedBase + k (정답지 1.5절)
    const double PriorScale = 0.03;             // P₀ 배율 (Q-50): σ_r = 0.03 km, σ_v = 3e-5 km/s

    VerificationReport report;
    RangeAzElModel model;
    double sigmaAngle;

    int[] epochSteps;
    double[] truthMeasurements;
    double[] truthFinal = new double[6];

    // 여러 시험이 같이 쓰는 실행 (처음 쓸 때 계산)
    TrackCase noiseFree;
    TrackCase noisy0;
    double noisy0Seconds;
    MonteCarloSummary monteCarlo;

    /// <summary>한 관측 자료(사전 상태 + 관측값)에 대한 EKF·LKF·배치 결과</summary>
    sealed class TrackCase
    {
        public string Label;
        public double[] Measurements;
        public double[] PriorState;
        public double[] PriorSigma;
        public KalmanFilterResult Ekf;
        public KalmanFilterResult Lkf;
        public BatchResult Batch;
        public double[] PhiPrior = new double[36];        // 사전 상태에서 출발한 Φ(t_f), 행 우선
        public double[] BatchAtEnd = new double[6];        // 배치 수렴해를 t_f 로 전파
        public double[,] BatchCovAtEnd = new double[6, 6]; // Φ P_배치 Φᵀ
    }

    sealed class MonteCarloSummary
    {
        public int Runs;
        public double NeesMean;
        public double NisMean;
        public int Diverged;
        public int OutsideNees;
        public double Seconds;
        public double[] NormSquareSum = new double[6];
    }

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M5", "확장 칼만 필터 궤도 추적");
        report.AddRunInfo("상수 세트", "μ = 398600.4418 km³/s², Rₑ = 6378.1363 km, J2 = 1.08262668e-3. 지상국 WGS84. ωₑ = 7.292115146706979e-5 rad/s");
        report.AddRunInfo("쌍둥이 실험", "참값 ORB-A, 2체 + J2. 필터도 같은 모델·같은 적분기, 공정 잡음 Q = 0. 관측·지상국·σ 는 M4 와 같음");
        report.AddRunInfo("필터", "EKF 벡터 갱신(ρ, Az, El), 조셉 형식, 갱신·전파 뒤 (P + Pᵀ)/2. 스텝마다 Φ 를 I 에서 다시 시작해 P ← ΦPΦᵀ (Q-51)");
        report.AddRunInfo("사전 정보", "P₀ = diag((30 m)², (3 cm/s)²) (Q-50). 결정적 시험 x̄₀ = 참값 + 0.03 × (1, −1, 1) km·m/s, 통계 시험 x̄₀ = 참값 + σ ⊙ g");
        report.AddRunInfo("난수", "GaussianRandom(Box–Muller) ← RandomD(PCG32) 시드 20261216 + k. 사전 오차 6개 → 관측 시각 순서로 ρ, Az, El");
        report.AddRunInfo("비교 대상", "사전정보 포함 배치(BatchOrbitDetermination.SetPrior), 선형화 칼만 필터(OrbitKalmanFilter.Linearized)");
        report.AddRunInfo("기준값", "docs/m5-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M5/M5ReferenceData.cs (자동 생성)");

        GroundStation station = new GroundStation(new Geodetic(36.0 * Deg, 127.0 * Deg, 0.0));
        model = new RangeAzElModel(station, EarthConstants.RotationRate);
        sigmaAngle = SigmaAngleDeg * Deg;
        BuildTruth();
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        UnityEngine.Debug.Log("M5 결과 파일: " + path);
    }

    /// <summary>참값 궤적을 한 번 적분해 관측 시각(고각 > 10°), 잡음 없는 관측값, t_f 상태를 만든다 (M4 와 같은 방법)</summary>
    void BuildTruth()
    {
        VariationalPropagator propagator = NewPropagator();
        int[] stepsBuffer = new int[StepCount + 1];
        double[] valuesBuffer = new double[3 * (StepCount + 1)];
        double[] y = new double[3];
        int count = 0;

        double[] s = VariationalPropagator.InitialAugmentedState(M4ReferenceData.TrueState);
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
        for (int i = 0; i < 6; i++) truthFinal[i] = s[i];

        double posErr = Norm3(truthFinal, M5ReferenceData.TrueFinalState, 0);
        report.AddObservation("관측 시각 " + count + "개 (정답지 " + M5ReferenceData.UpdateCount + "개), 첫 관측 스텝 " + epochSteps[0]
            + " (정답지 " + M5ReferenceData.FirstUpdateStep + "). 참값 t_f 위치와 기준값 차이 " + Sci(posErr) + " km.");
    }

    // ───────────────────────── M5-01 ─────────────────────────
    [Test]
    public void M5_01_LinearKalmanFilter()
    {
        int start = report.Rows.Count;

        // 칼만 필터: 1차원 등속, H = [1, 0], R = 1, Φ = [[1, 1], [0, 1]], x̄₀ = 0, P₀ = I
        double[] zs = { 1.0, 3.0, 4.0 };
        double[] x = { 0.0, 0.0 };
        double[,] p = { { 1.0, 0.0 }, { 0.0, 1.0 } };
        double[,] phi = { { 1.0, 1.0 }, { 0.0, 1.0 } };
        double[,] h = { { 1.0, 0.0 } };
        double[,] work = new double[2, 2];
        KalmanUpdate updater = new KalmanUpdate(2, 1);
        bool ok = true;
        string trail = "";
        for (int t = 0; t < zs.Length; t++)
        {
            if (t > 0)
            {
                x[0] = x[0] + x[1];   // x ← Φ x
                KalmanUpdate.Propagate(p, phi, 2, work);
            }
            double[] y = { zs[t] - x[0] };
            ok &= updater.Apply(x, p, h, y, new double[] { 1.0 });
            trail += (t > 0 ? ", " : "") + "t = " + t + ": K = (" + Num(updater.Gain[0, 0], 15) + ", " + Num(updater.Gain[1, 0], 15) + ")";
        }
        double[] gotKf = { x[0], x[1], p[0, 0], p[0, 1], p[1, 1] };
        double[] wantKf = { M5ReferenceData.LinearFinalState[0], M5ReferenceData.LinearFinalState[1],
                            M5ReferenceData.LinearFinalCov[0], M5ReferenceData.LinearFinalCov[1], M5ReferenceData.LinearFinalCov[2] };
        AddRelativeRow("칼만 필터 t = 2 의 x̂ = (p, v), P (KalmanUpdate, 조셉 형식)", "(11/3, 4/3), [[2/3, 1/3], [·, 4/15]]",
                       gotKf, wantKf, ok && p[0, 1] == p[1, 0]);

        // 사전정보 포함 배치: 상태 (a, b), z = a + b t. 사전 항은 단위 행, 잔차 x̄₀ − 0 = 0
        NormalEquations ne = new NormalEquations(2);
        ne.Add(new double[] { 1.0, 0.0 }, 0.0, 1.0);
        ne.Add(new double[] { 0.0, 1.0 }, 0.0, 1.0);
        for (int t = 0; t < zs.Length; t++) ne.Add(new double[] { 1.0, t }, zs[t], 1.0);
        double[] ab = new double[2];
        double[,] pb = new double[2, 2];
        bool solved = ne.Solve(ab, pb);
        double[] gotBatch = { ab[0], ab[1], pb[0, 0], pb[0, 1], pb[1, 1] };
        double[] wantBatch = { M5ReferenceData.LinearBatchState[0], M5ReferenceData.LinearBatchState[1],
                               M5ReferenceData.LinearBatchCov[0], M5ReferenceData.LinearBatchCov[1], M5ReferenceData.LinearBatchCov[2] };
        AddRelativeRow("사전정보 포함 배치 t = 0 의 x̂₀, P (NormalEquations)", "(1, 4/3), [[2/5, −1/5], [·, 4/15]]",
                       gotBatch, wantBatch, solved);

        // 등가 관계 (2.11): 배치 해를 Φ(2) = [[1, 2], [0, 1]] 로 옮기면 칼만 필터 결과와 같다
        double xa = ab[0] + 2.0 * ab[1];
        double p11 = pb[0, 0] + 4.0 * pb[0, 1] + 4.0 * pb[1, 1];
        double p12 = pb[0, 1] + 2.0 * pb[1, 1];
        double gap = Math.Max(Math.Max(Math.Abs(xa - x[0]), Math.Abs(ab[1] - x[1])),
                              Math.Max(Math.Max(Math.Abs(p11 - p[0, 0]), Math.Abs(p12 - p[0, 1])), Math.Abs(pb[1, 1] - p[1, 1])));
        report.AddObservation("M5-01 등가 관계 (2.11): 배치 해를 t = 2 로 옮긴 값과 칼만 필터 결과의 최대 차이 " + Sci(gap) + ". " + trail + ".");
        AssertRowsPass(start);
    }

    void AddRelativeRow(string item, string reference, double[] got, double[] want, bool ok)
    {
        double worst = 0.0;
        string detail = "";
        for (int i = 0; i < got.Length; i++)
        {
            double rel = Math.Abs(got[i] - want[i]) / Math.Abs(want[i]);
            if (rel > worst) worst = rel;
            detail += (i > 0 ? ", " : "") + Num(got[i], 15);
        }
        report.Add("M5-01", item, "기준", reference, detail + " / 최대 상대 차이 " + Sci(worst) + (ok ? "" : " / 계산 실패 또는 P 비대칭"),
                   "상대 " + Sci(TolLinearRel), ok && worst <= TolLinearRel);
    }

    // ───────────────────────── M5-02 ─────────────────────────
    [Test]
    public void M5_02_LinearizedFilterEqualsBatchFirstIteration()
    {
        int start = report.Rows.Count;
        TrackCase c = NoiseFree();

        // ① 배치 1회 반복 vs decimal
        double stepWorst = 0.0;
        int stepIndex = 0;
        for (int i = 0; i < 6; i++)
        {
            double d = Math.Abs(c.Batch.FirstStep[i] - M5ReferenceData.BatchFirstStep[i]) / Math.Sqrt(M5ReferenceData.BatchFirstCov[7 * i]);
            if (d > stepWorst) { stepWorst = d; stepIndex = i; }
        }
        report.Add("M5-02", "① 사전정보 포함 배치 1회 반복 Δx (잡음 0)", "기준", "표 5 (45자리)",
                   "max|차|/√Pᵢᵢ " + Sci(stepWorst) + " (" + StateName(stepIndex) + ")", Sci(TolStateSigma), stepWorst <= TolStateSigma);
        double covWorst = CovarianceGap(c.Batch.FirstCovariance, M5ReferenceData.BatchFirstCov);
        report.Add("M5-02", "① 같은 반복의 P (36성분)", "기준", "표 5 (45자리)",
                   "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(covWorst), Sci(TolCovarianceNorm), covWorst <= TolCovarianceNorm);

        // ② LKF vs Φ(t_f)·(배치 1회)
        AddLkfRows(c);
        AddLkfRows(Noisy0());
        AssertRowsPass(start);
    }

    void AddLkfRows(TrackCase c)
    {
        double[] mapped = new double[6];
        double[,] mappedCov = new double[6, 6];
        MapToEnd(c.PhiPrior, c.Batch.FirstStep, c.Batch.FirstCovariance, mapped, mappedCov);

        double worst = 0.0;
        int index = 0;
        for (int i = 0; i < 6; i++)
        {
            double d = Math.Abs(c.Lkf.Deviation[i] - mapped[i]) / Math.Sqrt(c.Lkf.Covariance[i, i]);
            if (d > worst) { worst = d; index = i; }
        }
        double covWorst = CovarianceGap(c.Lkf.Covariance, Flatten(mappedCov));
        report.Add("M5-02", "② " + c.Label + ": LKF δx(t_f) vs Φ(t_f) Δx_배치1", "기준", "식 (2.12)",
                   "max|차|/√Pᵢᵢ " + Sci(worst) + " (" + StateName(index) + ")" + (c.Lkf.Diverged ? " / LKF 발산" : ""),
                   Sci(TolStateSigma), !c.Lkf.Diverged && worst <= TolStateSigma);
        report.Add("M5-02", "② " + c.Label + ": LKF P(t_f) vs Φ P_배치1 Φᵀ", "기준", "식 (2.12)",
                   "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(covWorst), Sci(TolCovarianceNorm), covWorst <= TolCovarianceNorm);
    }

    // ───────────────────────── M5-03 ─────────────────────────
    [Test]
    public void M5_03_ExtendedFilterReference()
    {
        int start = report.Rows.Count;
        KalmanFilterResult r = NoiseFree().Ekf;

        // ① 첫 갱신
        double xWorst = 0.0;
        for (int i = 0; i < 6; i++)
        {
            double d = Math.Abs(r.FirstPosteriorState[i] - M5ReferenceData.FirstPosteriorState[i]) / Math.Sqrt(M5ReferenceData.FirstPosteriorCov[7 * i]);
            xWorst = Math.Max(xWorst, d);
        }
        report.Add("M5-03", "① 첫 갱신 x̂⁺ (스텝 " + r.FirstUpdateStep + ", 정답지 " + M5ReferenceData.FirstUpdateStep + ")", "기준", "표 3 (45자리)",
                   "max|차|/√P⁺ᵢᵢ " + Sci(xWorst), Sci(TolStateSigma),
                   r.FirstUpdateStep == M5ReferenceData.FirstUpdateStep && xWorst <= TolStateSigma);

        // K: 열(ρ, Az, El)마다 단위가 달라 열별 max|차|/max|K열| 의 최대를 쓴다 (정답지의 행렬 전체 기준보다 엄격)
        double gainWorst = 0.0;
        for (int j = 0; j < 3; j++)
        {
            double diff = 0.0, size = 0.0;
            for (int i = 0; i < 6; i++)
            {
                double want = M5ReferenceData.FirstGain[3 * i + j];
                diff = Math.Max(diff, Math.Abs(r.FirstGain[i, j] - want));
                size = Math.Max(size, Math.Abs(want));
            }
            gainWorst = Math.Max(gainWorst, diff / size);
        }
        report.Add("M5-03", "① 첫 갱신 이득 K (6×3)", "기준", "표 3 (45자리)",
                   "열별 max|차|/max|K열| 최대 " + Sci(gainWorst), Sci(TolFirstGainRel), gainWorst <= TolFirstGainRel);
        double pWorst = CovarianceGap(r.FirstPosteriorCovariance, M5ReferenceData.FirstPosteriorCov);
        report.Add("M5-03", "① 첫 갱신 P⁺ (36성분)", "기준", "표 3 (45자리)",
                   "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(pWorst), Sci(TolFirstCovNorm), pWorst <= TolFirstCovNorm);

        double priorGap = 0.0, innovationGap = 0.0;
        for (int i = 0; i < 6; i++)
            priorGap = Math.Max(priorGap, Math.Abs(r.FirstPriorState[i] - M5ReferenceData.FirstPriorState[i]) / Math.Sqrt(M5ReferenceData.FirstPriorCov[7 * i]));
        for (int i = 0; i < 3; i++)
            innovationGap = Math.Max(innovationGap, Math.Abs(r.FirstInnovation[i] - M5ReferenceData.FirstInnovation[i]) / Math.Sqrt(M5ReferenceData.FirstInnovationCov[4 * i]));
        report.AddObservation("M5-03 첫 갱신 판정 밖 기록: x̂⁻ 차이 " + Sci(priorGap) + " σ⁻, 혁신 y 차이 " + Sci(innovationGap) + " √S. "
            + "y = (" + Num(r.FirstInnovation[0], 10) + " km, " + Num(r.FirstInnovation[1], 10) + ", " + Num(r.FirstInnovation[2], 10) + " rad), "
            + "√S_ρρ = " + Num(Math.Sqrt(r.FirstInnovationCovariance[0, 0]), 10) + " km, y_ρ/√S_ρρ = " + Fix(r.FirstInnovation[0] / Math.Sqrt(r.FirstInnovationCovariance[0, 0]), 4)
            + " (H-04 손계산 −0.2928). NIS " + Num(r.FirstNis, 10) + " (정답지 " + Num(M5ReferenceData.FirstNis, 10) + ").");

        // ② t_f 상태와 P
        double posErr = Norm3(r.State, M5ReferenceData.EkfFinalState, 0);
        double velErr = Norm3(r.State, M5ReferenceData.EkfFinalState, 3);
        report.Add("M5-03", "② 잡음 0 EKF t = 86400 s 위치 (갱신 " + r.UpdateCount + "회)", "기준", "표 4", Sci(posErr) + " km",
                   Sci(TolFinalPosKm) + " km", !r.Diverged && posErr <= TolFinalPosKm);
        report.Add("M5-03", "② 잡음 0 EKF t = 86400 s 속도", "기준", "표 4", Sci(velErr) + " km/s",
                   Sci(TolFinalVelKmS) + " km/s", !r.Diverged && velErr <= TolFinalVelKmS);
        double finalCov = CovarianceGap(r.Covariance, M5ReferenceData.EkfFinalCov);
        report.Add("M5-03", "② 잡음 0 EKF t = 86400 s P (36성분)", "기준", "표 4",
                   "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(finalCov), Sci(TolCovarianceNorm), finalCov <= TolCovarianceNorm);

        string ratios = "";
        for (int i = 0; i < 6; i++)
            ratios += (i > 0 ? ", " : "") + StateName(i) + " " + Fix((r.State[i] - truthFinal[i]) / Math.Sqrt(r.Covariance[i, i]), 5);
        report.AddObservation("M5-03 잡음 0 EKF 의 (x̂ − 참값)/√Pᵢᵢ at t_f: " + ratios + " (정답지 표 4: 0.04356, −0.03732, −0.09873, 0.03311, 0.07666, 0.07727). NIS 합 "
            + Num(r.NisSum, 6) + ".");
        AssertRowsPass(start);
    }

    // ───────────────────────── M5-04 ─────────────────────────
    [Test]
    public void M5_04_ExtendedFilterVsBatch()
    {
        int start = report.Rows.Count;
        TrackCase c = NoiseFree();

        // ① 배치 수렴해 vs decimal
        double worst = 0.0;
        int index = 0;
        for (int i = 0; i < 6; i++)
        {
            double d = Math.Abs(c.Batch.Estimate[i] - M5ReferenceData.BatchConverged[i]) / Math.Sqrt(M5ReferenceData.BatchConvergedCov[7 * i]);
            if (d > worst) { worst = d; index = i; }
        }
        report.Add("M5-04", "① 사전정보 포함 배치 수렴해 x̂₀ (잡음 0, " + c.Batch.Iterations + "회 반복, 정답지 " + M5ReferenceData.BatchIterations + "회)", "기준",
                   "표 5 (45자리)", "max|차|/√Pᵢᵢ " + Sci(worst) + " (" + StateName(index) + ")", Sci(TolBatchSigma),
                   c.Batch.Converged && worst <= TolBatchSigma);

        AddFilterVsBatchRows(c);
        AddFilterVsBatchRows(Noisy0());
        report.AddObservation("O-2 잡음 0 실행: EKF NIS 합 " + Num(c.Ekf.NisSum, 6) + ", 배치 마지막 J " + Num(c.Batch.Cost, 6)
            + " (정답지 5.95297, 5.95928. 선형 문제라면 같은 값).");
        AssertRowsPass(start);
    }

    void AddFilterVsBatchRows(TrackCase c)
    {
        double worst = 0.0;
        string detail = "";
        for (int i = 0; i < 6; i++)
        {
            double d = (c.Ekf.State[i] - c.BatchAtEnd[i]) / Math.Sqrt(c.Ekf.Covariance[i, i]);
            worst = Math.Max(worst, Math.Abs(d));
            detail += (i > 0 ? ", " : "") + Fix(d, 4);
        }
        report.Add("M5-04", "② " + c.Label + ": (EKF − 배치 수렴해)/√P_EKF at t_f", "성질", "0 (식 (2.13))",
                   "(" + detail + "), 최대 " + Fix(worst, 4) + (c.Batch.Converged ? "" : " / 배치 미수렴"),
                   "6성분 모두 ≤ " + Fix(TolFilterVsBatch, 1), !c.Ekf.Diverged && c.Batch.Converged && worst <= TolFilterVsBatch);
        double covWorst = CovarianceGap(c.Ekf.Covariance, Flatten(c.BatchCovAtEnd));
        report.Add("M5-04", "③ " + c.Label + ": P_EKF(t_f) vs Φ P_배치 Φᵀ", "성질", "0",
                   "max|ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(covWorst), Sci(TolFilterVsBatchCov), covWorst <= TolFilterVsBatchCov);
    }

    // ───────────────────────── M5-05 ─────────────────────────
    [Test]
    public void M5_05_CovariancePositiveAndShrinking()
    {
        int start = report.Rows.Count;
        AddShrinkRow(NoiseFree());
        AddShrinkRow(Noisy0());
        AssertRowsPass(start);
    }

    void AddShrinkRow(TrackCase c)
    {
        KalmanFilterResult r = c.Ekf;
        bool pass = !r.Diverged && r.UpdateCount == epochSteps.Length && r.NonPositiveUpdates == 0 && r.MaxDiagonalRatio <= 1.0;
        report.Add("M5-05", c.Label + ": 모든 갱신 뒤 P 콜레스키 성공, P⁺ᵢᵢ ≤ P⁻ᵢᵢ", "성질", "H-07",
                   "갱신 " + r.UpdateCount + "회, 콜레스키 실패 " + r.NonPositiveUpdates + "회, max P⁺ᵢᵢ/P⁻ᵢᵢ " + Num(r.MaxDiagonalRatio, 8),
                   "실패 0, 비 ≤ 1", pass);
    }

    // ───────────────────────── M5-06 ─────────────────────────
    [Test]
    public void M5_06_NoisyEstimateWithinThreeSigma()
    {
        int start = report.Rows.Count;
        TrackCase c = Noisy0();
        KalmanFilterResult r = c.Ekf;
        for (int i = 0; i < 6; i++)
        {
            double err = r.State[i] - truthFinal[i];
            double sigma = Math.Sqrt(r.Covariance[i, i]);
            report.Add("M5-06", "잡음 실행 k = 0: t_f " + StateName(i) + " 추정 오차", "통계", "0 ± 3√Pᵢᵢ",
                       Sci(err) + " " + Unit(i) + " (" + Fix(err / sigma, 3) + "σ, √Pᵢᵢ = " + Sci(sigma) + ")",
                       "|오차| ≤ 3√Pᵢᵢ", !r.Diverged && Math.Abs(err) <= SigmaBound * sigma);
        }
        string prior = "";
        for (int i = 0; i < 6; i++) prior += (i > 0 ? ", " : "") + Fix((c.PriorState[i] - M4ReferenceData.TrueState[i]) / c.PriorSigma[i], 3);
        report.AddObservation("M5-06 잡음 실행 k = 0: 사전 오차 g = (" + prior + "), EKF 계산 시간 " + Fix(noisy0Seconds, 2) + " s, NEES " + Fix(Nees(r), 3) + ".");

        // 그림용: 갱신마다의 NIS
        for (int e = 0; e < epochSteps.Length; e++) report.AddSeriesPoint("M5 nis", "k0", epochSteps[e] * Step, r.Nis[e]);
        AssertRowsPass(start);
    }

    // ───────────────────────── M5-07 ─────────────────────────
    [Test]
    public void M5_07_NisSumChiSquare()
    {
        int start = report.Rows.Count;
        KalmanFilterResult r = Noisy0().Ekf;
        int dof = 3 * epochSteps.Length;
        report.Add("M5-07", "잡음 실행 k = 0 의 NIS 합 (갱신 " + r.UpdateCount + "회, 자유도 " + dof + ")", "통계",
                   "χ²(" + dof + ") 99.73% 구간", Fix(r.NisSum, 4) + " (평균 " + Fix(r.NisSum / epochSteps.Length, 4) + ")",
                   "[" + Fix(M5ReferenceData.NisSumLower, 4) + ", " + Fix(M5ReferenceData.NisSumUpper, 4) + "]",
                   !r.Diverged && r.NisSum >= M5ReferenceData.NisSumLower && r.NisSum <= M5ReferenceData.NisSumUpper);

        report.AddObservation("O-3 잡음 실행 k = 0 의 통과별 평균 NIS: " + DescribePassNis(r) + ".");
        AssertRowsPass(start);
    }

    string DescribePassNis(KalmanFilterResult r)
    {
        string text = "";
        int first = 0;
        for (int e = 1; e <= epochSteps.Length; e++)
        {
            if (e < epochSteps.Length && epochSteps[e] == epochSteps[e - 1] + 1) continue;
            double sum = 0.0;
            for (int i = first; i < e; i++) sum += r.Nis[i];
            if (text.Length > 0) text += ", ";
            text += Num(epochSteps[first] * Step, 6) + "~" + Num(epochSteps[e - 1] * Step, 6) + " s " + Fix(sum / (e - first), 3) + " (" + (e - first) + "회)";
            first = e;
        }
        return text;
    }

    // ───────────────────────── M5-08 ─────────────────────────
    [Test]
    public void M5_08_MonteCarloNees()
    {
        int start = report.Rows.Count;
        MonteCarloSummary s = MonteCarlo();
        report.Add("M5-08", "몬테카를로 t_f 평균 NEES (N = " + s.Runs + ", k = 0~" + (s.Runs - 1) + ")", "통계",
                   "χ²(600)/100 99.73% 구간 (기대 6)", Fix(s.NeesMean, 4) + (s.Diverged > 0 ? " / 발산 " + s.Diverged + "회" : ""),
                   "[" + Fix(M5ReferenceData.NeesMeanLower, 4) + ", " + Fix(M5ReferenceData.NeesMeanUpper, 4) + "]",
                   s.Diverged == 0 && s.NeesMean >= M5ReferenceData.NeesMeanLower && s.NeesMean <= M5ReferenceData.NeesMeanUpper);
        string variances = "";
        for (int i = 0; i < 6; i++) variances += (i > 0 ? ", " : "") + StateName(i) + " " + Fix(s.NormSquareSum[i] / s.Runs, 3);
        report.AddObservation("M5-08 몬테카를로 " + s.Runs + "회: 계산 시간 " + Fix(s.Seconds, 1) + " s, NEES > " + Fix(NeesSingle9973, 3) + " 인 실행 "
            + s.OutsideNees + "회 (기대 0.27회). 정규화 오차 (x̂ᵢ − xᵢ)/√Pᵢᵢ 의 성분별 평균 제곱(기대 1): " + variances + ".");
        AssertRowsPass(start);
    }

    // ───────────────────────── M5-09 ─────────────────────────
    [Test]
    public void M5_09_MonteCarloNis()
    {
        int start = report.Rows.Count;
        MonteCarloSummary s = MonteCarlo();
        report.Add("M5-09", "몬테카를로 모든 갱신의 평균 NIS (" + s.Runs + "회 × " + epochSteps.Length + "갱신)", "통계",
                   "χ²(39600)/13200 99.73% 구간 (기대 3)", Fix(s.NisMean, 6),
                   "[" + Fix(M5ReferenceData.NisMeanLower, 6) + ", " + Fix(M5ReferenceData.NisMeanUpper, 6) + "]",
                   s.Diverged == 0 && s.NisMean >= M5ReferenceData.NisMeanLower && s.NisMean <= M5ReferenceData.NisMeanUpper);
        AssertRowsPass(start);
    }

    // ───────────────────────── M5-10 ─────────────────────────
    [Test]
    public void M5_10_Reproducible()
    {
        int start = report.Rows.Count;
        KalmanFilterResult first = Noisy0().Ekf;
        KalmanFilterResult second = MakeCase(0, PriorScale, false).Ekf;
        int mismatches = 0;
        for (int i = 0; i < 6; i++)
        {
            if (!SameBits(first.State[i], second.State[i])) mismatches++;
            for (int j = 0; j < 6; j++)
                if (!SameBits(first.Covariance[i, j], second.Covariance[i, j])) mismatches++;
        }
        if (!SameBits(first.NisSum, second.NisSum)) mismatches++;
        report.Add("M5-10", "같은 시드(k = 0)로 두 번 실행: x̂ 6 + P 36 + NIS 합 1 = 43개 값", "재현", "첫 실행",
                   "비트가 다른 값 " + mismatches + "개", "0개", mismatches == 0);
        AssertRowsPass(start);
    }

    // ───────────────────────── 관찰 O-1 ─────────────────────────
    [Test]
    public void M5_O1_PriorScaleObservation()
    {
        double[] scales = { 0.1, 1.0 };
        for (int si = 0; si < scales.Length; si++)
        {
            MonteCarloSummary s = RunMonteCarlo(scales[si]);
            report.AddObservation("O-1 P₀ 배율 " + Num(scales[si], 3) + " (σ_r = " + Num(scales[si] * 1000.0, 4) + " m, σ_v = " + Num(scales[si] * 100.0, 4)
                + " cm/s), N = " + s.Runs + ": 평균 NEES " + Num(s.NeesMean, 6) + ", 평균 NIS " + Num(s.NisMean, 6) + ", NEES > " + Fix(NeesSingle9973, 3)
                + " 인 실행 " + s.OutsideNees + "회, S 콜레스키 실패로 멈춘 실행 " + s.Diverged + "회 (평균에서 뺌), 계산 시간 " + Fix(s.Seconds, 1) + " s.");
            report.AddSeriesPoint("M5 o1 nees_mean", "scale", scales[si], s.NeesMean);
        }
    }

    // ───────────────────────── 실행 도움 함수 ─────────────────────────
    TrackCase NoiseFree()
    {
        if (noiseFree == null)
        {
            noiseFree = new TrackCase();
            noiseFree.Label = "잡음 0";
            noiseFree.Measurements = truthMeasurements;
            noiseFree.PriorState = M5ReferenceData.PriorState;
            noiseFree.PriorSigma = M5ReferenceData.PriorSigma;
            Complete(noiseFree, true);
        }
        return noiseFree;
    }

    TrackCase Noisy0()
    {
        if (noisy0 == null)
        {
            Stopwatch watch = Stopwatch.StartNew();
            noisy0 = MakeCase(0, PriorScale, false);
            noisy0Seconds = watch.Elapsed.TotalSeconds;
            Complete(noisy0, true);
        }
        return noisy0;
    }

    /// <summary>
    /// 실행 번호 k: 시드 20261216 + k 로 ① 사전 오차 g 6개 ② 관측 잡음(시각마다 ρ, Az, El) 을 뽑아 EKF 를 돌린다.
    /// x̄₀ = 참값 + σ ⊙ g, σ = scale × (1 km ×3, 1e-3 km/s ×3). full 이면 LKF·배치도 돌린다
    /// </summary>
    TrackCase MakeCase(int k, double scale, bool full)
    {
        GaussianRandom rng = new GaussianRandom(SeedBase + (ulong)k);
        TrackCase c = new TrackCase();
        c.Label = "잡음 실행 k = " + k;
        c.PriorSigma = new double[6];
        c.PriorState = new double[6];
        for (int i = 0; i < 6; i++)
        {
            c.PriorSigma[i] = i < 3 ? scale : scale * 1e-3;
            c.PriorState[i] = M4ReferenceData.TrueState[i] + c.PriorSigma[i] * rng.Next();
        }
        c.Measurements = new double[truthMeasurements.Length];
        for (int e = 0; e < epochSteps.Length; e++)
        {
            c.Measurements[3 * e] = truthMeasurements[3 * e] + SigmaRange * rng.Next();
            c.Measurements[3 * e + 1] = truthMeasurements[3 * e + 1] + sigmaAngle * rng.Next();
            c.Measurements[3 * e + 2] = truthMeasurements[3 * e + 2] + sigmaAngle * rng.Next();
        }
        c.Ekf = MakeFilter(c.Measurements, false).Run(c.PriorState, DiagonalCovariance(c.PriorSigma));
        if (full) Complete(c, false);
        return c;
    }

    /// <summary>EKF(없으면), LKF, 사전정보 포함 배치, 배치 해의 t_f 전파, 사전 상태의 Φ(t_f) 를 채운다</summary>
    void Complete(TrackCase c, bool withEkf)
    {
        double[,] p0 = DiagonalCovariance(c.PriorSigma);
        if (withEkf && c.Ekf == null) c.Ekf = MakeFilter(c.Measurements, false).Run(c.PriorState, p0);
        c.Lkf = MakeFilter(c.Measurements, true).Run(c.PriorState, p0);

        BatchOrbitDetermination batch = new BatchOrbitDetermination(NewPropagator(), model, Step, StepCount, epochSteps, c.Measurements, SigmaRange, sigmaAngle);
        batch.SetPrior(c.PriorState, c.PriorSigma);
        c.Batch = batch.Run(c.PriorState);

        double[] end = PropagateWithPhi(c.Batch.Estimate, null);
        double[] phiBatch = new double[36];
        PropagateWithPhi(c.Batch.Estimate, phiBatch);
        PropagateWithPhi(c.PriorState, c.PhiPrior);
        MapToEnd(phiBatch, null, c.Batch.Covariance, null, c.BatchCovAtEnd);
        for (int i = 0; i < 6; i++) c.BatchAtEnd[i] = end[i];
    }

    MonteCarloSummary MonteCarlo()
    {
        if (monteCarlo == null) monteCarlo = RunMonteCarlo(PriorScale);
        return monteCarlo;
    }

    MonteCarloSummary RunMonteCarlo(double scale)
    {
        MonteCarloSummary s = new MonteCarloSummary();
        s.Runs = M5ReferenceData.MonteCarloRuns;
        Stopwatch watch = Stopwatch.StartNew();
        double neesSum = 0.0, nisSum = 0.0;
        int valid = 0, nisCount = 0;
        string series = "scale" + Num(scale, 3);
        for (int k = 0; k < s.Runs; k++)
        {
            KalmanFilterResult r = MakeCase(k, scale, false).Ekf;
            nisSum += r.NisSum;
            nisCount += r.UpdateCount;
            if (r.Diverged)
            {
                s.Diverged++;
                continue;
            }
            double nees = Nees(r);
            if (double.IsNaN(nees))
            {
                s.Diverged++;
                continue;
            }
            neesSum += nees;
            valid++;
            if (nees > NeesSingle9973) s.OutsideNees++;
            report.AddSeriesPoint("M5 mc nees", series, k, nees);
            report.AddSeriesPoint("M5 mc nis_sum", series, k, r.NisSum);
            for (int i = 0; i < 6; i++)
            {
                double z = (r.State[i] - truthFinal[i]) / Math.Sqrt(r.Covariance[i, i]);
                s.NormSquareSum[i] += z * z;
            }
        }
        s.NeesMean = valid > 0 ? neesSum / valid : double.NaN;
        s.NisMean = nisCount > 0 ? nisSum / nisCount : double.NaN;
        s.Seconds = watch.Elapsed.TotalSeconds;
        return s;
    }

    /// <summary>NEES ε = eᵀ P⁻¹ e, e = x̂(t_f) − 참값(t_f). P 가 양의 정부호가 아니면 NaN</summary>
    double Nees(KalmanFilterResult r)
    {
        double[,] inverse = new double[6, 6];
        if (!NormalEquations.CholeskyInverse(r.Covariance, 6, inverse)) return double.NaN;
        double[] e = new double[6];
        for (int i = 0; i < 6; i++) e[i] = r.State[i] - truthFinal[i];
        double sum = 0.0;
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) sum += e[i] * inverse[i, j] * e[j];
        return sum;
    }

    OrbitKalmanFilter MakeFilter(double[] measurements, bool linearized)
    {
        // 적분기는 작업 배열을 품고 있어 실행마다 새로 만든다
        OrbitKalmanFilter f = new OrbitKalmanFilter(NewPropagator(), model, Step, StepCount, epochSteps, measurements, SigmaRange, sigmaAngle);
        f.Linearized = linearized;
        return f;
    }

    static VariationalPropagator NewPropagator()
    {
        return new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
    }

    /// <summary>x0 에서 t_f 까지 상태와 Φ 를 한 번에 적분한다. phiOut 이 null 이 아니면 Φ(t_f) 를 행 우선으로 쓴다</summary>
    static double[] PropagateWithPhi(double[] x0, double[] phiOut)
    {
        VariationalPropagator p = NewPropagator();
        double[] s = VariationalPropagator.InitialAugmentedState(x0);
        for (int k = 0; k < StepCount; k++) p.Step(s, Step);
        if (phiOut != null)
            for (int i = 0; i < 6; i++)
                for (int j = 0; j < 6; j++) phiOut[6 * i + j] = VariationalPropagator.Phi(s, i, j);
        return s;
    }

    /// <summary>Φ (행 우선) 로 벡터 v → Φ v, 공분산 P → Φ P Φᵀ. v·vOut 이 null 이면 벡터는 건너뛴다</summary>
    static void MapToEnd(double[] phi, double[] v, double[,] p, double[] vOut, double[,] pOut)
    {
        if (v != null)
        {
            for (int i = 0; i < 6; i++)
            {
                double sum = 0.0;
                for (int j = 0; j < 6; j++) sum += phi[6 * i + j] * v[j];
                vOut[i] = sum;
            }
        }
        double[,] temp = new double[6, 6];
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < 6; k++) sum += phi[6 * i + k] * p[k, j];
                temp[i, j] = sum;
            }
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < 6; k++) sum += temp[i, k] * phi[6 * j + k];
                pOut[i, j] = sum;
            }
    }

    static double[,] DiagonalCovariance(double[] sigma)
    {
        double[,] p = new double[6, 6];
        for (int i = 0; i < 6; i++) p[i, i] = sigma[i] * sigma[i];
        return p;
    }

    /// <summary>max |Pᵢⱼ − 기준ᵢⱼ| / √(기준ᵢᵢ 기준ⱼⱼ). 기준은 6×6 행 우선</summary>
    static double CovarianceGap(double[,] got, double[] want)
    {
        double worst = 0.0;
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++)
            {
                double scale = Math.Sqrt(want[7 * i] * want[7 * j]);
                worst = Math.Max(worst, Math.Abs(got[i, j] - want[6 * i + j]) / scale);
            }
        }
        return worst;
    }

    static double[] Flatten(double[,] m)
    {
        double[] a = new double[36];
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) a[6 * i + j] = m[i, j];
        return a;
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
        string[] names = { "x", "y", "z", "vx", "vy", "vz" };
        return names[i];
    }

    static string Unit(int i)
    {
        return i < 3 ? "km" : "km/s";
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
