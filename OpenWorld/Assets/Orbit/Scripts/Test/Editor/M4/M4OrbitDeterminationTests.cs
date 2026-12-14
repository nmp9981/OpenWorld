using System;
using System.Diagnostics;
using System.Globalization;
using NUnit.Framework;

/// <summary>
/// M4 최소제곱 궤도결정 검증. 기준값·허용오차는 docs/m4-answer-key.md 5장을 따른다.
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M4_<시각>.md, .csv, _series.csv
/// System.Math 는 기준값 쪽 계산(각도 환산, 차이의 로그)에만 쓴다 (Q-02).
/// 통계 시험(M4-06~08)의 시드는 정답지 1.4절에 고정돼 있다. 실패해도 시드를 바꾸지 않는다.
/// </summary>
[TestFixture]
public class M4OrbitDeterminationTests
{
    // ── 판정 기준 (정답지 5장) ──
    const double TolLineFitRel = 1e-12;        // M4-01
    const double TolEstimatePosKm = 1e-6;      // M4-02 ① 위치 ‖·‖ (1 mm)
    const double TolEstimateVelKmS = 1e-9;     // M4-02 ① 속도 ‖·‖ (1 µm/s)
    const double TolCovarianceNorm = 1e-8;     // M4-02 ② |ΔPᵢⱼ| / √(PᵢᵢPⱼⱼ)
    const double TolPartialRowRel = 1e-13;     // M4-03 ①
    const double TolDiffOrder = 0.15;          // M4-03 ②, M4-04 ③ (log₂ 오차 비 = 2 ± 0.15)
    const double TolGradientRel = 1e-13;       // M4-04 ①
    const double TolFinalPosKm = 1e-7;         // M4-04 ②
    const double TolFinalVelKmS = 1e-10;       // M4-04 ②
    const double TolPhiColumnRel = 1e-10;      // M4-04 ②
    const double TolDetPhi = 1e-8;             // M4-05
    const double SigmaBound = 3.0;             // M4-06 (3√Pᵢᵢ)
    const double TolSymmetry = 1e-12;          // M4-10

    const double Deg = Math.PI / 180.0;

    // ── 쌍둥이 실험 조건 (정답지 1.2절) ──
    const double Step = 10.0;                  // 적분 스텝 = 관측 간격 [s] (Q-42)
    const int StepCount = 8640;                // 86400 s
    const double MaskDeg = 10.0;               // 고각 문턱 [°]
    const double SigmaRange = 0.010;           // ρ 잡음 σ [km]
    const double SigmaAngleDeg = 0.01;         // Az·El 잡음 σ [°]
    const ulong SeedBase = 20261213UL;         // 시드 = SeedBase + k (정답지 1.4절)

    // M4-03 ②, M4-04 ③ 차분 간격 (정답지 5장)
    const double PartialDiffStep1 = 1.0;       // km
    const double PartialDiffStep2 = 0.5;
    const double PhiDiffPos = 1.0;             // km
    const double PhiDiffVel = 1e-3;            // km/s (1 m/s)

    // M4-12
    const int NormalSampleCount = 1000000;

    VerificationReport report;
    RangeAzElModel model;
    VariationalPropagator propagatorJ2;
    double sigmaAngle;

    // 참값 궤적에서 한 번 만들어 두는 값
    int[] epochSteps;
    double[] truthMeasurements;
    double[] truthFinal;          // t = 86400 s 의 확장 상태 (2체 + J2)

    // 여러 시험이 같이 쓰는 실행 결과 (처음 쓸 때 계산)
    BatchResult noiseFreeRun;
    BatchResult noisyRun0;
    double noisyRun0Seconds;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M4", "최소제곱 궤도결정");
        report.AddRunInfo("상수 세트", "μ = 398600.4418 km³/s², Rₑ = 6378.1363 km, J2 = 1.08262668e-3. 지상국 WGS84. ωₑ = 7.292115146706979e-5 rad/s");
        report.AddRunInfo("쌍둥이 실험", "참값 ORB-A(원궤도 400 km, i 51.6°, Ω 30°, 승교점 출발), 2체 + J2. 추정도 같은 모델·같은 적분기");
        report.AddRunInfo("적분", "RK4 dt = 10 s 고정, 상태 6 + Φ 36 함께 적분 (VariationalPropagator)");
        report.AddRunInfo("관측", "지상국 φ 36°, λ 127°, h 0. ρ·Az·El, 10 s 간격 중 참값 고각 > 10° 인 시각. σ: ρ 10 m, 각 0.01°");
        report.AddRunInfo("추정", "가우스-뉴턴, 콜레스키. 멈춤 |Δxᵢ| < 1e-5 √Pᵢᵢ (모든 성분), 최대 20회. 초기값 = 참값 + (1, −1, 1) km, (1, −1, 1) m/s");
        report.AddRunInfo("난수", "GaussianRandom(Box–Muller) ← RandomD(PCG32) 시드 20261213 + k. 관측 시각 순서, 시각마다 ρ, Az, El");
        report.AddRunInfo("기준값", "docs/m4-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M4/M4ReferenceData.cs (자동 생성)");

        GroundStation station = new GroundStation(new Geodetic(36.0 * Deg, 127.0 * Deg, 0.0));
        model = new RangeAzElModel(station, EarthConstants.RotationRate);
        propagatorJ2 = new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
        sigmaAngle = SigmaAngleDeg * Deg;

        BuildTruth();
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        UnityEngine.Debug.Log("M4 결과 파일: " + path);
    }

    /// <summary>참값 궤적을 한 번 적분해 관측 시각(고각 > 10°), 잡음 없는 관측값, 1일 끝 상태와 Φ 를 만든다</summary>
    void BuildTruth()
    {
        int[] stepsBuffer = new int[StepCount + 1];
        double[] valuesBuffer = new double[3 * (StepCount + 1)];
        double[] y = new double[3];
        int count = 0;
        double closestToMaskDeg = double.MaxValue;

        double[] s = VariationalPropagator.InitialAugmentedState(M4ReferenceData.TrueState);
        for (int k = 0; k <= StepCount; k++)
        {
            Observation o = model.Predict(k * Step, new Vector3D(s[0], s[1], s[2]), y);
            double elDeg = o.Elevation / Deg;
            if (Math.Abs(elDeg - MaskDeg) < closestToMaskDeg) closestToMaskDeg = Math.Abs(elDeg - MaskDeg);
            if (elDeg > MaskDeg)
            {
                stepsBuffer[count] = k;
                valuesBuffer[3 * count] = y[0];
                valuesBuffer[3 * count + 1] = y[1];
                valuesBuffer[3 * count + 2] = y[2];
                count++;
            }
            if (k < StepCount) propagatorJ2.Step(s, Step);
        }

        epochSteps = new int[count];
        truthMeasurements = new double[3 * count];
        Array.Copy(stepsBuffer, epochSteps, count);
        Array.Copy(valuesBuffer, truthMeasurements, 3 * count);
        truthFinal = s;

        report.AddObservation("관측 시각: " + count + "개 (정답지 표 5 는 " + M4ReferenceData.EpochCount + "개). 고각 문턱과 가장 가까운 시각의 차이 "
            + Fix(closestToMaskDeg, 4) + "° (정답지 0.015°). 통과 구간: " + DescribePasses() + ".");
    }

    string DescribePasses()
    {
        string text = "";
        int start = epochSteps[0];
        int prev = epochSteps[0];
        int n = 1;
        for (int i = 1; i <= epochSteps.Length; i++)
        {
            if (i < epochSteps.Length && epochSteps[i] == prev + 1)
            {
                prev = epochSteps[i];
                n++;
                continue;
            }
            if (text.Length > 0) text += ", ";
            text += Num(start * Step, 6) + "~" + Num(prev * Step, 6) + " s (" + n + "개)";
            if (i < epochSteps.Length)
            {
                start = epochSteps[i];
                prev = start;
                n = 1;
            }
        }
        return text;
    }

    // ───────────────────────── M4-01 ─────────────────────────
    [Test]
    public void M4_01_WeightedLineFit()
    {
        int start = report.Rows.Count;
        AddLineFitRows("① 가중치 (1, 1, 1)", new double[] { 1.0, 1.0, 1.0 },
                       M4ReferenceData.Fit1A, M4ReferenceData.Fit1B, M4ReferenceData.Fit1J,
                       M4ReferenceData.Fit1P11, M4ReferenceData.Fit1P12, M4ReferenceData.Fit1P22);
        AddLineFitRows("② 가중치 (1, 1, 4)", new double[] { 1.0, 1.0, 4.0 },
                       M4ReferenceData.Fit2A, M4ReferenceData.Fit2B, M4ReferenceData.Fit2J,
                       M4ReferenceData.Fit2P11, M4ReferenceData.Fit2P12, M4ReferenceData.Fit2P22);
        AssertRowsPass(start);
    }

    /// <summary>
    /// 궤도결정과 같은 NormalEquations 로 y = a + bx 를 맞춘다. 관측식이 선형이므로 x₀ = 0 에서 한 번 풀면 끝난다.
    /// h = (1, x), 잔차 = y − 0 = y.
    /// </summary>
    void AddLineFitRows(string label, double[] w, double wantA, double wantB, double wantJ,
                        double wantP11, double wantP12, double wantP22)
    {
        double[] xs = { 0.0, 1.0, 2.0 };
        double[] ys = { 1.0, 3.0, 4.0 };
        NormalEquations ne = new NormalEquations(2);
        for (int i = 0; i < 3; i++) ne.Add(new double[] { 1.0, xs[i] }, ys[i], w[i]);

        double[] ab = new double[2];
        double[,] p = new double[2, 2];
        bool ok = ne.Solve(ab, p);

        double cost = 0.0;
        for (int i = 0; i < 3; i++)
        {
            double res = ys[i] - ab[0] - ab[1] * xs[i];
            cost += w[i] * res * res;
        }

        double[] got = { ab[0], ab[1], cost, p[0, 0], p[0, 1], p[1, 1] };
        double[] want = { wantA, wantB, wantJ, wantP11, wantP12, wantP22 };
        string[] names = { "a", "b", "J", "P₁₁", "P₁₂", "P₂₂" };
        double worst = 0.0;
        string detail = "";
        for (int i = 0; i < got.Length; i++)
        {
            double rel = Math.Abs(got[i] - want[i]) / Math.Abs(want[i]);
            if (rel > worst) worst = rel;
            detail += (i > 0 ? ", " : "") + names[i] + " " + Num(got[i], 15);
        }
        // 대칭 확인: P₂₁ 도 P₁₂ 와 같아야 한다
        bool symmetric = p[1, 0] == p[0, 1];
        report.Add("M4-01", "직선 맞춤 " + label + ": a, b, J, P (NormalEquations)", "기준",
                   "a " + Num(wantA, 15) + ", b " + Num(wantB, 15) + ", J " + Num(wantJ, 15),
                   detail + " / 최대 상대 차이 " + Sci(worst) + (symmetric ? "" : " / P 비대칭") + (ok ? "" : " / 콜레스키 실패"),
                   "상대 " + Sci(TolLineFitRel), ok && symmetric && worst <= TolLineFitRel);
    }

    // ───────────────────────── M4-02 ─────────────────────────
    [Test]
    public void M4_02_NoiseFreeRecovery()
    {
        int start = report.Rows.Count;
        BatchResult r = NoiseFreeRun();
        double[] truth = M4ReferenceData.TrueState;

        double posErr = Norm3(r.Estimate, truth, 0);
        double velErr = Norm3(r.Estimate, truth, 3);
        report.Add("M4-02", "잡음 0 쌍둥이 실험: 위치 ‖x̂ − 참값‖ (" + r.Iterations + "회 반복)", "기준", "표 2 참값",
                   Sci(posErr) + " km", Sci(TolEstimatePosKm) + " km", r.Converged && posErr <= TolEstimatePosKm);
        report.Add("M4-02", "잡음 0 쌍둥이 실험: 속도 ‖v̂ − 참값‖", "기준", "표 2 참값",
                   Sci(velErr) + " km/s", Sci(TolEstimateVelKmS) + " km/s", r.Converged && velErr <= TolEstimateVelKmS);

        double worst = 0.0;
        int wi = 0, wj = 0;
        double[] want = M4ReferenceData.TruthCovariance;
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++)
            {
                double scale = Math.Sqrt(want[6 * i + i] * want[6 * j + j]);
                double d = Math.Abs(r.Covariance[i, j] - want[6 * i + j]) / scale;
                if (d > worst) { worst = d; wi = i; wj = j; }
            }
        }
        report.Add("M4-02", "같은 실행의 공분산 P vs 표 7 (36성분)", "기준", "표 7 (45자리)",
                   "최대 |ΔPᵢⱼ|/√(PᵢᵢPⱼⱼ) " + Sci(worst) + " (" + StateName(wi) + ", " + StateName(wj) + ")",
                   Sci(TolCovarianceNorm), worst <= TolCovarianceNorm);

        string sigmas = "";
        for (int i = 0; i < 6; i++) sigmas += (i > 0 ? ", " : "") + StateName(i) + " " + Num(Math.Sqrt(r.Covariance[i, i]), 10);
        report.AddObservation("M4-02 잡음 0 실행의 √Pᵢᵢ: " + sigmas + " (km, km/s). 반복마다 J: " + JoinHistory(r.CostHistory)
            + ". 반복마다 max|Δxᵢ|/√Pᵢᵢ: " + JoinHistory(r.StepRatioHistory) + ".");
        AssertRowsPass(start);
    }

    // ───────────────────────── M4-03 ─────────────────────────
    [Test]
    public void M4_03_ObservationPartials()
    {
        int start = report.Rows.Count;
        double t = M4ReferenceData.CaseTime;
        Vector3D r = Vec(M4ReferenceData.CaseInertialPosition, 0);
        double[] y = new double[3];
        double[,] hIn = new double[3, 3];
        double[,] hEcef = new double[3, 3];
        model.PredictWithPartials(t, r, y, hIn, hEcef);

        string[] rows = { "ρ", "Az", "El" };
        for (int i = 0; i < 3; i++)
        {
            double rel = RowRelativeDifference(hIn, M4ReferenceData.PartialInertial, i);
            report.Add("M4-03", "CASE-1 ∂" + rows[i] + "/∂r_관성 (t = 13150 s)", "기준",
                       "(" + Num(M4ReferenceData.PartialInertial[3 * i], 15) + ", " + Num(M4ReferenceData.PartialInertial[3 * i + 1], 15)
                       + ", " + Num(M4ReferenceData.PartialInertial[3 * i + 2], 15) + ")",
                       "(" + Num(hIn[i, 0], 15) + ", " + Num(hIn[i, 1], 15) + ", " + Num(hIn[i, 2], 15) + "), 행 상대 " + Sci(rel),
                       Sci(TolPartialRowRel), rel <= TolPartialRowRel);
        }
        double ecefWorst = 0.0;
        for (int i = 0; i < 3; i++) ecefWorst = Math.Max(ecefWorst, RowRelativeDifference(hEcef, M4ReferenceData.PartialEcef, i));
        Vector3D rE = model.EcefPosition(t, r);
        double ecefPosErr = (rE - Vec(M4ReferenceData.CaseEcefPosition, 0)).Magnitude();
        report.AddObservation("M4-03 판정 밖 기록: ∂/∂r_ECEF (식 (2.9)) 행 상대 차이 최대 " + Sci(ecefWorst)
            + ". CASE-1 관성 위치를 R3(ωₑt) 로 옮긴 ECEF 위치와 기준값 차이 " + Sci(ecefPosErr) + " km.");

        // ② 중심차분 차수: 관성 위치를 축마다 ±h 옮겨 관측을 다시 계산
        double e1 = PartialDifferenceError(t, r, hIn, PartialDiffStep1);
        double e2 = PartialDifferenceError(t, r, hIn, PartialDiffStep2);
        double order = Math.Log(e1 / e2, 2.0);
        report.Add("M4-03", "CASE-1 해석 H vs 위치 중심차분 차수 (h = 1, 0.5 km)", "성질", "이론 2",
                   "log₂ 오차 비 " + Fix(order, 4) + " / 행 상대 오차 " + Sci(e1) + ", " + Sci(e2),
                   "±" + Fix(TolDiffOrder, 2), Math.Abs(order - 2.0) <= TolDiffOrder);
        AssertRowsPass(start);
    }

    /// <summary>행 i 의 최대 성분 차이 / 기준 행의 최대 성분 크기</summary>
    static double RowRelativeDifference(double[,] got, double[] want, int i)
    {
        double diff = 0.0, scale = 0.0;
        for (int j = 0; j < 3; j++)
        {
            diff = Math.Max(diff, Math.Abs(got[i, j] - want[3 * i + j]));
            scale = Math.Max(scale, Math.Abs(want[3 * i + j]));
        }
        return diff / scale;
    }

    /// <summary>중심차분 H 와 해석 H 의 차이. 행마다 (최대 성분 차이 / 해석 행 크기) 를 구해 가장 큰 값</summary>
    double PartialDifferenceError(double t, Vector3D r, double[,] analytic, double h)
    {
        double[] yPlus = new double[3];
        double[] yMinus = new double[3];
        double[,] numeric = new double[3, 3];
        for (int j = 0; j < 3; j++)
        {
            Vector3D d = new Vector3D(j == 0 ? h : 0.0, j == 1 ? h : 0.0, j == 2 ? h : 0.0);
            model.Predict(t, r + d, yPlus);
            model.Predict(t, r - d, yMinus);
            for (int i = 0; i < 3; i++)
            {
                double diff = yPlus[i] - yMinus[i];
                if (i == 1) diff = WrapToPi(diff);   // 방위각 차분은 감싸서 계산 (정답지 5장)
                numeric[i, j] = diff / (2.0 * h);
            }
        }
        double worst = 0.0;
        for (int i = 0; i < 3; i++)
        {
            double diff = 0.0, scale = 0.0;
            for (int j = 0; j < 3; j++)
            {
                diff = Math.Max(diff, Math.Abs(numeric[i, j] - analytic[i, j]));
                scale = Math.Max(scale, Math.Abs(analytic[i, j]));
            }
            worst = Math.Max(worst, diff / scale);
        }
        return worst;
    }

    // ───────────────────────── M4-04 ─────────────────────────
    [Test]
    public void M4_04_GradientAndTransitionMatrix()
    {
        int start = report.Rows.Count;

        // ① 기울기
        Vector3D point = Vec(M4ReferenceData.GradPoint, 0);
        AddGradientRow("2체 + J2", point, EarthConstants.J2, M4ReferenceData.GradJ2);
        AddGradientRow("2체만", point, 0.0, M4ReferenceData.GradTwoBody);
        Vector3D a = GravityGradient.Acceleration(point, EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
        Vector3D aWant = Vec(M4ReferenceData.AccelAtGradPoint, 0);
        report.AddObservation("M4-04 판정 밖 기록: 같은 점의 가속도(2체 + J2) 차이 " + Sci((a - aWant).Magnitude())
            + " km/s² (크기 " + Sci(aWant.Magnitude()) + ").");

        // ② t = 86400 s 상태와 Φ (BuildTruth 에서 적분한 값)
        double posErr = Norm3(truthFinal, M4ReferenceData.FinalState, 0);
        double velErr = Norm3(truthFinal, M4ReferenceData.FinalState, 3);
        report.Add("M4-04", "t = 86400 s 위치 (RK4 dt 10 s, 8640 스텝)", "기준", "표 6", Sci(posErr) + " km",
                   Sci(TolFinalPosKm) + " km", posErr <= TolFinalPosKm);
        report.Add("M4-04", "t = 86400 s 속도", "기준", "표 6", Sci(velErr) + " km/s",
                   Sci(TolFinalVelKmS) + " km/s", velErr <= TolFinalVelKmS);

        double worstCol = 0.0;
        int worstColIndex = 0;
        for (int j = 0; j < 6; j++)
        {
            double diff = 0.0, scale = 0.0;
            for (int i = 0; i < 6; i++)
            {
                double want = M4ReferenceData.FinalPhi[6 * i + j];
                diff = Math.Max(diff, Math.Abs(VariationalPropagator.Phi(truthFinal, i, j) - want));
                scale = Math.Max(scale, Math.Abs(want));
            }
            if (diff / scale > worstCol) { worstCol = diff / scale; worstColIndex = j; }
        }
        report.Add("M4-04", "Φ(86400) 36성분 (열별 최대 차이 / 열 크기)", "기준", "표 6",
                   "최대 " + Sci(worstCol) + " (열 " + StateName(worstColIndex) + "₀)", Sci(TolPhiColumnRel), worstCol <= TolPhiColumnRel);

        // ③ Φ vs 초기 상태 중심차분
        double e1 = PhiDifferenceError(1.0);
        double e2 = PhiDifferenceError(0.5);
        double order = Math.Log(e1 / e2, 2.0);
        report.Add("M4-04", "Φ(86400) vs 초기 상태 중심차분 차수 (섭동 1 km·1 m/s 와 절반)", "성질", "이론 2",
                   "log₂ 오차 비 " + Fix(order, 4) + " / 열 상대 오차 " + Sci(e1) + ", " + Sci(e2),
                   "±" + Fix(TolDiffOrder, 2), Math.Abs(order - 2.0) <= TolDiffOrder);
        AssertRowsPass(start);
    }

    void AddGradientRow(string label, Vector3D point, double j2, double[] want)
    {
        double[,] g = new double[3, 3];
        GravityGradient.Gradient(point, EarthConstants.Mu, EarthConstants.Radius, j2, g);
        double diff = 0.0, scale = 0.0;
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                diff = Math.Max(diff, Math.Abs(g[i, j] - want[3 * i + j]));
                scale = Math.Max(scale, Math.Abs(want[3 * i + j]));
            }
        }
        double trace = g[0, 0] + g[1, 1] + g[2, 2];
        double asym = Math.Max(Math.Max(Math.Abs(g[0, 1] - g[1, 0]), Math.Abs(g[0, 2] - g[2, 0])), Math.Abs(g[1, 2] - g[2, 1]));
        report.Add("M4-04", "기울기 ∂a/∂r " + label + ", 점 (3000, −4000, 5000) km", "기준", "표 3",
                   "최대 차이 / 최대 성분 " + Sci(diff / scale) + " (대각합 " + Sci(trace) + ", 비대칭 " + Sci(asym) + " s⁻²)",
                   Sci(TolGradientRel), diff / scale <= TolGradientRel);
    }

    /// <summary>
    /// 초기 상태 성분 j 를 ±δⱼ 옮겨 86400 s 까지 적분하고 (x₊ − x₋)/(2δⱼ) 를 Φ 의 열 j 와 비교한다.
    /// δ = scale × (1 km, 1 m/s). 열마다 (최대 성분 차이 / Φ 열 크기) 를 구해 가장 큰 값
    /// </summary>
    double PhiDifferenceError(double scale)
    {
        double worst = 0.0;
        for (int j = 0; j < 6; j++)
        {
            double delta = scale * (j < 3 ? PhiDiffPos : PhiDiffVel);
            double[] plus = PropagateState(M4ReferenceData.TrueState, j, delta);
            double[] minus = PropagateState(M4ReferenceData.TrueState, j, -delta);
            double diff = 0.0, size = 0.0;
            for (int i = 0; i < 6; i++)
            {
                double numeric = (plus[i] - minus[i]) / (2.0 * delta);
                double phi = VariationalPropagator.Phi(truthFinal, i, j);
                diff = Math.Max(diff, Math.Abs(numeric - phi));
                size = Math.Max(size, Math.Abs(phi));
            }
            worst = Math.Max(worst, diff / size);
        }
        return worst;
    }

    double[] PropagateState(double[] x0, int index, double delta)
    {
        double[] start = new double[6];
        Array.Copy(x0, start, 6);
        start[index] += delta;
        double[] s = VariationalPropagator.InitialAugmentedState(start);
        for (int k = 0; k < StepCount; k++) propagatorJ2.Step(s, Step);
        return s;
    }

    // ───────────────────────── M4-05 ─────────────────────────
    [Test]
    public void M4_05_DeterminantOfPhi()
    {
        int start = report.Rows.Count;
        AddDeterminantRow("2체 + J2", truthFinal, M4ReferenceData.DetPhiMinusOneJ2);

        VariationalPropagator twoBody = new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, 0.0);
        double[] s = VariationalPropagator.InitialAugmentedState(M4ReferenceData.TrueState);
        for (int k = 0; k < StepCount; k++) twoBody.Step(s, Step);
        AddDeterminantRow("2체만", s, M4ReferenceData.DetPhiMinusOneTwoBody);
        AssertRowsPass(start);
    }

    void AddDeterminantRow(string label, double[] s, double reference)
    {
        double[,] phi = new double[6, 6];
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) phi[i, j] = VariationalPropagator.Phi(s, i, j);
        double detMinusOne = NormalEquations.Determinant(phi, 6) - 1.0;

        // 채점용: Φ 36성분을 그대로 남겨 45자리 Φ 와 비교할 수 있게 한다 (x = 6i + j, 행 우선)
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) report.AddSeriesPoint("M4 phi86400", label, 6 * i + j, phi[i, j]);
        report.Add("M4-05", "det Φ(86400) − 1, " + label, "성질", "0 (리우빌, 기준 계산 " + Sci(reference) + ")",
                   Sci(detMinusOne) + " (기준 계산과 차이 " + Sci(detMinusOne - reference) + ")",
                   Sci(TolDetPhi), Math.Abs(detMinusOne) <= TolDetPhi);
    }

    // ───────────────────────── M4-06 ─────────────────────────
    [Test]
    public void M4_06_NoisyEstimateWithinThreeSigma()
    {
        int start = report.Rows.Count;
        BatchResult r = NoisyRun0();
        for (int i = 0; i < 6; i++)
        {
            double err = r.Estimate[i] - M4ReferenceData.TrueState[i];
            double sigma = Math.Sqrt(r.Covariance[i, i]);
            report.Add("M4-06", "잡음 실행 k = 0: " + StateName(i) + " 추정 오차", "통계", "0 ± 3√Pᵢᵢ",
                       Sci(err) + " " + Unit(i) + " (" + Fix(err / sigma, 3) + "σ, √Pᵢᵢ = " + Sci(sigma) + ")",
                       "|오차| ≤ 3√Pᵢᵢ", r.Converged && Math.Abs(err) <= SigmaBound * sigma);
        }
        report.AddObservation("M4-06 잡음 실행 k = 0: " + r.Iterations + "회 반복, 계산 시간 " + Fix(noisyRun0Seconds, 2) + " s. 반복마다 J: "
            + JoinHistory(r.CostHistory) + ".");

        // 그림용: 마지막 반복의 정규화 잔차
        string[] kinds = { "range", "azimuth", "elevation" };
        for (int e = 0; e < epochSteps.Length; e++)
            for (int i = 0; i < 3; i++)
                report.AddSeriesPoint("M4 residual_norm " + kinds[i], "k0", epochSteps[e] * Step, r.NormalizedResiduals[3 * e + i]);
        AssertRowsPass(start);
    }

    // ───────────────────────── M4-07 ─────────────────────────
    [Test]
    public void M4_07_CostChiSquare()
    {
        int start = report.Rows.Count;
        BatchResult r = NoisyRun0();
        int dof = truthMeasurements.Length - 6;
        report.Add("M4-07", "잡음 실행 k = 0 의 J (자유도 " + dof + ")", "통계",
                   "χ²(" + dof + ") 99.73% 구간",
                   Fix(r.Cost, 4) + " (J/(m − n) = " + Fix(r.Cost / dof, 4) + ")",
                   "[" + Fix(M4ReferenceData.CostLower, 4) + ", " + Fix(M4ReferenceData.CostUpper, 4) + "]",
                   r.Cost >= M4ReferenceData.CostLower && r.Cost <= M4ReferenceData.CostUpper);
        AssertRowsPass(start);
    }

    // ───────────────────────── M4-08 ─────────────────────────
    [Test]
    public void M4_08_MonteCarloNees()
    {
        int start = report.Rows.Count;
        int runs = M4ReferenceData.MonteCarloRuns;
        double sum = 0.0;
        double costSum = 0.0;
        int notConverged = 0;
        int maxIterations = 0;
        int costNotDecreasing = 0;
        double[] normSquareSum = new double[6];
        Stopwatch watch = Stopwatch.StartNew();

        for (int k = 0; k < runs; k++)
        {
            BatchResult r = RunNoisy(k);
            double nees = Nees(r);
            sum += nees;
            costSum += r.Cost;
            if (!r.Converged) notConverged++;
            if (r.Iterations > maxIterations) maxIterations = r.Iterations;
            if (!StrictlyDecreasing(r)) costNotDecreasing++;
            report.AddSeriesPoint("M4 mc nees", "N100", k, nees);
            report.AddSeriesPoint("M4 mc cost", "N100", k, r.Cost);
            for (int i = 0; i < 6; i++)
            {
                double z = (r.Estimate[i] - M4ReferenceData.TrueState[i]) / Math.Sqrt(r.Covariance[i, i]);
                normSquareSum[i] += z * z;
                report.AddSeriesPoint("M4 mc norm_err " + StateName(i), "N100", k, z);
            }
        }
        watch.Stop();
        double mean = sum / runs;
        report.Add("M4-08", "몬테카를로 평균 NEES (N = " + runs + ", k = 0~" + (runs - 1) + ")", "통계",
                   "χ²(600)/100 99.73% 구간 (기대 6)", Fix(mean, 4),
                   "[" + Fix(M4ReferenceData.NeesMeanLower, 4) + ", " + Fix(M4ReferenceData.NeesMeanUpper, 4) + "]",
                   notConverged == 0 && mean >= M4ReferenceData.NeesMeanLower && mean <= M4ReferenceData.NeesMeanUpper);

        string variances = "";
        for (int i = 0; i < 6; i++) variances += (i > 0 ? ", " : "") + StateName(i) + " " + Fix(normSquareSum[i] / runs, 3);
        report.AddObservation("M4-08 몬테카를로 " + runs + "회: 계산 시간 " + Fix(watch.Elapsed.TotalSeconds, 1) + " s, 평균 J "
            + Fix(costSum / runs, 2) + " (기대 390), 수렴 실패 " + notConverged + "회, 최대 반복 " + maxIterations + "회, J 가 엄격히 감소하지 않은 실행 "
            + costNotDecreasing + "회. 정규화 오차 (x̂ᵢ − xᵢ)/√Pᵢᵢ 의 성분별 평균 제곱(기대 1): " + variances + ".");
        AssertRowsPass(start);
    }

    /// <summary>NEES ε = eᵀ P⁻¹ e = eᵀ N e, e = x̂ − x (N 은 P 를 만든 정규행렬)</summary>
    static double Nees(BatchResult r)
    {
        double[] e = new double[6];
        for (int i = 0; i < 6; i++) e[i] = r.Estimate[i] - M4ReferenceData.TrueState[i];
        double sum = 0.0;
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) sum += e[i] * r.Normal[i, j] * e[j];
        return sum;
    }

    // ───────────────────────── M4-09 ─────────────────────────
    [Test]
    public void M4_09_Convergence()
    {
        int start = report.Rows.Count;
        AddConvergenceRow("잡음 0", NoiseFreeRun());
        AddConvergenceRow("잡음 실행 k = 0", NoisyRun0());
        AssertRowsPass(start);
    }

    void AddConvergenceRow(string label, BatchResult r)
    {
        bool decreasing = StrictlyDecreasing(r);
        report.Add("M4-09", label + ": 20회 안에 멈춤, J 엄격히 감소", "성질", "수렴, J 감소",
                   r.Iterations + "회 " + (r.Converged ? "수렴" : "미수렴") + ", J " + JoinHistory(r.CostHistory)
                   + " / 비율 " + JoinHistory(r.StepRatioHistory),
                   "≤ 20회, 비율 < 1e-5", r.Converged && decreasing);
        for (int i = 0; i < r.CostHistory.Count; i++)
        {
            report.AddSeriesPoint("M4 iter cost", label, i + 1, r.CostHistory[i]);
            report.AddSeriesPoint("M4 iter step_ratio", label, i + 1, r.StepRatioHistory.Count > i ? r.StepRatioHistory[i] : double.NaN);
        }
    }

    static bool StrictlyDecreasing(BatchResult r)
    {
        for (int i = 1; i < r.CostHistory.Count; i++)
            if (!(r.CostHistory[i] < r.CostHistory[i - 1])) return false;
        return true;
    }

    // ───────────────────────── M4-10 ─────────────────────────
    [Test]
    public void M4_10_CovarianceSymmetricPositive()
    {
        int start = report.Rows.Count;
        AddCovarianceRow("잡음 0", NoiseFreeRun());
        AddCovarianceRow("잡음 실행 k = 0", NoisyRun0());
        AssertRowsPass(start);
    }

    void AddCovarianceRow(string label, BatchResult r)
    {
        double asym = 0.0, size = 0.0;
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++)
            {
                asym = Math.Max(asym, Math.Abs(r.Covariance[i, j] - r.Covariance[j, i]));
                size = Math.Max(size, Math.Abs(r.Covariance[i, j]));
            }
        }
        double[,] lower = new double[6, 6];
        bool positive = NormalEquations.Cholesky(r.Covariance, 6, lower);
        report.Add("M4-10", label + ": 최종 P 대칭, 콜레스키 성공", "성질", "대칭, 양의 정부호",
                   "max|P − Pᵀ|/max|P| " + Sci(asym / size) + ", 콜레스키 " + (positive ? "성공" : "실패"),
                   Sci(TolSymmetry) + ", 모든 피벗 > 0", positive && asym / size <= TolSymmetry);
    }

    // ───────────────────────── M4-11 ─────────────────────────
    [Test]
    public void M4_11_Reproducible()
    {
        int start = report.Rows.Count;
        BatchResult first = NoisyRun0();
        BatchResult second = RunNoisy(0);
        int mismatches = 0;
        for (int i = 0; i < 6; i++)
        {
            if (!SameBits(first.Estimate[i], second.Estimate[i])) mismatches++;
            for (int j = 0; j < 6; j++)
                if (!SameBits(first.Covariance[i, j], second.Covariance[i, j])) mismatches++;
        }
        if (!SameBits(first.Cost, second.Cost)) mismatches++;
        report.Add("M4-11", "같은 시드(k = 0)로 두 번 실행: x̂ 6 + P 36 + J 1 = 43개 값", "재현", "첫 실행",
                   "비트가 다른 값 " + mismatches + "개", "0개", mismatches == 0);
        AssertRowsPass(start);
    }

    static bool SameBits(double a, double b)
    {
        return BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }

    // ───────────────────────── M4-12 ─────────────────────────
    [Test]
    public void M4_12_GaussianGenerator()
    {
        int start = report.Rows.Count;
        GaussianRandom rng = new GaussianRandom(SeedBase);
        double[] z = new double[NormalSampleCount];
        double sum = 0.0;
        for (int i = 0; i < NormalSampleCount; i++)
        {
            z[i] = rng.Next();
            sum += z[i];
        }
        double mean = sum / NormalSampleCount;
        double sq = 0.0;
        for (int i = 0; i < NormalSampleCount; i++) sq += (z[i] - mean) * (z[i] - mean);
        double variance = sq / (NormalSampleCount - 1);

        double tolMean = 3.0 / Math.Sqrt(NormalSampleCount);
        double tolVar = 3.0 * Math.Sqrt(2.0 / NormalSampleCount);
        report.Add("M4-12", "정규 난수 10⁶개 평균 (시드 20261213)", "통계", "0", Sci(mean),
                   "|평균| ≤ " + Fix(tolMean, 5), Math.Abs(mean) <= tolMean);
        report.Add("M4-12", "정규 난수 10⁶개 분산", "통계", "1", Fix(variance, 6) + " (차이 " + Sci(variance - 1.0) + ")",
                   "|분산 − 1| ≤ " + Fix(tolVar, 5), Math.Abs(variance - 1.0) <= tolVar);

        // H-10 손계산 대조 (판정 밖): u₁ = 0.5, u₂ = 0.25 → z₀ = 0, z₁ = √(2 ln 2) = 1.177410
        double z0, z1;
        GaussianRandom.BoxMuller(0.5, 0.25, out z0, out z1);
        report.AddObservation("H-10 대조: BoxMuller(0.5, 0.25) = (" + Sci(z0) + ", " + Num(z1, 15) + "), 손계산 (0, 1.177410), √(2 ln 2) = "
            + Num(Math.Sqrt(2.0 * Math.Log(2.0)), 15) + ".");
        AssertRowsPass(start);
    }

    // ───────────────────────── 실행 도움 함수 ─────────────────────────
    BatchResult NoiseFreeRun()
    {
        if (noiseFreeRun == null)
        {
            noiseFreeRun = MakeEstimator(truthMeasurements).Run(M4ReferenceData.GuessState);
        }
        return noiseFreeRun;
    }

    BatchResult NoisyRun0()
    {
        if (noisyRun0 == null)
        {
            Stopwatch watch = Stopwatch.StartNew();
            noisyRun0 = RunNoisy(0);
            noisyRun0Seconds = watch.Elapsed.TotalSeconds;
        }
        return noisyRun0;
    }

    /// <summary>실행 번호 k: 시드 20261213 + k 로 잡음을 더한 관측으로 초기값에서 추정한다</summary>
    BatchResult RunNoisy(int k)
    {
        GaussianRandom rng = new GaussianRandom(SeedBase + (ulong)k);
        double[] z = new double[truthMeasurements.Length];
        for (int e = 0; e < epochSteps.Length; e++)
        {
            z[3 * e] = truthMeasurements[3 * e] + SigmaRange * rng.Next();
            z[3 * e + 1] = truthMeasurements[3 * e + 1] + sigmaAngle * rng.Next();
            z[3 * e + 2] = truthMeasurements[3 * e + 2] + sigmaAngle * rng.Next();
        }
        return MakeEstimator(z).Run(M4ReferenceData.GuessState);
    }

    BatchOrbitDetermination MakeEstimator(double[] measurements)
    {
        // 적분기는 작업 배열을 품고 있어 실행마다 새로 만든다
        VariationalPropagator p = new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
        return new BatchOrbitDetermination(p, model, Step, StepCount, epochSteps, measurements, SigmaRange, sigmaAngle);
    }

    // ───────────────────────── 기타 도움 함수 ─────────────────────────
    static Vector3D Vec(double[] a, int offset)
    {
        return new Vector3D(a[offset], a[offset + 1], a[offset + 2]);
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

    static string JoinHistory(System.Collections.Generic.List<double> values)
    {
        string text = "";
        for (int i = 0; i < values.Count; i++) text += (i > 0 ? " → " : "") + Sci(values[i]);
        return text;
    }

    /// <summary>각 차이를 (−π, π] 로 감싼다</summary>
    static double WrapToPi(double x)
    {
        double twoPi = 2.0 * Math.PI;
        return x - twoPi * Math.Floor((x + Math.PI) / twoPi);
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
