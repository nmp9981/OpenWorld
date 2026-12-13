using System;
using System.Collections.Generic;
using System.Globalization;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// M2 J2 섭동 검증. 기준값·허용오차는 docs/m2-answer-key.md 5장을 따른다.
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M2_<시각>.md, .csv
/// System.Math 는 기준값 계산(퍼텐셜 차분, 각도 환산)에만 쓴다 (Q-02).
/// </summary>
[TestFixture]
public class M2J2Tests
{
    // ── 판정 기준 (정답지 5장) ──
    const double TolAccelRel = 1e-14;          // M2-01
    const double TolGradientOrder = 0.15;      // M2-02 (log₂ 오차 비 = 2 ± 0.15)
    const double TolSymmetryRel = 1e-15;       // M2-03
    const double TolTheoryFuncRel = 1e-12;     // M2-04
    const double TolRaanRateRel = 3e-3;        // M2-05 Ω̇ (Q-20)
    const double TolArgpRateRel = 5e-3;        // M2-05 ω̇ (Q-20)
    const double TolStepConvRel = 1e-6;        // M2-06
    const double TolSsoIncDeg = 1e-10;         // M2-07
    const double TolSsoRateRel = 5e-3;         // M2-08 (Q-22)
    const double TolCritIncRad = 1e-12;        // M2-09
    const double TolCritRatio = 1e-3;          // M2-10 (Q-23)
    const double TolInvariantRel = 1e-10;      // M2-11, M2-12 (Q-13)

    const double Deg = Math.PI / 180.0;
    const double Day = 86400.0;
    const double PerDay = Day / Deg;           // rad/s → °/일

    // ── 받아쓰기 단계 측정으로 정한 설정 ──
    // 영년율: RK4 dt = 5 s, 비교용 dt/2 = 2.5 s.
    //   dt = 10 s 는 ORB-B ω̇ 의 dt/2 대비 차이가 1.03e-6 으로 M2-06 기준을 넘음 (5 s 는 약 6e-8 예상, 4차 수렴).
    const double RateStep = 5.0;
    // 보존량·J2=0 비교: M1 과 같은 RK4 dt = 3 s, 출력 간격 60 s.
    static readonly PropagatorSettings Rk4Setting = new PropagatorSettings
    {
        Kind = IntegratorKind.RK4, Step = 3.0, OutputInterval = 60.0
    };

    // M2-02 차분 간격 [km] (정답지 5장)
    const double GradStep1 = 10.0;
    const double GradStep2 = 5.0;

    static readonly Vector3D PolarAxis = new Vector3D(0, 0, 1);
    static readonly J2Force Force = new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);

    VerificationReport report;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M2", "J2 섭동");
        report.AddRunInfo("상수 세트", "μ = 398600.4418 km³/s², Rₑ = 6378.1363 km, J2 = 1.08262668e-3 (EGM2008 계열), 극축 k = GCRS z");
        report.AddRunInfo("기준 궤도", "ORB-A·B·C (M1 과 같음), SSO-700 (a = 7078.1363 km, e = 0, Ω = 30°), CRIT-B (ORB-B 에서 i 만 i_c, i_c ± 1°)");
        report.AddRunInfo("영년율 추출", "RK4 dt = 5 s (M2-06 비교 2.5 s), 10일 (ORB-C 20일), 승교점 뉴턴 반복(|z| < 1e-9 km), 선형 최소제곱 기울기");
        report.AddRunInfo("보존량·J2=0 비교", "RK4 dt = 3 s, 1일, 출력 간격 60 s");
        report.AddRunInfo("목표 세차율", "회귀년 365.2421897일 → 0.985647359894798 °/일");
        report.AddRunInfo("기준값", "docs/m2-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M2/M2ReferenceData.cs (자동 생성)");
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        Debug.Log("M2 결과 파일: " + path);
    }

    // ───────────────────────── M2-01 ─────────────────────────
    [Test]
    public void M2_01_J2Acceleration()
    {
        int start = report.Rows.Count;
        foreach (M2ReferenceData.AccelPoint p in M2ReferenceData.AccelPoints)
        {
            Vector3D r = new Vector3D(p.Rx, p.Ry, p.Rz);
            Vector3D want = new Vector3D(p.Ax, p.Ay, p.Az);
            Vector3D got = Perturbation.J2Accel(r, PolarAxis, EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
            double rel = (got - want).Magnitude() / want.Magnitude();
            report.Add("M2-01", p.Name + " J2 가속도", "기준", "정답지 표 1 ‖a‖ = " + Num(want.Magnitude(), 15) + " km/s²",
                       "‖Δa‖/‖a‖ = " + Sci(rel), "상대 " + Sci(TolAccelRel), rel <= TolAccelRel);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M2-02 ─────────────────────────
    [Test]
    public void M2_02_AccelerationIsMinusGradient()
    {
        int start = report.Rows.Count;
        foreach (M2ReferenceData.AccelPoint p in M2ReferenceData.AccelPoints)
        {
            Vector3D r = new Vector3D(p.Rx, p.Ry, p.Rz);
            Vector3D a = Perturbation.J2Accel(r, PolarAxis, EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
            double e1 = (MinusGradient(r, GradStep1) - a).Magnitude() / a.Magnitude();
            double e2 = (MinusGradient(r, GradStep2) - a).Magnitude() / a.Magnitude();
            double order = Math.Log(e1 / e2, 2.0);
            report.Add("M2-02", p.Name + " a = −∇V_J2 중심차분 차수 (h = 10, 5 km)", "성질", "이론 2",
                       "log₂ 오차 비 " + Fix(order, 4) + " / 오차 " + Sci(e1) + ", " + Sci(e2),
                       "±" + Fix(TolGradientOrder, 2), Math.Abs(order - 2.0) <= TolGradientOrder);
        }
        AssertRowsPass(start);
    }

    /// <summary>−∇V_J2 의 중심차분. V_J2 = (μ J2 Rₑ² / 2r³)(3z²/r² − 1) 를 테스트 안에서 따로 계산한다.</summary>
    static Vector3D MinusGradient(Vector3D r, double h)
    {
        double gx = -(J2Potential(r.x + h, r.y, r.z) - J2Potential(r.x - h, r.y, r.z)) / (2.0 * h);
        double gy = -(J2Potential(r.x, r.y + h, r.z) - J2Potential(r.x, r.y - h, r.z)) / (2.0 * h);
        double gz = -(J2Potential(r.x, r.y, r.z + h) - J2Potential(r.x, r.y, r.z - h)) / (2.0 * h);
        return new Vector3D(gx, gy, gz);
    }

    static double J2Potential(double x, double y, double z)
    {
        double r2 = x * x + y * y + z * z;
        double r = Math.Sqrt(r2);
        return 0.5 * EarthConstants.Mu * EarthConstants.J2 * EarthConstants.Radius * EarthConstants.Radius
               / (r2 * r) * (3.0 * z * z / r2 - 1.0);
    }

    // ───────────────────────── M2-03 ─────────────────────────
    [Test]
    public void M2_03_EquatorialSymmetry()
    {
        int start = report.Rows.Count;
        const int count = 1000;
        System.Random rng = new System.Random(20261208);   // 시드 고정 (재현성)
        double worst = 0.0;
        for (int n = 0; n < count; n++)
        {
            Vector3D r = new Vector3D(Uniform(rng, -8000, 8000), Uniform(rng, -8000, 8000), Uniform(rng, -8000, 8000));
            Vector3D mirror = new Vector3D(r.x, r.y, -r.z);
            Vector3D a = Perturbation.J2Accel(r, PolarAxis, EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
            Vector3D am = Perturbation.J2Accel(mirror, PolarAxis, EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
            Vector3D expected = new Vector3D(a.x, a.y, -a.z);
            double rel = (am - expected).Magnitude() / a.Magnitude();
            if (rel > worst) worst = rel;
        }
        report.Add("M2-03", "적도 대칭 z → −z (무작위 위치 " + count + "개, 시드 20261208)", "성질", "(a_x, a_y, −a_z)",
                   "최대 상대 차이 " + Sci(worst), "상대 " + Sci(TolSymmetryRel), worst <= TolSymmetryRel);
        AssertRowsPass(start);
    }

    static double Uniform(System.Random rng, double lo, double hi)
    {
        return lo + (hi - lo) * rng.NextDouble();
    }

    // ───────────────────────── M2-04 ─────────────────────────
    [Test]
    public void M2_04_AnalyticRates()
    {
        int start = report.Rows.Count;
        foreach (M2ReferenceData.SecularCase c in M2ReferenceData.Secular)
        {
            double inc = c.IncDeg * Deg;
            double raan = J2SecularTheory.RaanRate(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2, c.A, c.E, inc);
            double rel = Math.Abs(raan - c.RaanDot) / Math.Abs(c.RaanDot);
            report.Add("M2-04", c.Name + " 해석 Ω̇", "기준", Num(c.RaanDot * PerDay, 15) + " °/일",
                       Num(raan * PerDay, 15) + " °/일 (상대 " + Sci(rel) + ")", "상대 " + Sci(TolTheoryFuncRel), rel <= TolTheoryFuncRel);

            if (c.E == 0.0) continue;   // 원궤도는 ω 가 정의되지 않아 판정하지 않음 (정답지 표 2)
            double argp = J2SecularTheory.ArgpRate(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2, c.A, c.E, inc);
            double relW = Math.Abs(argp - c.ArgpDot) / Math.Abs(c.ArgpDot);
            report.Add("M2-04", c.Name + " 해석 ω̇", "기준", Num(c.ArgpDot * PerDay, 15) + " °/일",
                       Num(argp * PerDay, 15) + " °/일 (상대 " + Sci(relW) + ")", "상대 " + Sci(TolTheoryFuncRel), relW <= TolTheoryFuncRel);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M2-05, M2-06 ─────────────────────────
    [Test]
    public void M2_05_06_SecularRates()
    {
        int start = report.Rows.Count;
        SecularRateExtractor extractor = new SecularRateExtractor(Force, EarthConstants.TwoBodyEarth);

        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            double days = c.E >= 0.5 ? 20.0 : 10.0;      // 정답지 1.3절
            StateVector s0 = InitialState(c);
            SecularRateResult coarse = extractor.Measure(s0, days * Day, RateStep);
            SecularRateResult fine = extractor.Measure(s0, days * Day, RateStep / 2.0);

            double raanTheory = J2SecularTheory.RaanRate(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2,
                                                         coarse.MeanA, coarse.MeanE, coarse.MeanI);
            AddRateRows(c.Name + " Ω̇", coarse.RaanRate, fine.RaanRate, raanTheory, TolRaanRateRel, days);
            AddNodeSeries("M2-05 raan_node", c.Name, coarse.NodeTimes, coarse.NodeRaans);
            report.AddSeriesPoint("M2-05 raan_theory_rate", c.Name, 0.0, raanTheory);

            if (c.E > 0.0)
            {
                double argpTheory = J2SecularTheory.ArgpRate(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2,
                                                             coarse.MeanA, coarse.MeanE, coarse.MeanI);
                AddRateRows(c.Name + " ω̇", coarse.ArgpRate, fine.ArgpRate, argpTheory, TolArgpRateRel, days);
                AddNodeSeries("M2-05 argp_node", c.Name, coarse.NodeTimes, coarse.NodeArgps);
                report.AddSeriesPoint("M2-05 argp_theory_rate", c.Name, 0.0, argpTheory);
            }

            // 판정 밖 기록: 시간평균 요소와 초기 접촉요소를 넣은 해석값의 차이
            double raanInitial = J2SecularTheory.RaanRate(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2,
                                                          c.A, c.E, M1ReferenceData.InclinationDeg * Deg);
            report.AddObservation(c.Name + ": 승교점 " + coarse.NodeCount + "개, 최대 |z| " + Sci(coarse.MaxNodeResidual) + " km, 시간평균 요소 a = "
                + Fix(coarse.MeanA, 4) + " km, e = " + Fix(coarse.MeanE, 6) + ", i = " + Fix(coarse.MeanI / Deg, 6)
                + "°. 초기 접촉요소를 넣은 해석 Ω̇ 대비 수치 Ω̇ 상대 차이 " + Sci(Math.Abs(coarse.RaanRate - raanInitial) / Math.Abs(raanInitial)) + ".");
        }
        AssertRowsPass(start);
    }

    void AddRateRows(string label, double coarse, double fine, double theory, double tolTheory, double days)
    {
        double relTheory = Math.Abs(coarse - theory) / Math.Abs(theory);
        report.Add("M2-05", label + " 수치 vs 1차 해석식 (" + Fix(days, 0) + "일, dt = 5 s)", "기준",
                   Num(theory * PerDay, 10) + " °/일 (시간평균 요소)", Num(coarse * PerDay, 10) + " °/일 (상대 " + Sci(relTheory) + ")",
                   "상대 " + Sci(tolTheory), relTheory <= tolTheory);
        double relConv = Math.Abs(coarse - fine) / Math.Abs(fine);
        report.Add("M2-06", label + " dt 수렴 (5 s vs 2.5 s)", "성질", Num(fine * PerDay, 12) + " °/일 (dt = 2.5 s)",
                   Num(coarse * PerDay, 12) + " °/일 (상대 " + Sci(relConv) + ")", "상대 " + Sci(TolStepConvRel), relConv <= TolStepConvRel);
    }

    /// <summary>그림용 시계열: 승교점 시각 [s] 과 그때의 각 [rad]. 판정에는 쓰지 않는다.</summary>
    void AddNodeSeries(string seriesName, string caseName, List<double> times, List<double> angles)
    {
        for (int k = 0; k < times.Count; k++)
            report.AddSeriesPoint(seriesName, caseName, times[k], angles[k]);
    }

    // ───────────────────────── M2-07 ─────────────────────────
    [Test]
    public void M2_07_SunSynchronousInclination()
    {
        int start = report.Rows.Count;
        double got = SunSyncInclination();
        double diffDeg = Math.Abs(got - M2ReferenceData.SsoInclination) / Deg;
        report.Add("M2-07", "태양동기 경사각 (700 km, 회귀년)", "기준", Num(M2ReferenceData.SsoInclination / Deg, 15) + "°",
                   Num(got / Deg, 15) + "° (차이 " + Sci(diffDeg) + "°)", Sci(TolSsoIncDeg) + "°", diffDeg <= TolSsoIncDeg);
        AssertRowsPass(start);
    }

    // ───────────────────────── M2-08 ─────────────────────────
    [Test]
    public void M2_08_SunSynchronousPropagation()
    {
        int start = report.Rows.Count;
        double inc = SunSyncInclination();
        StateVector s0 = FromElements(M2ReferenceData.SsoSemiMajorAxis, 0.0, inc, 30.0 * Deg, 0.0);
        SecularRateExtractor extractor = new SecularRateExtractor(Force, EarthConstants.TwoBodyEarth);
        SecularRateResult res = extractor.Measure(s0, 10.0 * Day, RateStep);
        double rel = Math.Abs(res.RaanRate - M2ReferenceData.SunRate) / M2ReferenceData.SunRate;
        AddNodeSeries("M2-08 raan_node", "SSO-700", res.NodeTimes, res.NodeRaans);
        report.AddSeriesPoint("M2-08 sun_rate", "SSO-700", 0.0, M2ReferenceData.SunRate);
        report.Add("M2-08", "SSO-700 수치 Ω̇ vs 목표 세차율 (10일, dt = 5 s)", "성질", Num(M2ReferenceData.SunRate * PerDay, 12) + " °/일",
                   Num(res.RaanRate * PerDay, 12) + " °/일 (상대 " + Sci(rel) + ")", "상대 " + Sci(TolSsoRateRel), rel <= TolSsoRateRel);
        report.AddObservation("SSO-700: 1년으로 환산한 궤도면 드리프트 " + Fix((res.RaanRate - M2ReferenceData.SunRate) * M2ReferenceData.TropicalYearDays * Day / Deg, 3)
            + "° (초기 접촉요소로 경사각을 설계해 평균요소 차이가 남음).");
        AssertRowsPass(start);
    }

    static double SunSyncInclination()
    {
        return J2SecularTheory.InclinationForRaanRate(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2,
                                                      M2ReferenceData.SsoSemiMajorAxis, 0.0, M2ReferenceData.SunRate);
    }

    // ───────────────────────── M2-09 ─────────────────────────
    [Test]
    public void M2_09_CriticalInclination()
    {
        int start = report.Rows.Count;
        double got = J2SecularTheory.CriticalInclination();
        double diff = Math.Abs(got - M2ReferenceData.CriticalInclination);
        report.Add("M2-09", "임계 경사각 arccos(1/√5)", "기준", Num(M2ReferenceData.CriticalInclination, 17) + " rad",
                   Num(got, 17) + " rad (차이 " + Sci(diff) + ")", Sci(TolCritIncRad) + " rad", diff <= TolCritIncRad);
        AssertRowsPass(start);
    }

    // ───────────────────────── M2-10 ─────────────────────────
    [Test]
    public void M2_10_CriticalInclinationPropagation()
    {
        int start = report.Rows.Count;
        double ic = J2SecularTheory.CriticalInclination();
        double aB = M1ReferenceData.Cases[1].A;
        SecularRateExtractor extractor = new SecularRateExtractor(Force, EarthConstants.TwoBodyEarth);

        SecularRateResult lowRes = extractor.Measure(FromElements(aB, 0.1, ic - Deg, 30.0 * Deg, 45.0 * Deg), 10.0 * Day, RateStep);
        SecularRateResult midRes = extractor.Measure(FromElements(aB, 0.1, ic, 30.0 * Deg, 45.0 * Deg), 10.0 * Day, RateStep);
        SecularRateResult highRes = extractor.Measure(FromElements(aB, 0.1, ic + Deg, 30.0 * Deg, 45.0 * Deg), 10.0 * Day, RateStep);
        double low = lowRes.ArgpRate;
        double mid = midRes.ArgpRate;
        double high = highRes.ArgpRate;
        AddNodeSeries("M2-10 argp_node", "i_c-1", lowRes.NodeTimes, lowRes.NodeArgps);
        AddNodeSeries("M2-10 argp_node", "i_c", midRes.NodeTimes, midRes.NodeArgps);
        AddNodeSeries("M2-10 argp_node", "i_c+1", highRes.NodeTimes, highRes.NodeArgps);

        report.Add("M2-10", "CRIT-B ω̇ 부호 (i_c − 1°, i_c + 1°)", "성질", "+ / −",
                   Num(low * PerDay, 6) + " / " + Num(high * PerDay, 6) + " °/일", "부호 반대", low > 0.0 && high < 0.0);
        double ratio = Math.Abs(mid) / Math.Abs(low);
        report.Add("M2-10", "CRIT-B |ω̇(i_c)| / |ω̇(i_c − 1°)|", "성질", "0",
                   Sci(ratio) + " (ω̇(i_c) = " + Sci(mid * PerDay) + " °/일)", "≤ " + Sci(TolCritRatio), ratio <= TolCritRatio);
        AssertRowsPass(start);
    }

    // ───────────────────────── M2-11, M2-12 ─────────────────────────
    [Test]
    public void M2_11_12_Invariants()
    {
        int start = report.Rows.Count;
        OrbitPropagator propagator = new OrbitPropagator(Force);
        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            StateVector s0 = InitialState(c);
            List<PropagationSample> samples = new List<PropagationSample>();
            propagator.Propagate(s0, 0.0, Day, Rk4Setting, samples);

            double e0 = ModifiedEnergy(s0);
            double h0 = Perturbation.AxialAngularMomentum(s0.Position, s0.Velocity, PolarAxis);
            double maxE = 0.0, maxH = 0.0;
            for (int k = 0; k < samples.Count; k++)
            {
                StateVector s = samples[k].State;
                double dE = Math.Abs(ModifiedEnergy(s) - e0) / Math.Abs(e0);
                double dH = Math.Abs(Perturbation.AxialAngularMomentum(s.Position, s.Velocity, PolarAxis) - h0) / Math.Abs(h0);
                if (dE > maxE) maxE = dE;
                if (dH > maxH) maxH = dH;
                report.AddSeriesPoint("M2-11 energy_rel", c.Name, samples[k].Time, dE);
                report.AddSeriesPoint("M2-12 hz_rel", c.Name, samples[k].Time, dH);
            }
            report.Add("M2-11", c.Name + " 수정 에너지 최대 상대 변동 (1일)", "성질", Num(e0, 15) + " km²/s²", Sci(maxE),
                       "상대 " + Sci(TolInvariantRel), maxE <= TolInvariantRel);
            report.Add("M2-12", c.Name + " h_z 최대 상대 변동 (1일)", "성질", Num(h0, 15) + " km²/s", Sci(maxH),
                       "상대 " + Sci(TolInvariantRel), maxH <= TolInvariantRel);
        }
        AssertRowsPass(start);
    }

    static double ModifiedEnergy(StateVector s)
    {
        return Perturbation.ModifiedEnergy(s.Position, s.Velocity, PolarAxis, EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
    }

    // ───────────────────────── M2-13 ─────────────────────────
    [Test]
    public void M2_13_ZeroJ2MatchesTwoBody()
    {
        int start = report.Rows.Count;
        OrbitPropagator zeroJ2 = new OrbitPropagator(new J2Force(EarthConstants.Mu, EarthConstants.Radius, 0.0));
        OrbitPropagator twoBody = new OrbitPropagator(new TwoBodyForce(EarthConstants.Mu));
        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            List<PropagationSample> a = new List<PropagationSample>();
            List<PropagationSample> b = new List<PropagationSample>();
            zeroJ2.Propagate(InitialState(c), 0.0, Day, Rk4Setting, a);
            twoBody.Propagate(InitialState(c), 0.0, Day, Rk4Setting, b);

            int mismatches = 0;
            for (int k = 0; k < a.Count; k++)
                if (!SameBits(a[k].State, b[k].State)) mismatches++;
            bool sameCount = a.Count == b.Count;
            report.Add("M2-13", c.Name + " J2 = 0 vs M1 2체 (1일, 출력 " + a.Count + "개)", "성질", "비트 단위 일치",
                       "다른 출력 " + mismatches + "개" + (sameCount ? "" : ", 출력 수 다름"), "0개", sameCount && mismatches == 0);
        }
        AssertRowsPass(start);
    }

    static bool SameBits(StateVector p, StateVector q)
    {
        return Bits(p.Position.x) == Bits(q.Position.x) && Bits(p.Position.y) == Bits(q.Position.y) && Bits(p.Position.z) == Bits(q.Position.z)
            && Bits(p.Velocity.x) == Bits(q.Velocity.x) && Bits(p.Velocity.y) == Bits(q.Velocity.y) && Bits(p.Velocity.z) == Bits(q.Velocity.z);
    }

    static long Bits(double x) { return BitConverter.DoubleToInt64Bits(x); }

    // ───────────────────────── 도움 함수 ─────────────────────────
    static StateVector InitialState(M1ReferenceData.OrbitCase c)
    {
        return new StateVector(new Vector3D(c.R0x, c.R0y, c.R0z), new Vector3D(c.V0x, c.V0y, c.V0z));
    }

    static StateVector FromElements(double a, double e, double inc, double raan, double argp)
    {
        OrbitalElements oe = new OrbitalElements { p = a * (1.0 - e * e), e = e, i = inc, raan = raan, argp = argp, nu = 0.0 };
        return OrbitConverter.ToState(EarthConstants.TwoBodyEarth, oe);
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
