using System;
using System.Globalization;
using NUnit.Framework;

/// <summary>
/// M0 기반 코드 재검증. 기준값·허용오차는 docs/m0-answer-key.md 5장을 따른다.
/// 시험 대상 코드(MathUtility, KeplerEquation, Anomaly, TimeUtility, CoordinateSystemUtility, Matrix3x3D). 12-16 결함 F-01~F-04 를 고친 뒤 다시 채점했다.
/// 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다. FAIL 이 예상되는 줄도 시드·허용치를 바꾸지 않는다.
/// 결과 파일: docs/results/M0_<시각>.md, .csv
/// System.Math 는 기준값 계산과 표본 생성에만 쓴다 (Q-02).
/// </summary>
[TestFixture]
public class M0FoundationTests
{
    // ── 판정 기준 (정답지 5.1절) ──
    const long TolUlp = 2;                     // M0-01
    const double TolArcRel = 1e-12;            // M0-02
    const double TolKepler = 1e-12;            // M0-03, M0-04 [rad]
    const double TolJulianDay = 1e-9;          // M0-05 [일]
    const double TolTtSeconds = 1e-6;          // M0-06, M0-07 관찰 [s]
    const double TolRoundTripSeconds = 1e-3;   // M0-07 [s]
    const double TolEra = 1e-12;               // M0-08 [rad]
    const double TolFullMatrix = 1e-8;         // M0-09 ②③ (Q-03)
    const double TolStateRel = 1e-12;          // M0-10
    const double TolOrthogonal = 1e-14;        // M0-11

    // ── 표본 (정답지 1.3절) ──
    const int SampleCount = 100000;            // M0-01, M0-02
    const int SeedPrecision = 20261215;        // M0-01
    const int SeedArc = 20261216;              // M0-02
    const int SeedLeap = 20261217;             // M0-07
    const int SeedFrame = 20261218;            // M0-10, M0-11
    const int RandomUtcCount = 1000;           // M0-07
    const int FrameCount = 1000;               // M0-10, M0-11

    static readonly double[] Eccentricities = { 0.0, 0.1, 0.5, 0.9, 0.99 };

    // 윤초가 들어간 날의 다음 달 1일 (1972-07-01 ~ 2017-01-01, 27회). 윤초는 그 전날 23:59:60 에 있다.
    static readonly int[,] LeapMonths =
    {
        {1972, 7}, {1973, 1}, {1974, 1}, {1975, 1}, {1976, 1}, {1977, 1}, {1978, 1}, {1979, 1}, {1980, 1},
        {1981, 7}, {1982, 7}, {1983, 7}, {1985, 7}, {1988, 1}, {1990, 1}, {1991, 1}, {1992, 7}, {1993, 7},
        {1994, 7}, {1996, 1}, {1997, 7}, {1999, 1}, {2006, 1}, {2009, 1}, {2012, 7}, {2015, 7}, {2017, 1}
    };

    VerificationReport report;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M0", "기반 코드 재검증");
        report.AddRunInfo("대상", "MathUtility, KeplerEquation, Anomaly, TimeUtility, CoordinateSystemUtility, Matrix3x3D (12-16 결함 F-01~F-04 수정 후)");
        report.AddRunInfo("기준값", "docs/m0-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M0/M0ReferenceData.cs (자동 생성). ERFA 값은 liberfa/erfa 1a8044c src/t_erfa_c.c");
        report.AddRunInfo("참조 오라클", "System.Math (Q-02). M0-01 은 정수 ulp 거리(정답지 식 (2.1))");
        report.AddRunInfo("시드", "System.Random: M0-01 20261215, M0-02 20261216, M0-07 20261217, M0-10·11 20261218");
        report.AddRunInfo("윤초표", "ΔAT 37 (2017-01-01~). IERS Bulletin C 72 기준 2027-06-28 까지 추가 없음 (Q-04)");
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        UnityEngine.Debug.Log("M0 결과 파일: " + path);
    }

    // ───────────────────────── M0-01 ─────────────────────────

    [Test]
    public void M0_01_ElementaryFunctionPrecision()
    {
        int start = report.Rows.Count;
        Random rng = new Random(SeedPrecision);
        double twoPi = 2.0 * Math.PI;

        // 순서: ① Sin ② Cos ③ Sqrt ④ ArkTan2, 그다음 관찰 구간. 표본은 줄마다 이어서 뽑는다.
        ErrorStat sin = new ErrorStat();
        for (int i = 0; i < SampleCount; i++) { double x = Uniform(rng, -twoPi, twoPi); sin.Add(MathUtility.Sin(x), Math.Sin(x), x); }
        AddUlpRow("① Sin, x ∈ [−2π, 2π]", sin);

        ErrorStat cos = new ErrorStat();
        for (int i = 0; i < SampleCount; i++) { double x = Uniform(rng, -twoPi, twoPi); cos.Add(MathUtility.Cos(x), Math.Cos(x), x); }
        AddUlpRow("② Cos, x ∈ [−2π, 2π]", cos);

        ErrorStat sqrt = new ErrorStat();
        for (int i = 0; i < SampleCount; i++) { double x = Math.Pow(10.0, Uniform(rng, -10.0, 10.0)); sqrt.Add(MathUtility.Sqrt(x), Math.Sqrt(x), x); }
        AddUlpRow("③ Sqrt, x = 10^U(−10, 10)", sqrt);

        ErrorStat atan2 = new ErrorStat();
        double worstY = 0.0;
        for (int i = 0; i < SampleCount; i++)
        {
            double th = Uniform(rng, -Math.PI, Math.PI);
            double r = Math.Pow(10.0, Uniform(rng, -3.0, 5.0));
            double y = r * Math.Sin(th);
            double x = r * Math.Cos(th);
            long before = atan2.MaxUlp;
            atan2.Add(MathUtility.ArkTan2(y, x), Math.Atan2(y, x), x);
            if (atan2.MaxUlp != before) worstY = y;
        }
        AddUlpRow("④ ArkTan2, 각 U(−π, π), 반지름 10^U(−3, 5)", atan2);
        report.AddObservation("M0-01 ④ 최대 ulp 표본: (y, x) = (" + Rt(worstY) + ", " + Rt(atan2.WorstInput) + ")");

        // 관찰: 넓은 구간 (판정 없음)
        ErrorStat sinWide = new ErrorStat();
        for (int i = 0; i < SampleCount; i++) { double x = Uniform(rng, -1e4, 1e4); sinWide.Add(MathUtility.Sin(x), Math.Sin(x), x); }
        ErrorStat cosWide = new ErrorStat();
        for (int i = 0; i < SampleCount; i++) { double x = Uniform(rng, -1e4, 1e4); cosWide.Add(MathUtility.Cos(x), Math.Cos(x), x); }
        report.AddObservation("M0-01 관찰 x ∈ [−10⁴, 10⁴]: Sin 최대 " + sinWide.MaxUlp + " ulp (x = " + Rt(sinWide.WorstInput) + "), 최대 절대오차 " + Sci(sinWide.MaxAbs)
            + "; Cos 최대 " + cosWide.MaxUlp + " ulp (x = " + Rt(cosWide.WorstInput) + "), 최대 절대오차 " + Sci(cosWide.MaxAbs)
            + ". 정답지 예상 2078~11068 ulp, 절대 3.3e-16.");

        AssertRowsPass(start);
    }

    void AddUlpRow(string item, ErrorStat s)
    {
        report.Add("M0-01", item + " (표본 " + SampleCount + "개)", "기준", "System.Math",
                   s.MaxUlp + " ulp (x = " + Rt(s.WorstInput) + ", 최대 절대오차 " + Sci(s.MaxAbs) + ")",
                   TolUlp + " ulp", s.MaxUlp <= TolUlp);
    }

    // ───────────────────────── M0-02 ─────────────────────────

    [Test]
    public void M0_02_ArcSineCosineNearOne()
    {
        int start = report.Rows.Count;
        Random rng = new Random(SeedArc);
        double deg = Math.PI / 180.0;

        double worstSin = 0.0, worstSinTheta = 0.0;
        for (int i = 0; i < SampleCount; i++)
        {
            double th = Uniform(rng, 80.0, 90.0) * deg;
            double x = Math.Sin(th);
            double want = Math.Asin(x);
            double rel = Math.Abs(MathUtility.ArkSin(x) - want) / Math.Abs(want);
            if (rel > worstSin) { worstSin = rel; worstSinTheta = th / deg; }
        }
        report.Add("M0-02", "① ArkSin, θ ∈ [80°, 90°], x = sin θ (표본 " + SampleCount + "개)", "기준", "System.Math.Asin",
                   Sci(worstSin) + " (θ = " + Fix(worstSinTheta, 5) + "°)", "상대 " + Sci(TolArcRel), worstSin <= TolArcRel);

        double worstCos = 0.0, worstCosTheta = 0.0;
        int skipped = 0;
        for (int i = 0; i < SampleCount; i++)
        {
            double th = Uniform(rng, 0.0, 10.0) * deg;
            double x = Math.Cos(th);
            double want = Math.Acos(x);
            if (want == 0.0) { skipped++; continue; }     // x = 1 이면 상대오차가 정의되지 않는다
            double rel = Math.Abs(MathUtility.ArkCos(x) - want) / want;
            if (rel > worstCos) { worstCos = rel; worstCosTheta = th / deg; }
        }
        report.Add("M0-02", "② ArkCos, θ ∈ [0°, 10°], x = cos θ (표본 " + SampleCount + "개, x = 1 제외 " + skipped + "개)", "기준", "System.Math.Acos",
                   Sci(worstCos) + " (θ = " + Fix(worstCosTheta, 5) + "°)", "상대 " + Sci(TolArcRel), worstCos <= TolArcRel,
                   "π/2 − ArkSin 의 자릿수 상쇄 예상 (정답지 H-02). 채점에서 확인");

        AssertRowsPass(start);
    }

    // ───────────────────────── M0-03·04 ─────────────────────────

    [Test]
    public void M0_03_KeplerEquationResidual()
    {
        int start = report.Rows.Count;
        double deg = Math.PI / 180.0;
        int failures = 0;
        string iterText = "";

        for (int k = 0; k < Eccentricities.Length; k++)
        {
            double e = Eccentricities[k];
            double worst = 0.0, worstM = 0.0;
            int maxIter = 0;
            for (int m = -180; m <= 180; m++)
            {
                double M = m * deg;
                double E;
                int it;
                if (!KeplerEquation.TrySolveElliptic(M, e, out E, out it)) failures++;
                double res = Math.Abs(E - e * MathUtility.Sin(E) - MathUtility.WrapToPi(M));
                if (res > worst) { worst = res; worstM = m; }
                if (it > maxIter) maxIter = it;
            }
            report.Add("M0-03", "케플러 잔차, e = " + Num(e, 3) + ", M = −180°~180° (1°, 361점)", "성질", "E − e sin E − M = 0",
                       Sci(worst) + " rad (M = " + worstM + "°)", Sci(TolKepler) + " rad", worst <= TolKepler);
            iterText += (k > 0 ? ", " : "") + "e " + Num(e, 3) + ": " + maxIter;
        }
        report.Add("M0-03", "수렴 실패 수 (5 × 361점). 최대 반복: " + iterText, "성질", "실패 0", failures.ToString(CultureInfo.InvariantCulture), "0", failures == 0);
        AssertRowsPass(start);
    }

    [Test]
    public void M0_04_AnomalyRoundTrip()
    {
        int start = report.Rows.Count;
        double deg = Math.PI / 180.0;
        for (int k = 0; k < Eccentricities.Length; k++)
        {
            double e = Eccentricities[k];
            double worst = 0.0, worstNu = 0.0;
            for (int j = -1799; j <= 1799; j++)
            {
                double nu = j * 0.1 * deg;
                double E = Anomaly.TrueToEccentric(nu, e);
                double M = Anomaly.EccentricToMean(E, e);
                double E2;
                int it;
                KeplerEquation.TrySolveElliptic(M, e, out E2, out it);
                double nu2 = Anomaly.EccentricToTrue(E2, e);
                double d = Math.Abs(WrapDiff(nu2 - nu));
                if (d > worst) { worst = d; worstNu = j * 0.1; }
            }
            report.Add("M0-04", "ν → E → M → E → ν, e = " + Num(e, 3) + ", ν = −179.9°~179.9° (0.1°, 3599점)", "왕복", "입력 ν",
                       Sci(worst) + " rad (ν = " + Fix(worstNu, 1) + "°)", Sci(TolKepler) + " rad", worst <= TolKepler);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M0-05~07 ─────────────────────────

    [Test]
    public void M0_05_JulianDate()
    {
        int start = report.Rows.Count;
        for (int i = 0; i < M0ReferenceData.JdValue.Length; i++)
        {
            int y = M0ReferenceData.JdYear[i];
            int m = M0ReferenceData.JdMonth[i];
            double d = M0ReferenceData.JdDay[i];
            double jd = TimeUtility.JulianDate(y, m, d);
            double diff = Math.Abs(jd - M0ReferenceData.JdValue[i]);
            report.Add("M0-05", "JulianDate(" + y + ", " + m + ", " + Num(d, 6) + ")", "기준", "표 1: " + Num(M0ReferenceData.JdValue[i], 12),
                       Num(jd, 12) + " (차 " + Sci(diff) + " 일)", Sci(TolJulianDay) + " 일", diff <= TolJulianDay);
        }
        AssertRowsPass(start);
    }

    [Test]
    public void M0_06_UtcToTt()
    {
        int start = report.Rows.Count;
        double tt = TimeUtility.UtcToTTSeconds(2017, 1, 1, 0, 0, 0.0);
        double utc = TimeUtility.SecondsSinceJ2000(2017, 1, 1, 0, 0, 0.0);
        double diff = Math.Abs(tt - utc - M0ReferenceData.TtMinusUtc2017);
        report.Add("M0-06", "TT − UTC, 2017-01-01 00:00:00 UTC", "기준", "37 + 32.184 = 69.184 s",
                   Rt(tt - utc) + " s (차 " + Sci(diff) + " s)", Sci(TolTtSeconds) + " s", diff <= TolTtSeconds);
        double secDiff = Math.Abs(utc - M0ReferenceData.Sec2017);
        report.Add("M0-06", "SecondsSinceJ2000(2017-01-01 00:00:00)", "기준", "표 2: 536500800 s",
                   Rt(utc) + " s (차 " + Sci(secDiff) + " s)", Sci(TolTtSeconds) + " s", secDiff <= TolTtSeconds);
        AssertRowsPass(start);
    }

    [Test]
    public void M0_07_LeapSecondRoundTrip()
    {
        int start = report.Rows.Count;

        // 윤초 경계 27회 × 6점
        double worstLeap = 0.0;
        string worstLeapCase = "";
        double[] lastDaySeconds = { 59.5, 60.0, 60.5, 60.999 };
        for (int i = 0; i < LeapMonths.GetLength(0); i++)
        {
            int y = LeapMonths[i, 0], m = LeapMonths[i, 1];
            int py = m == 1 ? y - 1 : y;
            int pm = m == 1 ? 12 : m - 1;
            int lastDay = pm == 6 ? 30 : 31;
            for (int j = 0; j < lastDaySeconds.Length; j++)
            {
                double d = RoundTripError(py, pm, lastDay, 23, 59, lastDaySeconds[j]);
                if (d > worstLeap) { worstLeap = d; worstLeapCase = Stamp(py, pm, lastDay, 23, 59, lastDaySeconds[j]); }
            }
            for (int j = 0; j < 2; j++)
            {
                double s = 0.5 * j;
                double d = RoundTripError(y, m, 1, 0, 0, s);
                if (d > worstLeap) { worstLeap = d; worstLeapCase = Stamp(y, m, 1, 0, 0, s); }
            }
        }
        report.Add("M0-07", "UTC → TT → UTC, 윤초 경계 27회 × 6점 (162점)", "왕복", "입력 시각",
                   Sci(worstLeap) + " s" + (worstLeapCase.Length > 0 ? " (" + worstLeapCase + ")" : ""), Sci(TolRoundTripSeconds) + " s", worstLeap <= TolRoundTripSeconds);

        // 무작위 UTC 시각 (ms 단위)
        Random rng = new Random(SeedLeap);
        double jdStart = TimeUtility.JulianDate(1972, 1, 1);
        double jdEnd = TimeUtility.JulianDate(2027, 6, 28);
        double worstRandom = 0.0;
        string worstRandomCase = "";
        for (int i = 0; i < RandomUtcCount; i++)
        {
            var c = TimeUtility.JulianDateToCalendar(Uniform(rng, jdStart, jdEnd), 3);
            double s = Math.Min(c.S, 59.999);
            double d = RoundTripError(c.Y, c.M, c.D, c.H, c.Min, s);
            if (d > worstRandom) { worstRandom = d; worstRandomCase = Stamp(c.Y, c.M, c.D, c.H, c.Min, s); }
        }
        report.Add("M0-07", "UTC → TT → UTC, 1972-01-01~2027-06-28 무작위 " + RandomUtcCount + "점", "왕복", "입력 시각",
                   Sci(worstRandom) + " s" + (worstRandomCase.Length > 0 ? " (" + worstRandomCase + ")" : ""), Sci(TolRoundTripSeconds) + " s", worstRandom <= TolRoundTripSeconds);

        // 윤초 순간 0.5 s 뒤가 자정인지 (정답지 표 2)
        double ttLeap = TimeUtility.UtcToTTSeconds(2016, 12, 31, 23, 59, 60.5);
        double ttMidnight = TimeUtility.UtcToTTSeconds(2017, 1, 1, 0, 0, 0.0);
        double gap = ttMidnight - ttLeap;
        report.Add("M0-07", "TT(2017-01-01 00:00:00) − TT(2016-12-31 23:59:60.5)", "기준", "표 2: 0.500 s",
                   Rt(gap) + " s", Sci(TolTtSeconds) + " s", Math.Abs(gap - 0.5) <= TolTtSeconds);

        AssertRowsPass(start);
    }

    /// <summary>
    /// UTC → TT → UTC 왕복 차이 [s]. 윤초 안(초 ≥ 60)의 입력은 연·월·일·시·분이 같아야 하고 초 값을 비교한다.
    /// 그 밖은 SecondsSinceJ2000 차이로 비교한다.
    /// </summary>
    static double RoundTripError(int y, int m, int d, int h, int mi, double s)
    {
        var back = TimeUtility.TTSecondsToUtc(TimeUtility.UtcToTTSeconds(y, m, d, h, mi, s));
        if (s >= 60.0)
        {
            bool sameMinute = back.Y == y && back.M == m && back.D == d && back.H == h && back.Min == mi;
            return sameMinute ? Math.Abs(back.S - s) : double.PositiveInfinity;
        }
        return Math.Abs(TimeUtility.SecondsSinceJ2000(back.Y, back.M, back.D, back.H, back.Min, back.S)
                        - TimeUtility.SecondsSinceJ2000(y, m, d, h, mi, s));
    }

    // ───────────────────────── M0-08 ─────────────────────────

    [Test]
    public void M0_08_EarthRotationAngle()
    {
        int start = report.Rows.Count;
        string cause = "추정: ERA_UT1_RATE − 1 의 자릿수 손실 (정답지 H-07). 채점에서 확인";

        double era00 = CoordinateSystemUtility.ERA(M0ReferenceData.ErfaEra00Tu);
        double d0 = Math.Abs(era00 - M0ReferenceData.ErfaEra00);
        report.Add("M0-08", "① ERA(Tu = 2843.5), ERFA t_era00", "기준", "0.4022837240028158102",
                   Rt(era00) + " (차 " + Sci(d0) + " rad)", Sci(M0ReferenceData.ErfaEra00Tol) + " rad", d0 <= M0ReferenceData.ErfaEra00Tol, cause);

        for (int i = 0; i < M0ReferenceData.EraTu.Length; i++)
        {
            double tu = M0ReferenceData.EraTu[i];
            double got = CoordinateSystemUtility.ERA(tu);
            double d = Math.Abs(got - M0ReferenceData.EraValue[i]);
            report.Add("M0-08", "② ERA(Tu = " + Rt(tu) + ")", "기준", "표 3: " + Rt(M0ReferenceData.EraValue[i]),
                       Rt(got) + " (차 " + Sci(d) + " rad)", Sci(TolEra) + " rad", d <= TolEra, cause);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M0-09 ─────────────────────────

    [Test]
    public void M0_09_GcrsToItrsMatrix()
    {
        int start = report.Rows.Count;

        // ① 구성 함수 (ERFA 허용치)
        var fw = CoordinateSystemUtility.Fukushima_Williams_4Angle(M0ReferenceData.Pfw06Tt);
        AddScalarRow("① pfw06 γ̄", fw.gamb, M0ReferenceData.Pfw06Gamb, M0ReferenceData.Pfw06GambTol);
        AddScalarRow("① pfw06 φ̄", fw.phib, M0ReferenceData.Pfw06Phib, M0ReferenceData.Pfw06PhibTol);
        AddScalarRow("① pfw06 ψ̄", fw.psib, M0ReferenceData.Pfw06Psib, M0ReferenceData.Pfw06PsibTol);
        AddScalarRow("① pfw06 εA", fw.epsa, M0ReferenceData.Pfw06Epsa, M0ReferenceData.Pfw06EpsaTol);

        var fwObl = CoordinateSystemUtility.Fukushima_Williams_4Angle(M0ReferenceData.Obl06Tt);
        AddScalarRow("① obl06 εA (MJD 54388.0)", fwObl.epsa, M0ReferenceData.Obl06, M0ReferenceData.Obl06Tol);

        var nut = CoordinateSystemUtility.Nutation(M0ReferenceData.Nut00bTt);
        AddScalarRow("① nut00b Δψ (MJD 53736.0)", nut.dpsi, M0ReferenceData.Nut00bDpsi, M0ReferenceData.Nut00bTol);
        AddScalarRow("① nut00b Δε (MJD 53736.0)", nut.deps, M0ReferenceData.Nut00bDeps, M0ReferenceData.Nut00bTol);

        double[] fin = M0ReferenceData.Fw2mInput;
        AddMatrixRow("① fw2m", "Fw2m", CoordinateSystemUtility.Fw2m(fin[0], fin[1], fin[2], fin[3]), M0ReferenceData.Fw2m, M0ReferenceData.Fw2mTol, "");

        double[] cin = M0ReferenceData.C2ixysInput;
        AddMatrixRow("① c2ixys", "GCRS_To_CIRSMatrix", CoordinateSystemUtility.GCRS_To_CIRSMatrix(cin[0], cin[1], cin[2]), M0ReferenceData.C2ixys, M0ReferenceData.C2ixysTol, "");

        // pom00: 대각 1e-12, 비대각 1e-16 (원소마다 허용치가 다르다)
        Matrix3x3D w = CoordinateSystemUtility.WMatrix(M0ReferenceData.Pom00Xp, M0ReferenceData.Pom00Yp, M0ReferenceData.Pom00Tt);
        double[] wv = ToArray(w);
        double worstDiag = 0.0, worstOff = 0.0;
        bool pomPass = true;
        for (int i = 0; i < 9; i++)
        {
            double d = Math.Abs(wv[i] - M0ReferenceData.Pom00[i]);
            if (d > M0ReferenceData.Pom00Tol[i]) pomPass = false;
            if (i % 4 == 0) worstDiag = Math.Max(worstDiag, d); else worstOff = Math.Max(worstOff, d);
        }
        report.Add("M0-09", "① pom00, WMatrix(xp, yp, MJD 53736.0)", "기준", "ERFA t_pom00",
                   "대각 " + Sci(worstDiag) + ", 비대각 " + Sci(worstOff), "대각 1e-12, 비대각 1e-16", pomPass);

        Matrix3x3D wSp = CoordinateSystemUtility.WMatrix(0.0, 0.0, M0ReferenceData.Sp00Tt);
        AddScalarRow("① sp00 s′ = WMatrix(0, 0, MJD 52541.0).m01", wSp.m01, M0ReferenceData.Sp00, M0ReferenceData.Sp00Tol);

        Matrix3x3D rc2i = FromArray(M0ReferenceData.C2tcioRc2i);
        Matrix3x3D rpom = FromArray(M0ReferenceData.C2tcioRpom);
        Matrix3x3D c2t = rpom * Matrix3x3D.R3Frame(M0ReferenceData.C2tcioEra) * rc2i;
        AddMatrixRow("① c2tcio", "rpom · R3Frame(era) · rc2i", c2t, M0ReferenceData.C2tcio, M0ReferenceData.C2tcioTol, "");

        // ② 전체 행렬 (Q-03: 1e-8)
        Matrix3x3D full = CoordinateSystemUtility.GCRS_To_ITRSMatrix(M0ReferenceData.C2t06aTt, M0ReferenceData.C2t06aXp,
                                                                    M0ReferenceData.C2t06aYp, M0ReferenceData.C2t06aUt1MinusUtc);
        AddMatrixRow("② c2t06a (TT = UT1 = MJD 53736.0)", "GCRS_To_ITRSMatrix", full, M0ReferenceData.C2t06a, TolFullMatrix,
                     "모델 차이(IAU 2000B, s 근사)가 예상보다 큼. 채점에서 확인");

        // ③ 시각 해상도: UT1 = TT 가 되게 UT1 − UTC 를 주면 정확한 Tu 는 ttSecond / 86400
        double ttOff = M0ReferenceData.C2t06aTt + 0.0004;
        Matrix3x3D viaUtc = CoordinateSystemUtility.GCRS_To_TIRSMatrix(ttOff, M0ReferenceData.C2t06aUt1MinusUtc);
        Matrix3x3D exact = Matrix3x3D.R3Frame(CoordinateSystemUtility.ERA(ttOff / 86400.0)) * CoordinateSystemUtility.CMatrix(ttOff);
        double dRes = MaxDiff(ToArray(viaUtc), ToArray(exact));
        report.Add("M0-09", "③ 시각 해상도: ttSecond = 189345600.0004 s, GCRS_To_TIRSMatrix 와 정확한 Tu 의 R3·C", "기준",
                   "R3Frame(ERA(tt/86400)) · CMatrix(tt)", Sci(dRes), Sci(TolFullMatrix), dRes <= TolFullMatrix,
                   "추정: TTSecondsToUtc 의 ms 반올림으로 0.4 ms 를 잃음 (정답지 H-08). 채점에서 확인");

        AssertRowsPass(start);
    }

    void AddScalarRow(string item, double got, double want, double tol)
    {
        double d = Math.Abs(got - want);
        report.Add("M0-09", item, "기준", "ERFA: " + Rt(want), Rt(got) + " (차 " + Sci(d) + ")", Sci(tol), d <= tol);
    }

    void AddMatrixRow(string item, string function, Matrix3x3D got, double[] want, double tol, string cause)
    {
        double d = MaxDiff(ToArray(got), want);
        report.Add("M0-09", item + ", " + function, "기준", "ERFA 3×3", "원소별 최대 차 " + Sci(d), Sci(tol), d <= tol, cause);
    }

    // ───────────────────────── M0-10·11 ─────────────────────────

    [Test]
    public void M0_10_11_FrameRoundTripAndOrthogonality()
    {
        int start = report.Rows.Count;
        Random rng = new Random(SeedFrame);
        double tenYears = 10.0 * 365.25 * 86400.0;
        double worstR = 0.0, worstV = 0.0, worstOrth = 0.0, worstDet = 0.0;

        for (int i = 0; i < FrameCount; i++)
        {
            double tt = Uniform(rng, 0.0, tenYears);
            double xp = Uniform(rng, -1e-6, 1e-6);
            double yp = Uniform(rng, -1e-6, 1e-6);
            double dut1 = Uniform(rng, -0.9, 0.9);
            Vector3D r = new Vector3D(Uniform(rng, -8000.0, 8000.0), Uniform(rng, -8000.0, 8000.0), Uniform(rng, -8000.0, 8000.0));
            Vector3D v = new Vector3D(Uniform(rng, -8.0, 8.0), Uniform(rng, -8.0, 8.0), Uniform(rng, -8.0, 8.0));

            var itrs = CoordinateSystemUtility.GCRS_To_ITRS(tt, r, v, xp, yp, dut1);
            var back = CoordinateSystemUtility.ITRS_To_GCRS(tt, itrs.r, itrs.v, xp, yp, dut1);
            worstR = Math.Max(worstR, (back.r - r).Magnitude() / r.Magnitude());
            worstV = Math.Max(worstV, (back.v - v).Magnitude() / v.Magnitude());

            Matrix3x3D m = CoordinateSystemUtility.GCRS_To_ITRSMatrix(tt, xp, yp, dut1);
            worstOrth = Math.Max(worstOrth, OrthogonalityError(m));
            worstDet = Math.Max(worstDet, Math.Abs(Det(m) - 1.0));
        }
        Matrix3x3D c2t = CoordinateSystemUtility.GCRS_To_ITRSMatrix(M0ReferenceData.C2t06aTt, M0ReferenceData.C2t06aXp,
                                                                   M0ReferenceData.C2t06aYp, M0ReferenceData.C2t06aUt1MinusUtc);
        worstOrth = Math.Max(worstOrth, OrthogonalityError(c2t));
        worstDet = Math.Max(worstDet, Math.Abs(Det(c2t) - 1.0));

        report.Add("M0-10", "GCRS → ITRS → GCRS 위치 (" + FrameCount + "개, TT 2000~2010)", "왕복", "입력 r", "상대 " + Sci(worstR), Sci(TolStateRel), worstR <= TolStateRel);
        report.Add("M0-10", "GCRS → ITRS → GCRS 속도", "왕복", "입력 v", "상대 " + Sci(worstV), Sci(TolStateRel), worstV <= TolStateRel);
        report.Add("M0-11", "GCRS_To_ITRSMatrix 의 max |RᵀR − I| (" + (FrameCount + 1) + "개)", "성질", "0", Sci(worstOrth), Sci(TolOrthogonal), worstOrth <= TolOrthogonal);
        report.Add("M0-11", "GCRS_To_ITRSMatrix 의 max |det R − 1|", "성질", "0", Sci(worstDet), Sci(TolOrthogonal), worstDet <= TolOrthogonal);
        AssertRowsPass(start);
    }

    // ───────────────────────── 도우미 ─────────────────────────

    /// <summary>최대 ulp 거리와 최대 절대오차를 모은다</summary>
    sealed class ErrorStat
    {
        public long MaxUlp;
        public double MaxAbs;
        public double WorstInput;

        public void Add(double got, double want, double input)
        {
            long u = UlpDistance(got, want);
            if (u > MaxUlp) { MaxUlp = u; WorstInput = input; }
            double a = Math.Abs(got - want);
            if (a > MaxAbs) MaxAbs = a;
        }
    }

    /// <summary>정답지 식 (2.1): 비트열을 부호에 맞춰 단조 정수로 바꾼 뒤 차의 절댓값</summary>
    static long UlpDistance(double a, double b)
    {
        return Math.Abs(Ordinal(a) - Ordinal(b));
    }

    static long Ordinal(double v)
    {
        long bits = BitConverter.DoubleToInt64Bits(v);
        return bits >= 0 ? bits : -(bits & long.MaxValue);
    }

    static double Uniform(Random rng, double lo, double hi) { return lo + (hi - lo) * rng.NextDouble(); }

    /// <summary>각 차이를 (−π, π] 로 감싼다 (기준 쪽 계산이라 System.Math 사용)</summary>
    static double WrapDiff(double x)
    {
        double twoPi = 2.0 * Math.PI;
        return x - twoPi * Math.Floor((x + Math.PI) / twoPi);
    }

    static double[] ToArray(Matrix3x3D m)
    {
        return new double[] { m.m00, m.m01, m.m02, m.m10, m.m11, m.m12, m.m20, m.m21, m.m22 };
    }

    static Matrix3x3D FromArray(double[] a)
    {
        return new Matrix3x3D(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8]);
    }

    static double MaxDiff(double[] a, double[] b)
    {
        double worst = 0.0;
        for (int i = 0; i < 9; i++) worst = Math.Max(worst, Math.Abs(a[i] - b[i]));
        return worst;
    }

    static double OrthogonalityError(Matrix3x3D m)
    {
        double[] rtr = ToArray(m.Transpose() * m);
        double worst = 0.0;
        for (int i = 0; i < 9; i++) worst = Math.Max(worst, Math.Abs(rtr[i] - (i % 4 == 0 ? 1.0 : 0.0)));
        return worst;
    }

    static double Det(Matrix3x3D m)
    {
        return m.m00 * (m.m11 * m.m22 - m.m12 * m.m21)
             - m.m01 * (m.m10 * m.m22 - m.m12 * m.m20)
             + m.m02 * (m.m10 * m.m21 - m.m11 * m.m20);
    }

    static string Stamp(int y, int m, int d, int h, int mi, double s)
    {
        return y + "-" + m.ToString("00", CultureInfo.InvariantCulture) + "-" + d.ToString("00", CultureInfo.InvariantCulture) + " "
             + h.ToString("00", CultureInfo.InvariantCulture) + ":" + mi.ToString("00", CultureInfo.InvariantCulture) + ":" + s.ToString("00.###", CultureInfo.InvariantCulture);
    }

    void AssertRowsPass(int startIndex)
    {
        string failed = "";
        for (int i = startIndex; i < report.Rows.Count; i++)
            if (!report.Rows[i].Pass) failed += "\n  " + report.Rows[i].Id + " " + report.Rows[i].Item + " : " + report.Rows[i].Measured;
        Assert.IsTrue(failed.Length == 0, "FAIL 판정 줄:" + failed);
    }

    static string Sci(double x) { return x.ToString("0.00E+00", CultureInfo.InvariantCulture); }
    static string Rt(double x) { return x.ToString("R", CultureInfo.InvariantCulture); }
    static string Num(double x, int digits) { return x.ToString("G" + digits, CultureInfo.InvariantCulture); }
    static string Fix(double x, int digits) { return x.ToString("F" + digits, CultureInfo.InvariantCulture); }
}
