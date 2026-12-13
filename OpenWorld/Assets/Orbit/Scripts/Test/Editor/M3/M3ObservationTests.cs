using System;
using System.Globalization;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// M3 지상 관측 기하 검증. 기준값·허용오차는 docs/m3-answer-key.md 5장을 따른다.
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M3_<시각>.md, .csv, _series.csv
/// System.Math 는 기준값 쪽 계산(각도 환산, 차이의 로그)에만 쓴다 (Q-02).
/// </summary>
[TestFixture]
public class M3ObservationTests
{
    // ── 판정 기준 (정답지 5장) ──
    const double TolStationKm = 1e-9;          // M3-01 ① 45자리 기준값 대비, 성분별
    const double TolHandKm = 0.005;            // M3-01 ② 사용자 손계산 대비, 성분별
    const double TolRoundTripRad = 1e-12;      // M3-02 위도·경도
    const double TolRoundTripKm = 1e-9;        // M3-02 고도
    const double TolEquatorKm = 1e-12;         // M3-03
    const double TolPoleKm = 1e-12;            // M3-04
    const double TolZenithRad = 1e-9;          // M3-05
    const double TolHorizonRad = 1e-12;        // M3-06
    const double TolAngleDeg = 1e-10;          // M3-07 Az·El
    const double TolRangeRel = 1e-12;          // M3-07 ρ
    const double TolRangeRateKmS = 1e-11;      // M3-07 ρ̇
    const double TolDiffOrder = 0.15;          // M3-08 (log₂ 오차 비 = 2 ± 0.15)
    const double TolTcaRangeRate = 1e-6;       // M3-09 (1 mm/s)
    const double TolPathRel = 1e-12;           // M3-10

    const double Deg = Math.PI / 180.0;

    // M3-08 차분 간격 [s], M3-09 탐색 구간 [s] (정답지 5장)
    const double DiffStep1 = 10.0;
    const double DiffStep2 = 5.0;
    const double TcaSearchStart = 13150.0;
    const double TcaSearchEnd = 13250.0;

    // M3-10 (정답지 5장): ORB-A 1일을 86.4 s 간격 1000개, TT = 8.5e8 s + t
    const int PathSampleCount = 1000;
    const double PathSampleStep = 86.4;
    const double PathTtOffset = 8.5e8;
    // 0 이 아닌 EOP: xp = 0.1″, yp = 0.3″ (라디안으로 넘김), UT1 − UTC = −0.05 s
    //   CoordinateSystemUtility.GCRS_To_ITRS 의 인자 규약: xp·yp 는 rad, ut1MinusUtc 는 s
    const double EopXpArcsec = 0.1;
    const double EopYpArcsec = 0.3;
    const double EopUt1MinusUtc = -0.05;

    // 통과 궤적 기록 (그림용): 세 번째 통과 t = 12890~13520 s (정답지 1.3절)
    const double PassStart = 12890.0;
    const double PassEnd = 13520.0;
    const double PassStep = 10.0;

    VerificationReport report;
    GroundStation station;
    Orbit orbitA;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M3", "지상 관측 기하");
        report.AddRunInfo("상수 세트", "WGS84 a = 6378.137 km, f = 1/298.257223563 (지상국). μ = 398600.4418 km³/s², Rₑ = 6378.1363 km (궤도). ωₑ = 7.292115146706979e-5 rad/s");
        report.AddRunInfo("지상국", "φ = 36°, λ = 127°, h = 0 km (WGS84)");
        report.AddRunInfo("위성 궤적", "M1 ORB-A 해석해(Orbit.StateAt)를 단순 지구 회전 R3(ωₑ t), θ₀ = 0 으로 ECEF 에 옮김. CASE-1 = t 13150 s");
        report.AddRunInfo("역변환", "반복법 |Δφ| < 1e-15 rad, 최대 20회. |φ| > 45° 이면 고도를 z 식으로 계산");
        report.AddRunInfo("M3-10 경로", "CoordinateSystemUtility.GCRS_To_ITRS → GroundStation.Observe → PositionFrom → ITRS_To_GCRS. TT = 8.5e8 s + t. EOP 두 벌: 모두 0 / xp = 0.1″, yp = 0.3″, UT1 − UTC = −0.05 s");
        report.AddRunInfo("기준값", "docs/m3-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M3/M3ReferenceData.cs (자동 생성)");

        station = new GroundStation(new Geodetic(M3ReferenceData.StationLatDeg * Deg, M3ReferenceData.StationLonDeg * Deg,
                                                 M3ReferenceData.StationHeight));
        orbitA = MakeOrbitA();
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        Debug.Log("M3 결과 파일: " + path);
    }

    // ───────────────────────── M3-01 ─────────────────────────
    [Test]
    public void M3_01_GeodeticToEcef()
    {
        int start = report.Rows.Count;
        Vector3D got = station.Position;
        Vector3D want = new Vector3D(M3ReferenceData.StationX, M3ReferenceData.StationY, M3ReferenceData.StationZ);
        Vector3D hand = new Vector3D(M3ReferenceData.HandX, M3ReferenceData.HandY, M3ReferenceData.HandZ);

        double worst = MaxComponent(got - want);
        report.Add("M3-01", "측지 → ECEF (36°, 127°, 0) vs 45자리 기준값", "기준",
                   "(" + Num(want.x, 15) + ", " + Num(want.y, 15) + ", " + Num(want.z, 15) + ") km",
                   "(" + Num(got.x, 15) + ", " + Num(got.y, 15) + ", " + Num(got.z, 15) + ") km, 성분 최대 차이 " + Sci(worst) + " km",
                   "성분별 " + Sci(TolStationKm) + " km", worst <= TolStationKm);

        double worstHand = MaxComponent(got - hand);
        report.Add("M3-01", "측지 → ECEF (36°, 127°, 0) vs 사용자 손계산", "기준",
                   "(" + Fix(hand.x, 2) + ", " + Fix(hand.y, 2) + ", " + Fix(hand.z, 2) + ") km",
                   "성분 최대 차이 " + Fix(worstHand, 6) + " km", "성분별 " + Fix(TolHandKm, 3) + " km", worstHand <= TolHandKm);
        AssertRowsPass(start);
    }

    // ───────────────────────── M3-02 ─────────────────────────
    [Test]
    public void M3_02_GeodeticRoundTrip()
    {
        int start = report.Rows.Count;
        double[] latitudes = LatitudeGrid();
        double[] heights = { -1.0, 0.0, 400.0, 1000.0 };
        double worstLat = 0.0, worstLon = 0.0, worstH = 0.0;
        string worstLatCase = "", worstLonCase = "", worstHCase = "";
        int count = 0;

        for (int i = 0; i < latitudes.Length; i++)
        {
            double latDeg = latitudes[i];
            bool pole = Math.Abs(latDeg) == 90.0;
            double worstAtThisLat = 0.0;
            for (int lonDeg = -180; lonDeg <= 135; lonDeg += 45)
            {
                for (int k = 0; k < heights.Length; k++)
                {
                    Geodetic input = new Geodetic(latDeg * Deg, lonDeg * Deg, heights[k]);
                    Geodetic back = GeodeticConverter.EcefToWgs84(GeodeticConverter.Wgs84ToEcef(input));
                    count++;

                    double dLat = Math.Abs(back.Latitude - input.Latitude);
                    double dH = Math.Abs(back.Height - input.Height);
                    string tag = "φ = " + Num(latDeg, 8) + "°, λ = " + lonDeg + "°, h = " + Num(heights[k], 6) + " km";
                    if (dLat > worstLat) { worstLat = dLat; worstLatCase = tag; }
                    if (dH > worstH) { worstH = dH; worstHCase = tag; }
                    if (dLat > worstAtThisLat) worstAtThisLat = dLat;
                    if (!pole)   // 극에서는 경도가 정의되지 않아 비교하지 않음 (정답지 5장)
                    {
                        double dLon = Math.Abs(WrapToPi(back.Longitude - input.Longitude));
                        if (dLon > worstLon) { worstLon = dLon; worstLonCase = tag; }
                    }
                }
            }
            report.AddSeriesPoint("M3-02 lat_err_rad", "max over λ, h", latDeg, worstAtThisLat);
        }

        string grid = "격자 " + count + "점 (위도 " + latitudes.Length + " × 경도 8 × 고도 4)";
        report.Add("M3-02", "ECEF → 측지 왕복: 위도 (" + grid + ")", "왕복", "입력 φ",
                   "최대 " + Sci(worstLat) + " rad (" + (worstLatCase.Length > 0 ? worstLatCase : "모두 0") + ")",
                   Sci(TolRoundTripRad) + " rad", worstLat <= TolRoundTripRad);
        report.Add("M3-02", "ECEF → 측지 왕복: 경도 (극 제외)", "왕복", "입력 λ",
                   "최대 " + Sci(worstLon) + " rad (" + (worstLonCase.Length > 0 ? worstLonCase : "모두 0") + ")",
                   Sci(TolRoundTripRad) + " rad", worstLon <= TolRoundTripRad);
        report.Add("M3-02", "ECEF → 측지 왕복: 고도", "왕복", "입력 h",
                   "최대 " + Sci(worstH) + " km (" + (worstHCase.Length > 0 ? worstHCase : "모두 0") + ")",
                   Sci(TolRoundTripKm) + " km", worstH <= TolRoundTripKm);
        AssertRowsPass(start);
    }

    /// <summary>위도 −90°~90° 5° 간격 37개와 ±89.9999°, ±0.0001° (정답지 5장)</summary>
    static double[] LatitudeGrid()
    {
        double[] grid = new double[41];
        int n = 0;
        for (int d = -90; d <= 90; d += 5) grid[n++] = d;
        grid[n++] = -89.9999;
        grid[n++] = 89.9999;
        grid[n++] = -0.0001;
        grid[n++] = 0.0001;
        return grid;
    }

    // ───────────────────────── M3-03 ─────────────────────────
    [Test]
    public void M3_03_EquatorRadius()
    {
        int start = report.Rows.Count;
        double[] longitudes = { 0.0, 45.0, 127.0 };
        for (int k = 0; k < longitudes.Length; k++)
        {
            Vector3D r = GeodeticConverter.Wgs84ToEcef(new Geodetic(0.0, longitudes[k] * Deg, 0.0));
            double diff = Math.Abs(r.Magnitude() - EarthConstants.Wgs84SemiMajorAxis);
            report.Add("M3-03", "φ = 0, h = 0, λ = " + Num(longitudes[k], 4) + "°: ‖r‖ = a", "성질", "6378.137 km",
                       Num(r.Magnitude(), 17) + " km (차이 " + Sci(diff) + " km)", Sci(TolEquatorKm) + " km", diff <= TolEquatorKm);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M3-04 ─────────────────────────
    [Test]
    public void M3_04_PoleRadius()
    {
        int start = report.Rows.Count;
        double[] poles = { 90.0, -90.0 };
        for (int k = 0; k < poles.Length; k++)
        {
            Vector3D r = GeodeticConverter.Wgs84ToEcef(new Geodetic(poles[k] * Deg, M3ReferenceData.StationLonDeg * Deg, 0.0));
            double wantZ = Math.Sign(poles[k]) * M3ReferenceData.PolarRadius;
            double worst = Math.Max(Math.Max(Math.Abs(r.x), Math.Abs(r.y)), Math.Abs(r.z - wantZ));
            report.Add("M3-04", "φ = " + Num(poles[k], 3) + "° (λ = 127°): x = y = 0, z = " + (poles[k] > 0 ? "+" : "−") + "b", "성질",
                       "(0, 0, " + Num(wantZ, 15) + ") km",
                       "(" + Sci(r.x) + ", " + Sci(r.y) + ", " + Num(r.z, 15) + ") km, 최대 차이 " + Sci(worst) + " km",
                       Sci(TolPoleKm) + " km", worst <= TolPoleKm);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M3-05 ─────────────────────────
    [Test]
    public void M3_05_ZenithElevation()
    {
        int start = report.Rows.Count;
        Vector3D sat = station.Position + station.UpAxis * 500.0;
        Observation o = station.Observe(sat, Vector3D.Zero);
        double diff = Math.Abs(o.Elevation - Math.PI / 2.0);
        report.Add("M3-05", "지상국 천정 500 km 위: El = 90°", "성질", "90°",
                   Num(o.Elevation / Deg, 17) + "° (차이 " + Sci(diff) + " rad)", Sci(TolZenithRad) + " rad", diff <= TolZenithRad);
        AssertRowsPass(start);
    }

    // ───────────────────────── M3-06 ─────────────────────────
    [Test]
    public void M3_06_HorizonAzimuth()
    {
        int start = report.Rows.Count;
        AddHorizonRows("북쪽", station.NorthAxis, 0.0);
        AddHorizonRows("동쪽", station.EastAxis, Math.PI / 2.0);
        AssertRowsPass(start);
    }

    void AddHorizonRows(string name, Vector3D axis, double wantAz)
    {
        Observation o = station.Observe(station.Position + axis * 1000.0, Vector3D.Zero);
        double dAz = Math.Abs(WrapToPi(o.Azimuth - wantAz));    // 0° 와 360° 를 같은 각으로 본다
        double dEl = Math.Abs(o.Elevation);
        report.Add("M3-06", name + " 지평선 방향 1000 km: Az = " + Num(wantAz / Deg, 3) + "°", "성질", Num(wantAz / Deg, 3) + "°",
                   Num(o.Azimuth / Deg, 17) + "° (차이 " + Sci(dAz) + " rad)", Sci(TolHorizonRad) + " rad", dAz <= TolHorizonRad);
        report.Add("M3-06", name + " 지평선 방향 1000 km: El = 0°", "성질", "0°",
                   Sci(o.Elevation) + " rad", Sci(TolHorizonRad) + " rad", dEl <= TolHorizonRad);
    }

    // ───────────────────────── M3-07 ─────────────────────────
    [Test]
    public void M3_07_ReferenceCase()
    {
        int start = report.Rows.Count;
        Vector3D r = new Vector3D(M3ReferenceData.CaseRx, M3ReferenceData.CaseRy, M3ReferenceData.CaseRz);
        Vector3D v = new Vector3D(M3ReferenceData.CaseVx, M3ReferenceData.CaseVy, M3ReferenceData.CaseVz);
        Observation o = station.Observe(r, v);

        double dAzDeg = Math.Abs(WrapToPi(o.Azimuth - M3ReferenceData.CaseAzimuth)) / Deg;
        double dElDeg = Math.Abs(o.Elevation - M3ReferenceData.CaseElevation) / Deg;
        double rangeRel = Math.Abs(o.Range - M3ReferenceData.CaseRange) / M3ReferenceData.CaseRange;
        double dRate = Math.Abs(o.RangeRate - M3ReferenceData.CaseRangeRate);

        report.Add("M3-07", "CASE-1 방위각 Az", "기준", Num(M3ReferenceData.CaseAzimuth / Deg, 15) + "°",
                   Num(o.Azimuth / Deg, 15) + "° (차이 " + Sci(dAzDeg) + "°)", Sci(TolAngleDeg) + "°", dAzDeg <= TolAngleDeg);
        report.Add("M3-07", "CASE-1 고각 El", "기준", Num(M3ReferenceData.CaseElevation / Deg, 15) + "°",
                   Num(o.Elevation / Deg, 15) + "° (차이 " + Sci(dElDeg) + "°)", Sci(TolAngleDeg) + "°", dElDeg <= TolAngleDeg);
        report.Add("M3-07", "CASE-1 거리 ρ", "기준", Num(M3ReferenceData.CaseRange, 15) + " km",
                   Num(o.Range, 15) + " km (상대 " + Sci(rangeRel) + ")", "상대 " + Sci(TolRangeRel), rangeRel <= TolRangeRel);
        report.Add("M3-07", "CASE-1 거리변화율 ρ̇", "기준", Num(M3ReferenceData.CaseRangeRate, 15) + " km/s",
                   Num(o.RangeRate, 15) + " km/s (차이 " + Sci(dRate) + " km/s)", Sci(TolRangeRateKmS) + " km/s", dRate <= TolRangeRateKmS);

        // 판정 밖 기록: 받아쓰기 궤적(Orbit.StateAt + 단순 지구 회전)이 표 3 의 ECEF 입력을 재현하는가
        StateVector ecef = EcefAt(M3ReferenceData.CaseTime);
        report.AddObservation("CASE-1 입력 재현: Orbit.StateAt + SimpleEarthRotation 으로 만든 ECEF 상태와 표 3 의 차이 위치 "
            + Sci((ecef.Position - r).Magnitude()) + " km, 속도 " + Sci((ecef.Velocity - v).Magnitude()) + " km/s.");
        AssertRowsPass(start);
    }

    // ───────────────────────── M3-08 ─────────────────────────
    [Test]
    public void M3_08_RangeRateVsDifference()
    {
        int start = report.Rows.Count;
        double t = M3ReferenceData.CaseTime;
        double analytic = ObserveAt(t).RangeRate;
        double e1 = Math.Abs(CentralDifference(t, DiffStep1) - analytic);
        double e2 = Math.Abs(CentralDifference(t, DiffStep2) - analytic);
        double order = Math.Log(e1 / e2, 2.0);
        report.Add("M3-08", "CASE-1 ρ̇ 해석식 vs ρ(t) 중심차분 차수 (h = 10, 5 s)", "성질", "이론 2",
                   "log₂ 오차 비 " + Fix(order, 4) + " / 오차 " + Sci(e1) + ", " + Sci(e2) + " km/s (ρ̇ = " + Num(analytic, 12) + " km/s)",
                   "±" + Fix(TolDiffOrder, 2), Math.Abs(order - 2.0) <= TolDiffOrder);
        AssertRowsPass(start);
    }

    double CentralDifference(double t, double h)
    {
        return (ObserveAt(t + h).Range - ObserveAt(t - h).Range) / (2.0 * h);
    }

    // ───────────────────────── M3-09 ─────────────────────────
    [Test]
    public void M3_09_RangeRateAtClosestApproach()
    {
        int start = report.Rows.Count;
        double tca = GoldenSectionMinimumRange(TcaSearchStart, TcaSearchEnd);
        Observation o = ObserveAt(tca);
        double rate = Math.Abs(o.RangeRate);
        report.Add("M3-09", "거리 최소 시각의 ρ̇ (13150~13250 s 황금분할)", "성질", "0",
                   Sci(o.RangeRate) + " km/s (t = " + Num(tca, 15) + " s)", Sci(TolTcaRangeRate) + " km/s", rate <= TolTcaRangeRate);
        report.AddObservation("TCA: 황금분할 결과 t = " + Num(tca, 15) + " s, ρ = " + Num(o.Range, 15) + " km. 정답지 표 4 참고값 t = "
            + Num(M3ReferenceData.TcaTime, 15) + " s, ρ = " + Num(M3ReferenceData.TcaRange, 15) + " km (차이 " + Sci(tca - M3ReferenceData.TcaTime)
            + " s, " + Sci(o.Range - M3ReferenceData.TcaRange) + " km).");

        // 그림용: 세 번째 통과의 관측량
        for (double t = PassStart; t <= PassEnd; t += PassStep)
        {
            Observation p = ObserveAt(t);
            report.AddSeriesPoint("M3 pass range_km", "pass3", t, p.Range);
            report.AddSeriesPoint("M3 pass range_rate_kms", "pass3", t, p.RangeRate);
            report.AddSeriesPoint("M3 pass azimuth_deg", "pass3", t, p.Azimuth / Deg);
            report.AddSeriesPoint("M3 pass elevation_deg", "pass3", t, p.Elevation / Deg);
        }
        AssertRowsPass(start);
    }

    /// <summary>
    /// [lo, hi] 에서 ρ(t) 가 최소인 시각을 황금분할로 찾는다.
    /// 구간이 1e-9 s 보다 좁아지거나 200 회를 넘으면 멈춘다. 최소 근처에서 ρ 는 평평해 ρ 의 반올림(약 1e-13 km)이
    /// 시각 약 2e-6 s 의 흔들림을 만든다. 그만큼의 ρ̇ 는 약 2e-7 km/s 로 M3-09 기준 1e-6 안이다.
    /// </summary>
    double GoldenSectionMinimumRange(double lo, double hi)
    {
        double ratio = (Math.Sqrt(5.0) - 1.0) / 2.0;   // 0.618…
        double x1 = hi - ratio * (hi - lo);
        double x2 = lo + ratio * (hi - lo);
        double f1 = ObserveAt(x1).Range;
        double f2 = ObserveAt(x2).Range;
        for (int iter = 0; iter < 200 && hi - lo > 1e-9; iter++)
        {
            if (f1 < f2)
            {
                hi = x2; x2 = x1; f2 = f1;
                x1 = hi - ratio * (hi - lo);
                f1 = ObserveAt(x1).Range;
            }
            else
            {
                lo = x1; x1 = x2; f1 = f2;
                x2 = lo + ratio * (hi - lo);
                f2 = ObserveAt(x2).Range;
            }
        }
        return 0.5 * (lo + hi);
    }

    // ───────────────────────── M3-10 ─────────────────────────
    [Test]
    public void M3_10_ObservationPathRoundTrip()
    {
        int start = report.Rows.Count;
        AddPathRows("EOP 모두 0", 0.0, 0.0, 0.0);
        AddPathRows("EOP xp = 0.1″, yp = 0.3″, UT1 − UTC = −0.05 s",
                    EopXpArcsec * ConstUtility.AngleSecondToRad, EopYpArcsec * ConstUtility.AngleSecondToRad, EopUt1MinusUtc);
        AssertRowsPass(start);
    }

    void AddPathRows(string label, double xp, double yp, double ut1MinusUtc)
    {
        double worstPos = 0.0, worstVel = 0.0;
        double worstPosTime = 0.0, worstVelTime = 0.0;
        for (int k = 0; k < PathSampleCount; k++)
        {
            double t = k * PathSampleStep;
            double tt = PathTtOffset + t;
            StateVector g = orbitA.StateAt(t);

            // 위치: GCRS → ITRS → (ρ, Az, El) → ITRS → GCRS
            // 변환 함수가 (r, v) 튜플을 돌려주므로 튜플 변수로 받는다
            (Vector3D r, Vector3D v) itrs = CoordinateSystemUtility.GCRS_To_ITRS(tt, g.Position, g.Velocity, xp, yp, ut1MinusUtc);
            Observation o = station.Observe(itrs.r, itrs.v);
            Vector3D rBack = station.PositionFrom(o.Range, o.Azimuth, o.Elevation);
            (Vector3D r, Vector3D v) gcrsFromObs = CoordinateSystemUtility.ITRS_To_GCRS(tt, rBack, itrs.v, xp, yp, ut1MinusUtc);
            double posRel = (gcrsFromObs.r - g.Position).Magnitude() / g.Position.Magnitude();
            if (posRel > worstPos) { worstPos = posRel; worstPosTime = t; }

            // 속도: GCRS → ITRS → GCRS 왕복만 판정 (정답지 5장)
            (Vector3D r, Vector3D v) gcrsDirect = CoordinateSystemUtility.ITRS_To_GCRS(tt, itrs.r, itrs.v, xp, yp, ut1MinusUtc);
            double velRel = (gcrsDirect.v - g.Velocity).Magnitude() / g.Velocity.Magnitude();
            if (velRel > worstVel) { worstVel = velRel; worstVelTime = t; }
        }
        report.Add("M3-10", label + ": 위치 GCRS → ITRS → (ρ, Az, El) → ITRS → GCRS (" + PathSampleCount + "점)", "왕복", "입력 GCRS 위치",
                   "최대 상대 " + Sci(worstPos) + " (t = " + Num(worstPosTime, 6) + " s)", "상대 " + Sci(TolPathRel), worstPos <= TolPathRel);
        report.Add("M3-10", label + ": 속도 GCRS → ITRS → GCRS (" + PathSampleCount + "점)", "왕복", "입력 GCRS 속도",
                   "최대 상대 " + Sci(worstVel) + " (t = " + Num(worstVelTime, 6) + " s)", "상대 " + Sci(TolPathRel), worstVel <= TolPathRel);
    }

    // ───────────────────────── 도움 함수 ─────────────────────────
    /// <summary>ORB-A (M1 정답지 1.2절): 원궤도, 근지점 고도 400 km, i = 51.6°, Ω = 30°, 승교점 출발</summary>
    static Orbit MakeOrbitA()
    {
        M1ReferenceData.OrbitCase c = M1ReferenceData.Cases[0];
        OrbitalElements oe = new OrbitalElements
        {
            p = c.P, e = c.E,
            i = M1ReferenceData.InclinationDeg * Deg,
            raan = M1ReferenceData.RaanDeg * Deg,
            argp = c.ArgpDeg * Deg,
            nu = 0.0
        };
        return new Orbit(EarthConstants.TwoBodyEarth, oe, 0.0);
    }

    StateVector EcefAt(double t)
    {
        return SimpleEarthRotation.InertialToEcef(t, orbitA.StateAt(t));
    }

    Observation ObserveAt(double t)
    {
        StateVector s = EcefAt(t);
        return station.Observe(s.Position, s.Velocity);
    }

    static double MaxComponent(Vector3D d)
    {
        return Math.Max(Math.Max(Math.Abs(d.x), Math.Abs(d.y)), Math.Abs(d.z));
    }

    /// <summary>각 차이를 (−π, π] 로 감싼다. 0° 와 360° 를 같은 각으로 보기 위함</summary>
    static double WrapToPi(double x)
    {
        double twoPi = 2.0 * Math.PI;
        double y = x - twoPi * Math.Floor((x + Math.PI) / twoPi);
        return y;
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
