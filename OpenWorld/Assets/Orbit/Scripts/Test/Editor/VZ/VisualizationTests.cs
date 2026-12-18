using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// 궤도 예측 시각화(OrbitCalculate 장면) 계산부의 통합 검증.
/// 대상: Visualization/OrbitPredictionModel.cs, Visualization/EkfTrackingDemo.cs (화면 코드 OrbitCalculateView 는 표시만 한다).
/// 원칙: 화면에 나오는 숫자가 M1~M7 에서 검증한 결과와 같은지 본다. 새 기준값은 만들지 않는다.
///  - VZ-01~03: 입력 → 궤도 → 지구 고정 좌표 연결 (M1 해석해, M7 SGP4·GMST82)
///  - VZ-04~06: 통과 예측과 비교 궤적이 M7 O-3·O-1, M6 참값과 같은가
///  - VZ-07~09: EKF 시연의 통계 일관성 (NIS 합·배치 잔차 J 의 카이제곱 99.73% 정확 분위수, M4~M6 과 같은 기준)
///  - VZ-10: 재현성
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/VZ_<시각>.md, .csv
/// 판정 기준은 12-18 사용자 검토로 확정했다 (계획서 Q-90~93).
/// System.Math 는 기준값 쪽 계산(케플러 해석해, 카이제곱 분위수, 비교용 제곱근·절댓값)에만 쓴다 (Q-02).
/// </summary>
[TestFixture]
public class VisualizationTests
{
    const double Deg = Math.PI / 180.0;

    // ── 판정 기준 ──
    const double TolRoundTripRel = 1e-12;     // VZ-01 (M1-03 과 같은 값)
    const double TolPositionKm = 1e-3;        // VZ-02 (M1-04 와 같은 값, 1 m)
    const double TolPassEdgeSec = 1.0;        // VZ-04 AOS·LOS (10 s 표본 사이 선형 보간)
    const double TolPassTcaSec = 1.0;         // VZ-04 TCA (에르미트 보간 + 황금분할)
    const double TolPassMaxElDeg = 0.01;      // VZ-04 최대 고각 (에르미트 보간 + 황금분할)
    // VZ-05 는 비트 동일 판정 (Q-90): 시험 쪽 궤적도 화면과 같은 10 s 출력으로 만든다
    const double TolFinalPosKm = 1e-7;        // VZ-06 (Q-91, M4-04 ②·M6-02 와 같은 값)
    // VZ-07~09 카이제곱 한쪽 꼬리 = 정규분포 3σ 바깥 한쪽 확률 (양쪽 합 0.27%, Q-92). m4_reference.py TAIL 과 같은 값
    const double ChiTail = 0.0013498980316301;

    // ── 장면 기본 설정 (OrbitCalculateView 기본값과 같음) ──
    const double OutputInterval = 10.0;
    const double StationLatDeg = 36.0, StationLonDeg = 127.0, MaskDeg = 10.0;
    const ulong Seed = 20261217;
    const double BTrue = 0.011;

    VerificationReport report;
    string issName, issLine1, issLine2;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("VZ", "궤도 예측 시각화 계산부 통합 검증");
        report.AddRunInfo("대상", "OrbitPredictionModel (입력 → 궤도 → 지구 고정 → 통과), EkfTrackingDemo (합성 관측 EKF·배치·항력 필터)");
        report.AddRunInfo("장면 기본값", "출력 간격 10 s, 24 시간, 지상국 36°N 127°E 높이 0, 최소 고각 10°. EKF: ρ σ 10 m, 각 σ 0.01°, 사전 σ 1 km / 1 m/s, 시드 20261217");
        report.AddRunInfo("ISS TLE", "docs/reference/m7/iss_25544.tle (M7 과 같은 파일)");
        report.AddRunInfo("통계 판정", "평균 NIS 의 95% 구간 3 ± 1.96 √(6/N) (자유도 3, N 갱신), 배치 J 의 95% 구간 (m − n) ± 1.96 √(2(m − n)). 정규 근사");

        string projectDir = Directory.GetParent(Application.dataPath).FullName;
        string[] lines = File.ReadAllLines(Path.Combine(projectDir, "docs", "reference", "m7", "iss_25544.tle"));
        issName = lines[0].Trim();
        issLine1 = lines[1];
        issLine2 = lines[2];
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        Debug.Log("VZ 결과 파일: " + path);
    }

    // ───────────────────────── 입력과 설정 ─────────────────────────

    static OrbitPredictionInput ElementsInput(double perigee, double apogee, bool j2)
    {
        OrbitPredictionInput input = new OrbitPredictionInput();
        input.PerigeeAltitude = perigee;
        input.ApogeeAltitude = apogee;
        input.InclinationDeg = 51.6;
        input.UseJ2 = j2;
        input.DurationHours = 24.0;
        input.OutputInterval = OutputInterval;
        input.StationLatitudeDeg = StationLatDeg;
        input.StationLongitudeDeg = StationLonDeg;
        input.MinElevationDeg = MaskDeg;
        input.BallisticCoefficient = BTrue;
        return input;
    }

    OrbitPredictionInput TleInput()
    {
        OrbitPredictionInput input = ElementsInput(400.0, 400.0, true);
        input.UseTle = true;
        input.TleName = issName;
        input.TleLine1 = issLine1;
        input.TleLine2 = issLine2;
        return input;
    }

    static EkfDemoSettings DemoSettings(DragFilterModel filter, bool batch)
    {
        EkfDemoSettings s = new EkfDemoSettings();
        s.SigmaRangeM = 10.0;
        s.SigmaAngleDeg = 0.01;
        s.PriorPositionSigmaM = 1000.0;
        s.PriorVelocitySigmaMps = 1.0;
        s.Seed = Seed;
        s.UseBatchInitialization = batch;
        s.FilterModel = filter;
        s.BPriorFraction = 0.02;
        return s;
    }

    // ───────────────────────── VZ-01~03 궤도와 좌표 연결 ─────────────────────────

    [Test]
    public void VZ_01_ElementsInputRoundTrip()
    {
        int start = report.Rows.Count;
        // 장면 기본(원궤도)과 타원 궤도. 각도가 정의되도록 타원은 ω, ν 를 0 이 아니게 준다
        OrbitPredictionInput[] cases = { ElementsInput(400.0, 400.0, true), ElementsInput(300.0, 2000.0, true) };
        cases[1].RaanDeg = 40.0;
        cases[1].ArgPerigeeDeg = 30.0;
        cases[1].TrueAnomalyDeg = 75.0;
        string[] labels = { "원궤도 400 km", "타원 300 × 2000 km" };

        for (int c = 0; c < cases.Length; c++)
        {
            OrbitPredictionModel model = new OrbitPredictionModel(cases[c]);
            OrbitalElements oe = OrbitConverter.ToElements(EarthConstants.TwoBodyEarth, model.InitialState());
            double a = oe.p / (1.0 - oe.e * oe.e);
            double rp = a * (1.0 - oe.e) - EarthConstants.Radius;
            double ra = a * (1.0 + oe.e) - EarthConstants.Radius;
            double worst = Rel(rp, cases[c].PerigeeAltitude);
            worst = Math.Max(worst, Rel(ra, cases[c].ApogeeAltitude));
            worst = Math.Max(worst, Rel(oe.i, cases[c].InclinationDeg * Deg));
            string detail = "근지점 고도 " + Fix(rp, 9) + " km, 원지점 고도 " + Fix(ra, 9) + " km, i " + Fix(oe.i / Deg, 9) + "°";
            if (c == 1)
            {
                worst = Math.Max(worst, Rel(oe.raan, cases[c].RaanDeg * Deg));
                worst = Math.Max(worst, Rel(oe.argp, cases[c].ArgPerigeeDeg * Deg));
                worst = Math.Max(worst, Rel(oe.nu, cases[c].TrueAnomalyDeg * Deg));
                detail += ", Ω " + Fix(oe.raan / Deg, 9) + "°, ω " + Fix(oe.argp / Deg, 9) + "°, ν " + Fix(oe.nu / Deg, 9) + "°";
            }
            report.Add("VZ-01", "입력 궤도요소 → 초기 상태 → 궤도요소 왕복 (" + labels[c] + ")", "판정", "입력값",
                       detail + ". 최대 상대 오차 " + Sci(worst), "상대 " + Sci(TolRoundTripRel), worst <= TolRoundTripRel);
        }
        AssertRowsPass(start);
    }

    [Test]
    public void VZ_02_TwoBodyOrbitAgainstKepler()
    {
        int start = report.Rows.Count;
        OrbitPredictionInput input = ElementsInput(300.0, 2000.0, false);
        input.ArgPerigeeDeg = 30.0;
        input.TrueAnomalyDeg = 75.0;
        OrbitPredictionModel model = new OrbitPredictionModel(input);

        // 기준: 케플러 방정식 해석해 (M1-02 와 같은 방법). 평균 근점 이각 M = M₀ + n t
        OrbitalElements oe0 = OrbitConverter.ToElements(EarthConstants.TwoBodyEarth, model.InitialState());
        double a = oe0.p / (1.0 - oe0.e * oe0.e);
        double n = Math.Sqrt(EarthConstants.Mu / (a * a * a));
        double e = oe0.e;
        double e0 = 2.0 * Math.Atan2(Math.Sqrt(1.0 - e) * Math.Sin(oe0.nu / 2.0), Math.Sqrt(1.0 + e) * Math.Cos(oe0.nu / 2.0));
        double m0 = e0 - e * Math.Sin(e0);

        double worst = 0.0, worstTime = 0.0;
        for (int k = 0; k < model.Times.Count; k++)
        {
            double t = model.Times[k];
            double ek = KeplerEquation.SolveElliptic(m0 + n * t, e);
            OrbitalElements oe = oe0;
            oe.nu = 2.0 * Math.Atan2(Math.Sqrt(1.0 + e) * Math.Sin(ek / 2.0), Math.Sqrt(1.0 - e) * Math.Cos(ek / 2.0));
            StateVector reference = OrbitConverter.ToState(EarthConstants.TwoBodyEarth, oe);
            double d = Distance(model.InertialStates[k].Position, reference.Position);
            if (d > worst) { worst = d; worstTime = t; }
        }
        report.Add("VZ-02", "2체 궤도선(RK45) vs 케플러 해석해, 타원 300 × 2000 km, 24 시간 " + model.Times.Count + " 표본", "판정", "해석해",
                   "최대 위치 차 " + Sci(worst) + " km (t = " + Fix(worstTime, 0) + " s)", Sci(TolPositionKm) + " km", worst <= TolPositionKm);
        AssertRowsPass(start);
    }

    [Test]
    public void VZ_03_TleModeEarthFixedWiring()
    {
        int start = report.Rows.Count;
        OrbitPredictionModel model = new OrbitPredictionModel(TleInput());
        TwoLineElement tle = TwoLineElement.Parse(issName, issLine1, issLine2);
        Sgp4Propagator sgp4 = new Sgp4Propagator(tle);

        // 모델 내부 경로와 별개로 SGP4 와 GMST82 를 직접 불러 같은 비트가 나오는지 본다
        int mismatchTeme = 0, mismatchPef = 0;
        for (int k = 0; k < model.Times.Count; k++)
        {
            double t = model.Times[k];
            Sgp4State s = sgp4.Propagate(t / 60.0);
            if (!SameBits(model.InertialStates[k].Position, s.Position) || !SameBits(model.InertialStates[k].Velocity, s.Velocity)) mismatchTeme++;
            double gmst = TemeConversion.Gmst82(tle.EpochJulianDayBase, tle.EpochDayOfYear + t / 86400.0);
            StateVector pef = model.EcefStateAt(k);
            if (!SameBits(pef.Position, TemeConversion.TemeToPefPosition(s.Position, gmst))
                || !SameBits(pef.Velocity, TemeConversion.TemeToPefVelocity(s.Position, s.Velocity, gmst))) mismatchPef++;
        }
        report.Add("VZ-03", "TLE 모드 궤적 = SGP4(t) (TEME), " + model.Times.Count + " 표본", "판정", "Sgp4Propagator 직접 호출",
                   "비트 불일치 " + mismatchTeme + "개", "0개", mismatchTeme == 0);
        report.Add("VZ-03", "TLE 모드 지구 고정 좌표 = TEME → PEF(GMST82(기점 + t))", "판정", "TemeConversion 직접 호출",
                   "비트 불일치 " + mismatchPef + "개", "0개", mismatchPef == 0);
        // 궤도요소 모드 (장면 기본): ECEF = SimpleEarthRotation(R₃(ωₑ t)) 를 직접 부른 값과 비트 동일 (Q-93)
        OrbitPredictionModel elements = new OrbitPredictionModel(ElementsInput(400.0, 400.0, true));
        int mismatchElements = 0;
        for (int k = 0; k < elements.Times.Count; k++)
        {
            StateVector expected = SimpleEarthRotation.InertialToEcef(elements.Times[k], elements.InertialStates[k]);
            StateVector got = elements.EcefStateAt(k);
            if (!SameBits(got.Position, expected.Position) || !SameBits(got.Velocity, expected.Velocity)) mismatchElements++;
        }
        report.Add("VZ-03", "궤도요소 모드 지구 고정 좌표 = SimpleEarthRotation(t), " + elements.Times.Count + " 표본", "판정", "SimpleEarthRotation 직접 호출",
                   "비트 불일치 " + mismatchElements + "개", "0개", mismatchElements == 0);

        double gmst0 = model.EarthRotationAngle(0.0);
        double gmstError = Math.Abs(gmst0 - M7ReferenceData.IssGmstDecimal);
        report.Add("VZ-03", "시각 0 의 지구 회전각 = ISS 기점 GMST", "판정", "M7 정답지 " + Rt(M7ReferenceData.IssGmstDecimal) + " rad",
                   Rt(gmst0) + " rad, 차 " + Sci(gmstError), "1e-12 rad (M7-06)", gmstError <= 1e-12);
        AssertRowsPass(start);
    }

    // ───────────────────────── VZ-04~06 통과 예측과 비교 궤적 ─────────────────────────

    [Test]
    public void VZ_04_PassTableAgainstM7()
    {
        int start = report.Rows.Count;
        OrbitPredictionModel model = new OrbitPredictionModel(TleInput());
        TwoLineElement tle = TwoLineElement.Parse(issName, issLine1, issLine2);
        Sgp4Propagator sgp4 = new Sgp4Propagator(tle);
        GroundStation station = new GroundStation(new Geodetic(StationLatDeg * Deg, StationLonDeg * Deg, 0.0));
        M7Comparison.PassPredictor predictor = new M7Comparison.PassPredictor(station, tle, MaskDeg * Deg, 0.0, 0.0);
        // 델리게이트는 M7 의 탐색 코드에 SGP4 위치를 넘기기 위해 쓴다 (M7_O3 과 같은 방식)
        M7Comparison.PositionAt bySgp4 = t => sgp4.Propagate(t / 60.0).Position;
        List<M7Comparison.Pass> reference = predictor.Find(bySgp4, model.EndTime, 10.0, 1e-3);

        report.Add("VZ-04", "통과 수 (ISS, 24 시간)", "판정", "M7 O-3 이분법 " + reference.Count + "회",
                   model.Passes.Count + "회", "같음", model.Passes.Count == reference.Count);
        int count = Math.Min(model.Passes.Count, reference.Count);
        double worstEdge = 0.0, worstTca = 0.0, worstEl = 0.0;
        for (int i = 0; i < count; i++)
        {
            PredictedPass p = model.Passes[i];
            M7Comparison.Pass r = reference[i];
            double dAos = p.AosTime - r.Aos, dLos = p.LosTime - r.Los, dTca = p.TcaTime - r.Tca;
            double dEl = p.MaxElevationDeg - r.MaxElevation / Deg;
            worstEdge = Math.Max(worstEdge, Math.Max(Math.Abs(dAos), Math.Abs(dLos)));
            worstTca = Math.Max(worstTca, Math.Abs(dTca));
            worstEl = Math.Max(worstEl, Math.Abs(dEl));
            report.AddObservation("VZ-04 통과 " + (i + 1) + ": 화면 − M7 AOS " + Fix(dAos, 3) + " s, TCA " + Fix(dTca, 3) + " s, LOS " + Fix(dLos, 3)
                                  + " s, 최대 고각 " + Fix(dEl, 4) + "° (M7 최대 고각 " + Fix(r.MaxElevation / Deg, 2) + "°)");
        }
        report.Add("VZ-04", "AOS·LOS (화면은 10 s 표본 선형 보간)", "판정", "M7 O-3 (1 ms 이분법)",
                   "최대 |차| " + Fix(worstEdge, 3) + " s", Fix(TolPassEdgeSec, 1) + " s", count > 0 && worstEdge <= TolPassEdgeSec);
        report.Add("VZ-04", "TCA (화면은 표본 사이 에르미트 보간 + 황금분할)", "판정", "M7 O-3 (황금분할)",
                   "최대 |차| " + Fix(worstTca, 3) + " s", Fix(TolPassTcaSec, 1) + " s", count > 0 && worstTca <= TolPassTcaSec);
        report.Add("VZ-04", "최대 고각", "판정", "M7 O-3",
                   "최대 |차| " + Fix(worstEl, 4) + "°", Fix(TolPassMaxElDeg, 2) + "°", count > 0 && worstEl <= TolPassMaxElDeg);
        AssertRowsPass(start);
    }

    [Test]
    public void VZ_05_TleComparisonOrbitAgainstM7()
    {
        int start = report.Rows.Count;
        OrbitPredictionModel model = new OrbitPredictionModel(TleInput());
        TwoLineElement tle = TwoLineElement.Parse(issName, issLine1, issLine2);
        Sgp4State s0 = new Sgp4Propagator(tle).Propagate(0.0);
        // 출력 간격만 화면과 같게(10 s) 하고 나머지는 M7 O-1 과 같은 설정. 10 s 와 60 s 출력의 차이는 적분기 성질이라 M1 이 다룬다 (Q-90)
        M7Comparison.NumericalTrajectory egm = new M7Comparison.NumericalTrajectory(
            new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2), new StateVector(s0.Position, s0.Velocity), model.EndTime, OutputInterval);

        int mismatch = 0;
        int count = Math.Min(model.ComparisonStates.Count, egm.Samples.Count);
        for (int k = 0; k < count; k++)
        {
            if (!SameBits(model.ComparisonStates[k].Position, egm.Samples[k].State.Position)
                || !SameBits(model.ComparisonStates[k].Velocity, egm.Samples[k].State.Velocity)) mismatch++;
        }
        int last = model.Times.Count - 1;
        Vector3D rsw = model.ComparisonMinusPrimaryRsw(last);
        report.Add("VZ-05", "TLE 모드 비교 궤적(분홍 선) = M7 O-1 수치 궤적 설정(EGM 상수, RK45, 10 s 출력), " + count + " 표본", "판정", "M7Comparison.NumericalTrajectory",
                   "비트 불일치 " + mismatch + "개 (표본 수 " + model.ComparisonStates.Count + " / " + egm.Samples.Count + ")", "0개",
                   mismatch == 0 && model.ComparisonStates.Count == egm.Samples.Count);
        report.AddObservation("VZ-05 화면 「수치 − SGP4」 24 시간: R " + Fix(rsw.x, 3) + ", S " + Fix(rsw.y, 3) + ", W " + Fix(rsw.z, 3)
                              + " km (|Δr| " + Fix(Math.Sqrt(rsw.x * rsw.x + rsw.y * rsw.y + rsw.z * rsw.z), 3) + " km). M7 O-1 의 24 h 값과 같아야 한다");
        AssertRowsPass(start);
    }

    [Test]
    public void VZ_06_DragOrbitAgainstM6Truth()
    {
        int start = report.Rows.Count;
        // M6 참값 초기 상태(M4 표 2)를 궤도요소로 바꿔 화면 입력으로 넣는다
        StateVector truth0 = new StateVector(new Vector3D(M4ReferenceData.TrueState[0], M4ReferenceData.TrueState[1], M4ReferenceData.TrueState[2]),
                                             new Vector3D(M4ReferenceData.TrueState[3], M4ReferenceData.TrueState[4], M4ReferenceData.TrueState[5]));
        OrbitalElements oe = OrbitConverter.ToElements(EarthConstants.TwoBodyEarth, truth0);
        double a = oe.p / (1.0 - oe.e * oe.e);
        OrbitPredictionInput input = ElementsInput(a * (1.0 - oe.e) - EarthConstants.Radius, a * (1.0 + oe.e) - EarthConstants.Radius, true);
        input.InclinationDeg = oe.i / Deg;
        input.RaanDeg = oe.raan / Deg;
        input.ArgPerigeeDeg = oe.argp / Deg;
        input.TrueAnomalyDeg = oe.nu / Deg;
        input.UseDrag = true;
        OrbitPredictionModel model = new OrbitPredictionModel(input);

        double start0 = Distance(model.InertialStates[0].Position, truth0.Position);
        int last = model.Times.Count - 1;
        Vector3D end = model.InertialStates[last].Position;
        double[] tf = M6ReferenceData.TrueFinalState;
        double endError = Distance(end, new Vector3D(tf[0], tf[1], tf[2]));
        report.AddObservation("VZ-06 입력 변환: M4 표 2 상태 → 근지점 " + Fix(input.PerigeeAltitude, 6) + " km, 원지점 " + Fix(input.ApogeeAltitude, 6)
                              + " km, i " + Fix(input.InclinationDeg, 6) + "°, Ω " + Fix(input.RaanDeg, 6) + "°, ω " + Fix(input.ArgPerigeeDeg, 6)
                              + "°, ν " + Fix(input.TrueAnomalyDeg, 6) + "°. 초기 위치 왕복 오차 " + Sci(start0) + " km");
        report.Add("VZ-06", "항력 궤도(B 0.011, 24 시간 = " + last + " 스텝) 끝 위치", "판정", "M6 참값 t_f 상태 (정답지)",
                   "차 " + Sci(endError) + " km", Sci(TolFinalPosKm) + " km", last == 8640 && endError <= TolFinalPosKm);

        // 무항력 비교 궤적(분홍 선)의 끝 = M4 표 6
        StateVector plain = model.ComparisonStates[last];
        double[] f4 = M4ReferenceData.FinalState;
        double plainError = Distance(plain.Position, new Vector3D(f4[0], f4[1], f4[2]));
        report.Add("VZ-06", "무항력 비교 궤적(분홍 선, RK4 10 s) 끝 위치", "판정", "M4 표 6 (RK4 10 s)",
                   "차 " + Sci(plainError) + " km", Sci(TolFinalPosKm) + " km", plainError <= TolFinalPosKm);

        // M6 정답지의 정의: (항력 − 무항력) 위치 차를 무항력 속도 방향에 투영. 화면 RSW 의 S 축(항력 상태 기준)과는 축이 달라
        //  같은 정의로 다시 계산한다. 화면 S 값은 관찰로만 남긴다
        Vector3D d = end - plain.Position;
        Vector3D v = plain.Velocity;
        double along = (d.x * v.x + d.y * v.y + d.z * v.z) / Math.Sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        double shiftError = Math.Abs(along - M6ReferenceData.AlongTrackShift);
        Vector3D rsw = model.ComparisonMinusPrimaryRsw(last);
        report.Add("VZ-06", "항력 지연 (항력 − 무항력, 무항력 속도 방향)", "판정", "M6 정답지 " + Fix(M6ReferenceData.AlongTrackShift, 6) + " km",
                   Fix(along, 9) + " km, 차 " + Sci(shiftError) + ". 화면 RSW S 값 " + Fix(rsw.y, 6) + " km", Sci(TolFinalPosKm) + " km", shiftError <= TolFinalPosKm);
        AssertRowsPass(start);
    }

    // ───────────────────────── VZ-07~09 EKF 시연 통계 ─────────────────────────

    [Test]
    public void VZ_07_EkfConsistencyWithoutDrag()
    {
        int start = report.Rows.Count;
        // 분위수 계산기를 M5 정답지 값(decimal, 소수 6자리)으로 먼저 확인한다
        double lo396 = ChiSquareQuantile(ChiTail, 3 * M5ReferenceData.UpdateCount);
        double hi396 = ChiSquareQuantile(1.0 - ChiTail, 3 * M5ReferenceData.UpdateCount);
        double lo600 = ChiSquareQuantile(ChiTail, 6 * M5ReferenceData.MonteCarloRuns) / M5ReferenceData.MonteCarloRuns;
        double hi600 = ChiSquareQuantile(1.0 - ChiTail, 6 * M5ReferenceData.MonteCarloRuns) / M5ReferenceData.MonteCarloRuns;
        double quantileError = Math.Max(Math.Max(Math.Abs(lo396 - M5ReferenceData.NisSumLower), Math.Abs(hi396 - M5ReferenceData.NisSumUpper)),
                                        Math.Max(Math.Abs(lo600 - M5ReferenceData.NeesMeanLower), Math.Abs(hi600 - M5ReferenceData.NeesMeanUpper)));
        report.Add("VZ-07", "카이제곱 분위수 계산기 (자유도 396, 600)", "판정", "M5 표 6 (소수 6자리)",
                   Fix(lo396, 6) + ", " + Fix(hi396, 6) + ", " + Fix(lo600, 6) + ", " + Fix(hi600, 6) + ". 최대 차 " + Sci(quantileError),
                   "5e-7 (반올림)", quantileError <= 5e-7);
        OrbitPredictionModel elements = new OrbitPredictionModel(ElementsInput(400.0, 400.0, true));
        CheckNis("VZ-07", "궤도요소 모드, EKF 만", new EkfTrackingDemo(elements, DemoSettings(DragFilterModel.IgnoreDrag, false)), true);
        OrbitPredictionModel tle = new OrbitPredictionModel(TleInput());
        CheckNis("VZ-07", "TLE 모드, 첫 관측부터 EKF", new EkfTrackingDemo(tle, DemoSettings(DragFilterModel.IgnoreDrag, false)), true);
        AssertRowsPass(start);
    }

    [Test]
    public void VZ_08_BatchInitialization()
    {
        int start = report.Rows.Count;
        OrbitPredictionModel model = new OrbitPredictionModel(ElementsInput(400.0, 400.0, true));
        EkfTrackingDemo demo = new EkfTrackingDemo(model, DemoSettings(DragFilterModel.IgnoreDrag, true));
        int dof = demo.BatchMeasurementCount - 6;
        double jLo = ChiSquareQuantile(ChiTail, dof);
        double jHi = ChiSquareQuantile(1.0 - ChiTail, dof);
        report.Add("VZ-08", "첫 통과 배치 수렴 (" + demo.BatchEpochCount + "시각, 반복 " + demo.BatchIterations + ")", "판정", "수렴",
                   demo.BatchUsed ? "수렴" : "실패: " + demo.BatchNote, "수렴", demo.BatchUsed);
        report.Add("VZ-08", "배치 잔차 J", "판정", "m − n = " + dof,
                   Fix(demo.BatchCost, 2), "[" + Fix(jLo, 3) + ", " + Fix(jHi, 3) + "] (χ² 99.73%)",
                   demo.BatchUsed && demo.BatchCost >= jLo && demo.BatchCost <= jHi);
        report.Add("VZ-08", "배치 해 위치 오차 ≤ 배치 3σ", "판정", "3σ " + Fix(demo.BatchThreeSigmaM, 2) + " m",
                   Fix(demo.BatchPositionErrorM, 2) + " m", "≤ 3σ", demo.BatchUsed && demo.BatchPositionErrorM <= demo.BatchThreeSigmaM);
        CheckNis("VZ-08", "배치 초기화 뒤 EKF", demo, true);
        AssertRowsPass(start);
    }

    [Test]
    public void VZ_09_DragFilterModels()
    {
        int start = report.Rows.Count;
        OrbitPredictionInput input = ElementsInput(400.0, 400.0, true);
        input.UseDrag = true;
        OrbitPredictionModel model = new OrbitPredictionModel(input);

        // F0 는 모델 오차를 NIS 로 드러내야 한다 (M6 결론). F1·F2 는 일관해야 한다
        CheckNis("VZ-09", "참값 항력, F0 항력 모름 (모델 오차 검출)", new EkfTrackingDemo(model, DemoSettings(DragFilterModel.IgnoreDrag, false)), false);
        CheckNis("VZ-09", "참값 항력, F1 공정 잡음", new EkfTrackingDemo(model, DemoSettings(DragFilterModel.ProcessNoise, false)), true);
        EkfTrackingDemo f2 = new EkfTrackingDemo(model, DemoSettings(DragFilterModel.EstimateBallistic, false));
        CheckNis("VZ-09", "참값 항력, F2 B 추정", f2, true);
        EkfEpoch last = f2.Epochs[f2.Epochs.Count - 1];
        double bError = Math.Abs(last.BallisticEstimate - BTrue);
        report.Add("VZ-09", "F2 마지막 B 추정 오차 ≤ 3σ_B", "판정", "참값 " + BTrue + " m²/kg",
                   "B " + Rt(last.BallisticEstimate) + ", 오차 " + Sci(bError) + ", σ_B " + Sci(last.BallisticSigma),
                   "≤ 3σ_B = " + Sci(3.0 * last.BallisticSigma), bError <= 3.0 * last.BallisticSigma);
        report.Add("VZ-09", "F2 B 불확도 감소", "판정", "사전 σ_B " + Sci(f2.PriorBallisticSigma),
                   "마지막 σ_B " + Sci(last.BallisticSigma), "< 사전 σ_B", last.BallisticSigma < f2.PriorBallisticSigma);
        AssertRowsPass(start);
    }

    /// <summary>
    /// NIS 합을 자유도 3N 카이제곱의 99.73% 정확 분위수 구간과 비교한다 (M5-07 과 같은 방식).
    /// expectConsistent 가 거짓이면 구간 위로 벗어나야 PASS (모델 오차 검출, M6-03 과 같은 방식)
    /// </summary>
    void CheckNis(string id, string label, EkfTrackingDemo demo, bool expectConsistent)
    {
        int n = demo.Epochs.Count;
        double sum = 0.0;
        int over = 0;
        for (int e = 0; e < n; e++)
        {
            sum += demo.Epochs[e].Nis;
            if (demo.Epochs[e].PositionErrorM > demo.Epochs[e].ThreeSigmaM) over++;
        }
        int dof = 3 * Math.Max(n, 1);
        double lo = ChiSquareQuantile(ChiTail, dof);
        double hi = ChiSquareQuantile(1.0 - ChiTail, dof);
        EkfEpoch last = n > 0 ? demo.Epochs[n - 1] : new EkfEpoch();
        string measured = "NIS 합 " + Fix(sum, 3) + " (N " + n + ", 평균 " + Fix(n > 0 ? sum / n : double.NaN, 3) + "), 마지막 오차 " + Fix(last.PositionErrorM, 2)
                          + " m / 3σ " + Fix(last.ThreeSigmaM, 2) + " m, 3σ 초과 " + over + "회";
        if (expectConsistent)
        {
            report.Add(id, label + ": NIS 합", "판정", "χ²(" + dof + ")", measured, "[" + Fix(lo, 3) + ", " + Fix(hi, 3) + "] (99.73%)",
                       n > 0 && !demo.Diverged && sum >= lo && sum <= hi);
        }
        else
        {
            report.Add(id, label + ": NIS 합", "판정", "χ²(" + dof + ")", measured, "> " + Fix(hi, 3) + " (검출)", n > 0 && sum > hi);
        }
    }

    // ───────────────────────── VZ-10 재현성 ─────────────────────────

    [Test]
    public void VZ_10_Reproducibility()
    {
        int start = report.Rows.Count;
        OrbitPredictionInput input = ElementsInput(400.0, 400.0, true);
        input.UseDrag = true;
        OrbitPredictionModel m1 = new OrbitPredictionModel(input);
        OrbitPredictionModel m2 = new OrbitPredictionModel(input);
        int last = m1.Times.Count - 1;
        bool sameOrbit = SameBits(m1.InertialStates[last].Position, m2.InertialStates[last].Position);
        EkfTrackingDemo d1 = new EkfTrackingDemo(m1, DemoSettings(DragFilterModel.EstimateBallistic, true));
        EkfTrackingDemo d2 = new EkfTrackingDemo(m2, DemoSettings(DragFilterModel.EstimateBallistic, true));
        bool sameEkf = d1.Epochs.Count == d2.Epochs.Count;
        for (int e = 0; sameEkf && e < d1.Epochs.Count; e++)
        {
            sameEkf = BitConverter.DoubleToInt64Bits(d1.Epochs[e].PositionErrorM) == BitConverter.DoubleToInt64Bits(d2.Epochs[e].PositionErrorM)
                   && BitConverter.DoubleToInt64Bits(d1.Epochs[e].Nis) == BitConverter.DoubleToInt64Bits(d2.Epochs[e].Nis);
        }
        report.Add("VZ-10", "같은 입력·시드로 두 번 계산 (항력, 배치 + F2)", "판정", "비트 동일",
                   "궤도 " + (sameOrbit ? "같음" : "다름") + ", EKF " + d1.Epochs.Count + "회 " + (sameEkf ? "같음" : "다름"), "모두 같음", sameOrbit && sameEkf);
        AssertRowsPass(start);
    }

    // ───────────────────────── 도우미 ─────────────────────────

    /// <summary>
    /// 자유도 k 카이제곱 분포의 p 분위수. F(x) = P(k/2, x/2) (정규화 하불완전 감마) 가 p 가 되는 x 를 이분법으로 찾는다.
    /// 기준값 쪽 계산이라 System.Math 를 쓴다. VZ-07 첫 줄에서 M5 정답지(decimal) 값과 대조한다.
    /// </summary>
    static double ChiSquareQuantile(double p, int k)
    {
        double a = 0.5 * k;
        double lo = 0.0, hi = k + 20.0 * Math.Sqrt(2.0 * k) + 20.0;
        for (int i = 0; i < 200; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (RegularizedGammaP(a, 0.5 * mid) < p) lo = mid;
            else hi = mid;
        }
        return 0.5 * (lo + hi);
    }

    /// <summary>정규화 하불완전 감마 P(a, x). x &lt; a + 1 이면 급수, 아니면 연분수(Lentz)로 Q 를 구해 1 − Q</summary>
    static double RegularizedGammaP(double a, double x)
    {
        if (x <= 0.0) return 0.0;
        double lnPrefix = a * Math.Log(x) - x - LogGamma(a);
        if (x < a + 1.0)
        {
            double term = 1.0 / a, sum = term;
            for (int n = 1; n < 10000; n++)
            {
                term *= x / (a + n);
                sum += term;
                if (Math.Abs(term) < Math.Abs(sum) * 1e-17) break;
            }
            return sum * Math.Exp(lnPrefix);
        }
        const double Tiny = 1e-300;
        double b = x + 1.0 - a, c = 1.0 / Tiny, d = 1.0 / b, h = d;
        for (int n = 1; n < 10000; n++)
        {
            double an = -n * (n - a);
            b += 2.0;
            d = an * d + b;
            if (Math.Abs(d) < Tiny) d = Tiny;
            c = b + an / c;
            if (Math.Abs(c) < Tiny) c = Tiny;
            d = 1.0 / d;
            double delta = d * c;
            h *= delta;
            if (Math.Abs(delta - 1.0) < 1e-17) break;
        }
        return 1.0 - Math.Exp(lnPrefix) * h;
    }

    /// <summary>ln Γ(a), Lanczos 근사 (g = 7, 계수 9개, 상대 약 1e-15)</summary>
    static double LogGamma(double a)
    {
        double[] coef = { 0.99999999999980993, 676.5203681218851, -1259.1392167224028, 771.32342877765313, -176.61502916214059,
                          12.507343278686905, -0.13857109526572012, 9.9843695780195716e-6, 1.5056327351493116e-7 };
        double x = a - 1.0;
        double sum = coef[0];
        for (int i = 1; i < 9; i++) sum += coef[i] / (x + i);
        double t = x + 7.5;
        return 0.5 * Math.Log(2.0 * Math.PI) + (x + 0.5) * Math.Log(t) - t + Math.Log(sum);
    }

    static double Rel(double measured, double reference)
    {
        double scale = Math.Abs(reference);
        return scale > 0.0 ? Math.Abs(measured - reference) / scale : Math.Abs(measured);
    }

    static double Distance(Vector3D a, Vector3D b)
    {
        double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    static bool SameBits(Vector3D a, Vector3D b)
    {
        return BitConverter.DoubleToInt64Bits(a.x) == BitConverter.DoubleToInt64Bits(b.x)
            && BitConverter.DoubleToInt64Bits(a.y) == BitConverter.DoubleToInt64Bits(b.y)
            && BitConverter.DoubleToInt64Bits(a.z) == BitConverter.DoubleToInt64Bits(b.z);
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
    static string Fix(double x, int digits) { return x.ToString("F" + digits, CultureInfo.InvariantCulture); }
}
