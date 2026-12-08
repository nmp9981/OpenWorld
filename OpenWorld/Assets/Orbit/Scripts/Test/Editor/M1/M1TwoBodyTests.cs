using System.Collections.Generic;
using System.Globalization;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// M1 2체 전파 검증. 기준값·허용오차는 docs/m1-answer-key.md 5장을 따른다.
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M1_<시각>.md, .csv
/// </summary>
[TestFixture]
public class M1TwoBodyTests
{
    // ── 판정 기준 (정답지 5장) ──
    const double TolPeriodRel = 1e-14;        // M1-01
    const double TolAnalyticRel = 1e-12;      // M1-02a, M1-02b
    const double TolRoundTripRel = 1e-12;     // M1-03
    const double TolPositionKm = 1e-3;        // M1-04, M1-05, M1-10 (1 m)
    const double TolInvariantRel = 1e-10;     // M1-06, M1-07
    const double TolEccVectorAbs = 1e-10;     // M1-08
    const double TolOrder = 0.15;             // M1-09

    const double Deg = System.Math.PI / 180.0;
    const double OutputInterval = 60.0;       // M1-05 전 구간 비교 간격 [s]

    // ── 판정에 쓰는 전파 설정 두 가지 (받아쓰기 단계 측정으로 정함) ──
    // RK4 dt=3 s : 세 궤도 모두 기준 통과. dt=4 s 는 ORB-B 이심률 벡터 변동 1.3e-10 으로 M1-08 실패.
    // RK45 rtol=1e-12 : 세 궤도 모두 기준 통과. rtol=1e-11 은 에너지 변동 1.7e-10 으로 M1-06 실패.
    static readonly PropagatorSettings Rk4Setting = new PropagatorSettings
    {
        Kind = IntegratorKind.RK4, Step = 3.0, OutputInterval = OutputInterval
    };
    static readonly PropagatorSettings Rk45Setting = new PropagatorSettings
    {
        Kind = IntegratorKind.RK45, Step = 10.0, RelTol = 1e-12, AbsTol = 1e-15, OutputInterval = OutputInterval
    };

    // M1-09 수렴 차수 dt 계열 [s]. 정답지 제안 120·60·30·15 s 는 Explicit Euler 가 점근 구간 밖(기울기 0.5~0.8)이라 바꿈.
    static readonly double[] OrderSteps = { 15.0, 7.5, 3.75, 1.875 };

    VerificationReport report;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M1", "2체 전파");
        report.AddRunInfo("상수 세트", "μ = 398600.4418 km³/s², Rₑ = 6378.1363 km (EGM2008 계열, J2 미사용)");
        report.AddRunInfo("기준 궤도", "ORB-A e=0, ORB-B e=0.1, ORB-C e=0.7 / 근지점 고도 400 km, i=51.6°, Ω=30°, ω=45°(A는 0), ν₀=0");
        report.AddRunInfo("전파 기간", "1일 (86400 s), 출력 간격 60 s");
        report.AddRunInfo("적분기 1", "RK4 고정 스텝 dt = 3 s");
        report.AddRunInfo("적분기 2", "RK45 (Dormand–Prince 5(4)) rtol = 1e-12, atol = 1e-15, 첫 스텝 10 s");
        report.AddRunInfo("기준값", "docs/m1-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M1/M1ReferenceData.cs (자동 생성)");
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        Debug.Log("M1 결과 파일: " + path);
    }

    // ───────────────────────── M1-01 ─────────────────────────
    [Test]
    public void M1_01_Period()
    {
        int start = report.Rows.Count;
        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            double got = MakeOrbit(c).Period;
            double rel = System.Math.Abs(got - c.Period) / c.Period;
            report.Add("M1-01", c.Name + " 주기 T", "기준", Num(c.Period, 17) + " s", Num(got, 17) + " s (상대 " + Sci(rel) + ")",
                       "상대 " + Sci(TolPeriodRel), rel <= TolPeriodRel);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M1-02 ─────────────────────────
    [Test]
    public void M1_02_AnalyticState()
    {
        int start = report.Rows.Count;
        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            Orbit orbit = MakeOrbit(c);
            string id = c.E == 0.0 ? "M1-02a" : "M1-02b";
            foreach (M1ReferenceData.Checkpoint cp in c.Checkpoints)
            {
                StateVector got = orbit.StateAt(cp.Time);
                double relR = RelErr(got.Position, CheckpointR(cp));
                double relV = RelErr(got.Velocity, CheckpointV(cp));
                double worst = System.Math.Max(relR, relV);
                report.Add(id, c.Name + " 해석해 " + cp.Label, "기준", "정답지 표 4",
                           "r 상대 " + Sci(relR) + ", v 상대 " + Sci(relV), "상대 " + Sci(TolAnalyticRel), worst <= TolAnalyticRel);
            }
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M1-03 ─────────────────────────
    [Test]
    public void M1_03_StateElementRoundTrip()
    {
        int start = report.Rows.Count;
        CentralBody body = EarthConstants.TwoBodyEarth;

        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            AddRoundTripRow(body, c.Name + " 초기 상태", InitialState(c));
            foreach (M1ReferenceData.Checkpoint cp in c.Checkpoints)
                AddRoundTripRow(body, c.Name + " " + cp.Label, new StateVector(CheckpointR(cp), CheckpointV(cp)));
        }

        // 기준 궤도에 없는 특이 기하 두 가지 (적도 타원, 적도 원). 요소 → 상태로 만든 뒤 왕복한다.
        OrbitalElements eqEllipse = new OrbitalElements { p = 7455.94993, e = 0.1, i = 0.0, raan = 0.0, argp = 45.0 * Deg, nu = 60.0 * Deg };
        AddRoundTripRow(body, "적도 타원 (e=0.1, i=0)", OrbitConverter.ToState(body, eqEllipse));
        OrbitalElements eqCircle = new OrbitalElements { p = 6778.1363, e = 0.0, i = 0.0, raan = 0.0, argp = 0.0, nu = 60.0 * Deg };
        AddRoundTripRow(body, "적도 원 (e=0, i=0)", OrbitConverter.ToState(body, eqCircle));

        AssertRowsPass(start);
    }

    void AddRoundTripRow(CentralBody body, string label, StateVector s)
    {
        OrbitalElements el = OrbitConverter.ToElements(body, s);
        StateVector back = OrbitConverter.ToState(body, el);
        double relR = RelErr(back.Position, s.Position);
        double relV = RelErr(back.Velocity, s.Velocity);
        double worst = System.Math.Max(relR, relV);
        report.Add("M1-03", label + " 상태→요소→상태 (" + el.Geometry + ")", "왕복", "입력 상태",
                   "r 상대 " + Sci(relR) + ", v 상대 " + Sci(relV), "상대 " + Sci(TolRoundTripRel), worst <= TolRoundTripRel);
    }

    // ───────────────────── M1-04 ~ M1-08, M1-10 ─────────────────────
    [Test]
    public void M1_04to08_10_Propagation_RK4()
    {
        RunPropagationChecks("RK4 dt=3s", Rk4Setting);
    }

    [Test]
    public void M1_04to08_10_Propagation_RK45()
    {
        RunPropagationChecks("RK45 rtol=1e-12", Rk45Setting);
    }

    void RunPropagationChecks(string setLabel, PropagatorSettings setting)
    {
        int start = report.Rows.Count;
        CentralBody body = EarthConstants.TwoBodyEarth;

        foreach (M1ReferenceData.OrbitCase c in M1ReferenceData.Cases)
        {
            string tag = c.Name + " " + setLabel;
            Orbit orbit = MakeOrbit(c);
            StateVector s0 = InitialState(c);
            OrbitPropagator propagator = new OrbitPropagator(new TwoBodyForce(EarthConstants.Mu));

            // M1-04: 1주기 후 시작점 복귀
            PropagationResult onePeriod = propagator.Propagate(s0, 0.0, c.Period, setting, null);
            double returnErr = (onePeriod.FinalState.Position - s0.Position).Magnitude();
            report.Add("M1-04", tag + " 1주기 후 위치", "성질", "r₀ (표 2)", Meter(returnErr), "1 m", returnErr <= TolPositionKm);

            // 1일 전파 (60 s 간격 출력)
            List<PropagationSample> samples = new List<PropagationSample>();
            PropagationResult day = propagator.Propagate(s0, 0.0, M1ReferenceData.OneDay, setting, samples);

            // M1-05: 끝점 vs 정답지, 전 구간 vs 해석해
            M1ReferenceData.Checkpoint end = c.Checkpoints[2];
            double endErr = (day.FinalState.Position - CheckpointR(end)).Magnitude();
            report.Add("M1-05", tag + " t=1일 위치", "기준", "정답지 표 4 t=1일", Meter(endErr), "1 m", endErr <= TolPositionKm);

            double e0 = OrbitalInvariants.SpecificMechanicalEnergy(body, s0);
            Vector3D h0 = OrbitalInvariants.SpecificAngularMomentum(s0);
            Vector3D ecc0 = OrbitalInvariants.EccentricityVector(body, s0);

            double maxPos = 0.0, maxEnergy = 0.0, maxH = 0.0, maxEcc = 0.0;
            for (int i = 0; i < samples.Count; i++)
            {
                StateVector s = samples[i].State;
                StateVector analytic = orbit.StateAt(samples[i].Time);
                double pos = (s.Position - analytic.Position).Magnitude();
                double energy = System.Math.Abs(OrbitalInvariants.SpecificMechanicalEnergy(body, s) - e0) / System.Math.Abs(e0);
                double hRel = (OrbitalInvariants.SpecificAngularMomentum(s) - h0).Magnitude() / h0.Magnitude();
                double ecc = (OrbitalInvariants.EccentricityVector(body, s) - ecc0).Magnitude();
                maxPos = System.Math.Max(maxPos, pos);
                maxEnergy = System.Math.Max(maxEnergy, energy);
                maxH = System.Math.Max(maxH, hRel);
                maxEcc = System.Math.Max(maxEcc, ecc);

                // 그림용 시계열 (계획서 5.4절: M1-05, M1-06). 판정에는 쓰지 않는다.
                report.AddSeriesPoint("M1-05 position_error_km", tag, samples[i].Time, pos);
                report.AddSeriesPoint("M1-06 energy_rel", tag, samples[i].Time, energy);
                report.AddSeriesPoint("M1-07 angmom_rel", tag, samples[i].Time, hRel);
                report.AddSeriesPoint("M1-08 ecc_abs", tag, samples[i].Time, ecc);
            }
            report.Add("M1-05", tag + " 전 구간 최대 위치 오차 (" + samples.Count + "점)", "기준", "Orbit.StateAt (M1-02)",
                       Meter(maxPos), "1 m", maxPos <= TolPositionKm);

            // M1-06 ~ M1-08: 보존량
            report.Add("M1-06", tag + " 비에너지 최대 상대 변동", "성질", "ε₀ = " + Num(e0, 15) + " km²/s²",
                       Sci(maxEnergy), Sci(TolInvariantRel), maxEnergy <= TolInvariantRel);
            report.Add("M1-07", tag + " 각운동량 벡터 최대 상대 변동", "성질", "‖h₀‖ = " + Num(h0.Magnitude(), 15) + " km²/s",
                       Sci(maxH), Sci(TolInvariantRel), maxH <= TolInvariantRel);
            report.Add("M1-08", tag + " 이심률 벡터 최대 변동", "성질", "‖e₀‖ = " + Num(ecc0.Magnitude(), 6),
                       Sci(maxEcc), "절대 " + Sci(TolEccVectorAbs), maxEcc <= TolEccVectorAbs);

            // M1-10: 1일 뒤에서 거꾸로 1일
            PropagationResult back = propagator.Propagate(day.FinalState, M1ReferenceData.OneDay, 0.0, setting, null);
            double backErr = (back.FinalState.Position - s0.Position).Magnitude();
            report.Add("M1-10", tag + " +1일 → −1일 후 위치", "성질", "r₀ (표 2)", Meter(backErr), "1 m", backErr <= TolPositionKm);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M1-09 ─────────────────────────
    [Test]
    public void M1_09_ConvergenceOrder()
    {
        int start = report.Rows.Count;
        M1ReferenceData.OrbitCase c = M1ReferenceData.Cases[1];   // ORB-B

        AddOrderRow(c, IntegratorKind.ExplicitEuler, 1.0);
        AddOrderRow(c, IntegratorKind.VelocityVerlet, 2.0);
        AddOrderRow(c, IntegratorKind.RK4, 4.0);

        // Symplectic Euler 는 REQ-12 판정 대상이 아니다. 받아쓰기 측정에서 본 현상을 관찰 기록으로만 남긴다.
        string atQuarter = OrderSlopes(c, IntegratorKind.SymplecticEuler, 0.25 * c.Period);
        string atPeriod = OrderSlopes(c, IntegratorKind.SymplecticEuler, c.Period);
        report.AddObservation("Symplectic Euler (ORB-B, dt " + JoinSteps() + " s) 위치 오차 기울기: t = T/4 에서 " + atQuarter
            + ", t = T 에서 " + atPeriod + ". 일반 시각에서는 1차, 주기의 정수배 시각에서만 2차로 보인다.");

        AssertRowsPass(start);
    }

    void AddOrderRow(M1ReferenceData.OrbitCase c, IntegratorKind kind, double theory)
    {
        double[] errors = OrderErrors(c, kind, c.Period);
        bool pass = true;
        string slopes = "";
        for (int i = 1; i < errors.Length; i++)
        {
            double p = System.Math.Log(errors[i - 1] / errors[i]) / System.Math.Log(2.0);
            if (System.Math.Abs(p - theory) > TolOrder) pass = false;
            slopes += (i > 1 ? ", " : "") + p.ToString("F3", CultureInfo.InvariantCulture);
        }
        string errText = "";
        for (int i = 0; i < errors.Length; i++)
        {
            errText += (i > 0 ? ", " : "") + Sci(errors[i]);
            report.AddSeriesPoint("M1-09 error_km_vs_dt", kind.ToString(), OrderSteps[i], errors[i]);   // 그림용 (계획서 5.4절)
        }
        report.Add("M1-09", c.Name + " " + kind + " 수렴 차수 (dt " + JoinSteps() + " s, t = T)", "성질",
                   "이론 " + theory.ToString("F0", CultureInfo.InvariantCulture),
                   "기울기 " + slopes + " / 오차 " + errText + " km", "±" + TolOrder.ToString("F2", CultureInfo.InvariantCulture), pass);
    }

    string OrderSlopes(M1ReferenceData.OrbitCase c, IntegratorKind kind, double tEnd)
    {
        double[] errors = OrderErrors(c, kind, tEnd);
        string slopes = "";
        for (int i = 1; i < errors.Length; i++)
        {
            double p = System.Math.Log(errors[i - 1] / errors[i]) / System.Math.Log(2.0);
            slopes += (i > 1 ? ", " : "") + p.ToString("F3", CultureInfo.InvariantCulture);
        }
        return slopes;
    }

    /// <summary>dt 계열마다 tEnd 시각 위치 오차 [km]. 기준은 해석해 Orbit.StateAt.</summary>
    double[] OrderErrors(M1ReferenceData.OrbitCase c, IntegratorKind kind, double tEnd)
    {
        Orbit orbit = MakeOrbit(c);
        Vector3D truth = orbit.StateAt(tEnd).Position;
        double[] errors = new double[OrderSteps.Length];
        for (int i = 0; i < OrderSteps.Length; i++)
        {
            PropagatorSettings s = new PropagatorSettings { Kind = kind, Step = OrderSteps[i], OutputInterval = 1e9 };
            OrbitPropagator propagator = new OrbitPropagator(new TwoBodyForce(EarthConstants.Mu));
            PropagationResult r = propagator.Propagate(InitialState(c), 0.0, tEnd, s, null);
            errors[i] = (r.FinalState.Position - truth).Magnitude();
        }
        return errors;
    }

    // ───────────────────────── M1-11 ─────────────────────────
    [Test]
    public void M1_11_EndTimeExact()
    {
        int start = report.Rows.Count;
        M1ReferenceData.OrbitCase c = M1ReferenceData.Cases[2];   // ORB-C: 스텝 크기가 가장 크게 바뀜
        OrbitPropagator propagator = new OrbitPropagator(new TwoBodyForce(EarthConstants.Mu));

        PropagationResult forward = propagator.Propagate(InitialState(c), 0.0, M1ReferenceData.OneDay, Rk45Setting, null);
        report.Add("M1-11", c.Name + " RK45 정방향 종료 시각", "성질", "86400 s",
                   "t − 86400 = " + (forward.FinalTime - M1ReferenceData.OneDay).ToString("R", CultureInfo.InvariantCulture)
                   + " s (채택 " + forward.AcceptedSteps + ", 거부 " + forward.RejectedSteps + ")",
                   "비트 단위 일치", forward.FinalTime == M1ReferenceData.OneDay);

        PropagationResult backward = propagator.Propagate(forward.FinalState, M1ReferenceData.OneDay, 0.0, Rk45Setting, null);
        report.Add("M1-11", c.Name + " RK45 역방향 종료 시각", "성질", "0 s",
                   "t = " + backward.FinalTime.ToString("R", CultureInfo.InvariantCulture) + " s",
                   "비트 단위 일치", backward.FinalTime == 0.0);
        AssertRowsPass(start);
    }

    // ───────────────────────── 도움 함수 ─────────────────────────
    static Orbit MakeOrbit(M1ReferenceData.OrbitCase c)
    {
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

    static StateVector InitialState(M1ReferenceData.OrbitCase c)
    {
        return new StateVector(new Vector3D(c.R0x, c.R0y, c.R0z), new Vector3D(c.V0x, c.V0y, c.V0z));
    }

    static Vector3D CheckpointR(M1ReferenceData.Checkpoint cp) { return new Vector3D(cp.Rx, cp.Ry, cp.Rz); }
    static Vector3D CheckpointV(M1ReferenceData.Checkpoint cp) { return new Vector3D(cp.Vx, cp.Vy, cp.Vz); }

    static double RelErr(Vector3D got, Vector3D want)
    {
        return (got - want).Magnitude() / want.Magnitude();
    }

    void AssertRowsPass(int startIndex)
    {
        string failed = "";
        for (int i = startIndex; i < report.Rows.Count; i++)
            if (!report.Rows[i].Pass) failed += "\n  " + report.Rows[i].Id + " " + report.Rows[i].Item + " : " + report.Rows[i].Measured;
        Assert.IsTrue(failed.Length == 0, "FAIL 판정 줄:" + failed);
    }

    static string JoinSteps()
    {
        string s = "";
        for (int i = 0; i < OrderSteps.Length; i++) s += (i > 0 ? "·" : "") + OrderSteps[i].ToString("G", CultureInfo.InvariantCulture);
        return s;
    }

    static string Sci(double x) { return x.ToString("0.00E+00", CultureInfo.InvariantCulture); }
    static string Num(double x, int digits) { return x.ToString("G" + digits, CultureInfo.InvariantCulture); }
    static string Meter(double km) { return (km * 1000.0).ToString("0.000E+00", CultureInfo.InvariantCulture) + " m"; }
}
