using System;
using System.Collections.Generic;

/// <summary>궤도 예측 입력. 각도는 도, 거리는 km 로 받는다 (화면 입력 단위).</summary>
public struct OrbitPredictionInput
{
    /// <summary>근지점 고도 [km] (구형 지구 반지름 Rₑ 기준)</summary>
    public double PerigeeAltitude;
    /// <summary>원지점 고도 [km]</summary>
    public double ApogeeAltitude;
    public double InclinationDeg;
    public double RaanDeg;
    public double ArgPerigeeDeg;
    /// <summary>t = 0 의 진근점이각 [deg]</summary>
    public double TrueAnomalyDeg;
    /// <summary>true 면 2체 + J2, false 면 2체</summary>
    public bool UseJ2;
    /// <summary>예측 기간 [h]</summary>
    public double DurationHours;
    /// <summary>출력 간격 [s]. EKF 시연의 적분 스텝으로도 쓴다</summary>
    public double OutputInterval;

    public double StationLatitudeDeg;
    public double StationLongitudeDeg;
    public double StationHeightKm;
    /// <summary>통과로 칠 최소 고각 [deg]</summary>
    public double MinElevationDeg;

    /// <summary>true 면 궤도요소 대신 TLE 를 SGP4 로 전파한다 (M7). 시각 0 = TLE 기점</summary>
    public bool UseTle;
    public string TleName;
    public string TleLine1;
    public string TleLine2;

    /// <summary>궤도요소 모드에서 대기 항력을 넣는가 (M6 지수 대기). TLE 모드는 SGP4 의 B* 를 쓰므로 무시한다</summary>
    public bool UseDrag;
    /// <summary>탄도계수 B = C_D A / m [m²/kg]</summary>
    public double BallisticCoefficient;
}

/// <summary>
/// 시각화가 쓰는 대기 모델. M6 검증과 같은 단일 지수 대기 (docs/m6-answer-key.md 1장, Q-60):
/// ρ₀ = 3.725×10⁻¹² kg/m³ (h₀ = 400 km), 척도 높이 H = 58.515 km, 구면 고도, 지구와 함께 도는 대기.
/// </summary>
public static class DemoAtmosphere
{
    public const double ReferenceDensity = 3.725e-12;   // kg/m³
    public const double ReferenceAltitude = 400.0;      // km
    public const double ScaleHeight = 58.515;           // km

    public static ExponentialDrag Create()
    {
        return new ExponentialDrag(ReferenceDensity, ReferenceAltitude, ScaleHeight, EarthConstants.Radius, EarthConstants.RotationRate);
    }
}

/// <summary>지상국 통과 한 번 (AOS: 보이기 시작, TCA: 최대 고각, LOS: 사라짐)</summary>
public struct PredictedPass
{
    public double AosTime;
    public double TcaTime;
    public double LosTime;
    /// <summary>최대 고각 [deg] (출력 간격 표본 가운데 최대)</summary>
    public double MaxElevationDeg;
    public double AosAzimuthDeg;
    public double LosAzimuthDeg;
    /// <summary>TCA 의 거리 [km]</summary>
    public double TcaRange;
    /// <summary>예측 시작 시각에 이미 보이고 있었는가 (AOS 가 실제 시작보다 앞일 수 있음)</summary>
    public bool StartedVisible;
    /// <summary>예측 끝 시각까지 보이고 있었는가 (LOS 가 실제보다 앞일 수 있음)</summary>
    public bool EndedVisible;
}

/// <summary>
/// 궤도 → 전파 → 지상국 관측 → 통과 예측. 입력 방식이 두 가지다.
///  ① 궤도요소: 검증을 마친 M1 OrbitConverter·OrbitPropagator, M2 J2Force, M3 GroundStation·SimpleEarthRotation 을 조합한다.
///     시각 0 에서 관성계와 ECEF 의 축이 일치한다고 둔다 (실제 날짜·UT1 과 연결하지 않음).
///     항력을 넣으면 M6 의 DragVariationalPropagator(2체 + J2 + 지수 대기 항력, RK4, 출력 간격 스텝)로 전파하고,
///     항력 없는 궤적(RK45)을 비교 궤적으로 함께 계산한다.
///  ② TLE (M7): Sgp4Propagator 로 TEME 궤적을 만들고, 지구 고정 좌표는 TemeConversion(GMST82, TEME → PEF)으로 만든다.
///     시각 0 은 TLE 기점(UTC)이다. 같은 기점 상태에서 수치 전파(2체 + J2, RK45)를 함께 계산해 비교한다
///     (docs/m7-grading-report.md 4.4절 관찰 O-1 과 같은 설정).
/// Unity 에 의존하지 않는다.
/// </summary>
public sealed class OrbitPredictionModel
{
    const double DegToRad = ConstUtility.PI / 180.0;   // Mathf.Deg2Rad 는 float 이라 쓰지 않는다
    const double RadToDeg = 180.0 / ConstUtility.PI;

    public readonly OrbitPredictionInput Input;
    public readonly GroundStation Station;

    /// <summary>출력 간격마다의 시각 [s]</summary>
    public readonly List<double> Times = new List<double>();
    /// <summary>관성계 상태 [km, km/s]</summary>
    public readonly List<StateVector> InertialStates = new List<StateVector>();
    /// <summary>지상국 관측 (ECEF 로 옮긴 상태로 계산)</summary>
    public readonly List<Observation> Observations = new List<Observation>();
    public readonly List<PredictedPass> Passes = new List<PredictedPass>();

    public double SemiMajorAxis { get; private set; }
    public double Eccentricity { get; private set; }
    /// <summary>2체 주기 [s]</summary>
    public double Period { get; private set; }
    public double EndTime { get; private set; }

    // ── TLE 모드 (Input.UseTle) ──
    /// <summary>해석한 TLE. 궤도요소 모드에서는 null</summary>
    public TwoLineElement Tle { get; private set; }
    public Sgp4Propagator Sgp4 { get; private set; }
    /// <summary>
    /// 비교 궤적 [km, km/s]. 주 궤적(InertialStates)과 같은 시각 격자다.
    /// TLE 모드: 같은 기점 상태의 수치 전파(2체 + J2, EGM 상수, TEME). 궤도요소 + 항력: 항력 없는 전파. 그 밖에는 비어 있다
    /// </summary>
    public readonly List<StateVector> ComparisonStates = new List<StateVector>();
    public bool HasComparison { get { return ComparisonStates.Count > 0; } }
    /// <summary>비교 궤적과 주 궤적의 이름 (화면 표시용)</summary>
    public string ComparisonLabel { get { return Input.UseTle ? "수치 − SGP4" : "무항력 − 항력"; } }
    /// <summary>SGP4 가 예측 기간 안에 오류로 멈췄으면 그 내용 (예: 추락). 없으면 빈 문자열</summary>
    public string PropagationNote { get; private set; } = "";
    /// <summary>기점의 GMST [rad]. EKF 시연의 관성계를 이 각만큼 돌려 시각 0 에 ECEF 와 축을 맞춘다</summary>
    public double EpochGmst { get; private set; }

    public bool IsTleMode { get { return Input.UseTle; } }
    /// <summary>EKF 시연의 힘 모델에 J2 를 넣는가. TLE 모드에서는 비교 수치 전파와 같이 항상 넣는다</summary>
    public bool UsesJ2 { get { return Input.UseTle || Input.UseJ2; } }
    /// <summary>궤도요소 모드에서 항력을 넣었는가 (EKF 시연의 참값에도 항력이 들어간다)</summary>
    public bool UsesDrag { get { return !Input.UseTle && Input.UseDrag; } }

    public OrbitPredictionModel(OrbitPredictionInput input)
    {
        Validate(input);
        Input = input;
        Station = new GroundStation(new Geodetic(input.StationLatitudeDeg * DegToRad,
                                                 input.StationLongitudeDeg * DegToRad,
                                                 input.StationHeightKm));
        if (input.UseTle)
        {
            InitializeTle();
            PropagateTle();
        }
        else
        {
            Propagate();
        }
        ObserveAll();
        FindPasses();
    }

    static void Validate(OrbitPredictionInput input)
    {
        if (!input.UseTle)
        {
            if (input.PerigeeAltitude <= 0.0) throw new ArgumentException("근지점 고도는 0 km 보다 커야 한다");
            if (input.ApogeeAltitude < input.PerigeeAltitude) throw new ArgumentException("원지점 고도는 근지점 고도 이상이어야 한다");
            if (input.UseDrag && input.BallisticCoefficient <= 0.0) throw new ArgumentException("탄도계수 B 는 0 보다 커야 한다");
        }
        if (input.DurationHours <= 0.0) throw new ArgumentException("예측 기간은 0 h 보다 커야 한다");
        if (input.OutputInterval <= 0.0) throw new ArgumentException("출력 간격은 0 s 보다 커야 한다");
    }

    /// <summary>
    /// t = 0 상태벡터. EKF 시연이 쓰는 관성계 기준이다 (시각 t 의 ECEF = R₃(ωₑ t) × 이 관성계).
    /// 궤도요소 모드: 궤도요소에서 만든 상태.
    /// TLE 모드: SGP4 기점 상태(TEME)를 기점 GMST 만큼 z 축으로 돌린 상태. 시각 0 에 축이 PEF 와 일치한다.
    ///  이후 GMST82 증가율과 ωₑ 의 차이는 24시간에 6×10⁻⁷ rad(지표 4 m)로, 합성 관측 시연에는 영향이 없다.
    /// </summary>
    public StateVector InitialState()
    {
        if (Input.UseTle)
        {
            StateVector teme = InertialStates[0];
            return new StateVector(TemeConversion.TemeToPefPosition(teme.Position, EpochGmst),
                                   TemeConversion.TemeToPefPosition(teme.Velocity, EpochGmst));   // 속도는 회전만 (관성 속도 유지)
        }
        return ElementsInitialState();
    }

    /// <summary>궤도요소 → t = 0 상태벡터 (관성계)</summary>
    StateVector ElementsInitialState()
    {
        double rp = EarthConstants.Radius + Input.PerigeeAltitude;
        double ra = EarthConstants.Radius + Input.ApogeeAltitude;
        double a = 0.5 * (rp + ra);
        double e = (ra - rp) / (ra + rp);

        OrbitalElements oe = new OrbitalElements();
        oe.p = a * (1.0 - e * e);
        oe.e = e;
        oe.i = Input.InclinationDeg * DegToRad;
        oe.raan = Input.RaanDeg * DegToRad;
        oe.argp = Input.ArgPerigeeDeg * DegToRad;
        oe.nu = Input.TrueAnomalyDeg * DegToRad;

        SemiMajorAxis = a;
        Eccentricity = e;
        Period = ConstUtility.TWO_PI * MathUtility.Sqrt(a * a * a / EarthConstants.Mu);
        return OrbitConverter.ToState(EarthConstants.TwoBodyEarth, oe);
    }

    /// <summary>계획한 스텝 수. 출력 간격의 정수배로 끝 시각을 맞춘다 (EKF 시연이 관측 시각을 스텝 번호로 쓰기 때문)</summary>
    int PlannedStepCount
    {
        get { return (int)Math.Floor(Input.DurationHours * 3600.0 / Input.OutputInterval); }
    }

    /// <summary>실제로 계산한 스텝 수 (표본 수 − 1). TLE 모드에서 SGP4 가 중간에 멈추면 계획보다 작다</summary>
    public int StepCount
    {
        get { return Times.Count - 1; }
    }

    void Propagate()
    {
        if (Input.UseDrag)
        {
            PropagateWithDrag();
            return;
        }
        IForceModel force;
        if (Input.UseJ2) force = new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
        else force = new TwoBodyForce(EarthConstants.Mu);

        // M1 검증과 같은 설정: RK45, 상대 1e-12, 절대 1e-15
        PropagatorSettings settings = new PropagatorSettings();
        settings.Kind = IntegratorKind.RK45;
        settings.Step = 10.0;
        settings.RelTol = 1e-12;
        settings.AbsTol = 1e-15;
        settings.OutputInterval = Input.OutputInterval;

        EndTime = PlannedStepCount * Input.OutputInterval;
        List<PropagationSample> samples = new List<PropagationSample>();
        new OrbitPropagator(force).Propagate(ElementsInitialState(), 0.0, EndTime, settings, samples);

        for (int k = 0; k < samples.Count; k++)
        {
            Times.Add(samples[k].Time);
            InertialStates.Add(samples[k].State);
        }
    }

    /// <summary>
    /// 항력 포함 전파. 속도에 따라 변하는 힘은 IForceModel(위치만 받음)로 다룰 수 없어, M6 에서 검증한
    /// DragVariationalPropagator(상태 7개 r, v, B 와 Φ 를 함께 RK4 적분)를 출력 간격 스텝으로 쓴다. B 는 상수(Ḃ = 0).
    /// 같은 초기 상태에서 항력 없는 전파(RK45)를 비교 궤적으로 만든다.
    /// </summary>
    void PropagateWithDrag()
    {
        double j2 = Input.UseJ2 ? EarthConstants.J2 : 0.0;
        double step = Input.OutputInterval;
        int planned = PlannedStepCount;
        EndTime = planned * step;

        StateVector start = ElementsInitialState();
        double[] x0 = { start.Position.x, start.Position.y, start.Position.z,
                        start.Velocity.x, start.Velocity.y, start.Velocity.z, Input.BallisticCoefficient };
        DragVariationalPropagator propagator = new DragVariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2, DemoAtmosphere.Create());
        double[] s = AugmentedState.Create(x0, DragVariationalPropagator.Size);
        for (int k = 0; k <= planned; k++)
        {
            Times.Add(k * step);
            InertialStates.Add(new StateVector(new Vector3D(s[0], s[1], s[2]), new Vector3D(s[3], s[4], s[5])));
            if (k < planned) propagator.Step(s, step);
        }

        IForceModel force;
        if (Input.UseJ2) force = new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
        else force = new TwoBodyForce(EarthConstants.Mu);
        PropagatorSettings settings = new PropagatorSettings();
        settings.Kind = IntegratorKind.RK45;
        settings.Step = 10.0;
        settings.RelTol = 1e-12;
        settings.AbsTol = 1e-15;
        settings.OutputInterval = step;
        List<PropagationSample> samples = new List<PropagationSample>();
        new OrbitPropagator(force).Propagate(start, 0.0, EndTime, settings, samples);
        for (int k = 0; k < samples.Count && k < Times.Count; k++) ComparisonStates.Add(samples[k].State);
    }

    // ───────────────────────── TLE 모드 ─────────────────────────

    void InitializeTle()
    {
        if (string.IsNullOrEmpty(Input.TleLine1) || string.IsNullOrEmpty(Input.TleLine2))
            throw new ArgumentException("TLE 1행과 2행을 모두 넣어야 한다");

        Tle = TwoLineElement.Parse(Input.TleName, Input.TleLine1.TrimEnd(), Input.TleLine2.TrimEnd());
        if (!Tle.Line1ChecksumOk) throw new ArgumentException("TLE 1행 체크섬이 맞지 않는다 (69번째 칸)");
        if (!Tle.Line2ChecksumOk) throw new ArgumentException("TLE 2행 체크섬이 맞지 않는다 (69번째 칸)");

        Sgp4 = new Sgp4Propagator(Tle);
        if (Sgp4.InitError == Sgp4Error.DeepSpaceNotSupported)
            throw new ArgumentException("주기 " + Sgp4.PeriodMinutes.ToString("F1") + " 분인 심우주 TLE 는 지원하지 않는다 (저궤도 225 분 미만만)");
        if (Sgp4.InitError != Sgp4Error.None)
            throw new ArgumentException("SGP4 초기화 오류: " + Sgp4.InitError);

        SemiMajorAxis = Sgp4.SemiMajorAxisKm;      // Brouwer 평균 장반경 (WGS-72)
        Eccentricity = Tle.Eccentricity;
        Period = Sgp4.PeriodMinutes * 60.0;
        EpochGmst = GmstAt(0.0);
    }

    /// <summary>
    /// SGP4 로 출력 간격마다 TEME 상태를 만든다. 오류가 나면 그 앞 표본에서 멈춘다.
    /// 그다음 기점 상태에서 수치 전파(2체 + J2, EGM 상수, RK45 상대 1e-12)를 같은 끝 시각까지 돌린다. TEME 를 관성계로 본다.
    /// </summary>
    void PropagateTle()
    {
        int planned = PlannedStepCount;
        for (int k = 0; k <= planned; k++)
        {
            double t = k * Input.OutputInterval;
            Sgp4State state = Sgp4.Propagate(t / 60.0);   // SGP4 시각 단위는 분
            if (state.Error != Sgp4Error.None)
            {
                PropagationNote = "SGP4 가 T+" + (t / 3600.0).ToString("F2") + " h 에서 멈춤: " + state.Error;
                break;
            }
            Times.Add(t);
            InertialStates.Add(new StateVector(state.Position, state.Velocity));
        }
        if (Times.Count < 2) throw new ArgumentException("SGP4 가 기점 직후에 멈춰 궤적을 만들 수 없다. " + PropagationNote);
        EndTime = Times[Times.Count - 1];

        PropagatorSettings settings = new PropagatorSettings();
        settings.Kind = IntegratorKind.RK45;
        settings.Step = 10.0;
        settings.RelTol = 1e-12;
        settings.AbsTol = 1e-15;
        settings.OutputInterval = Input.OutputInterval;

        List<PropagationSample> samples = new List<PropagationSample>();
        J2Force force = new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2);
        new OrbitPropagator(force).Propagate(InertialStates[0], 0.0, EndTime, settings, samples);
        for (int k = 0; k < samples.Count && k < Times.Count; k++) ComparisonStates.Add(samples[k].State);
    }

    /// <summary>시각 t [s] 의 GMST [rad]. 기점 JD 를 (그해 1월 0일, 연중 일수 + t) 두 부분으로 넘겨 자릿수를 지킨다</summary>
    double GmstAt(double t)
    {
        return TemeConversion.Gmst82(Tle.EpochJulianDayBase, Tle.EpochDayOfYear + t / 86400.0);
    }

    /// <summary>
    /// 시각 t 의 지구 자전각 [rad] (관성계 x 축에서 ECEF x 축까지).
    /// 궤도요소 모드: ωₑ t. TLE 모드: GMST(기점 + t).
    /// </summary>
    public double EarthRotationAngle(double t)
    {
        if (Input.UseTle) return GmstAt(t);
        return EarthConstants.RotationRate * t;
    }

    /// <summary>시각 t 의 UTC 표시 문자열 (TLE 모드만). 표시용이라 System.DateTime 을 쓴다 (ms 단위 반올림)</summary>
    public string UtcLabel(double t, bool withDate)
    {
        DateTime epoch = new DateTime(Tle.EpochYear, 1, 1, 0, 0, 0, DateTimeKind.Utc).AddDays(Tle.EpochDayOfYear - 1.0);
        DateTime at = epoch.AddSeconds(t);
        return at.ToString(withDate ? "yyyy-MM-dd HH:mm:ss" : "MM-dd HH:mm:ss", System.Globalization.CultureInfo.InvariantCulture);
    }

    /// <summary>
    /// 표본 index 에서 비교 − 주 궤적 위치 차이를 주 궤적 상태 기준 RSW 로 나눈다 [km].
    /// R = 반지름, S = 진행(W × R), W = 궤도면 수직(r × v 방향).
    /// </summary>
    public Vector3D ComparisonMinusPrimaryRsw(int index)
    {
        Vector3D r = InertialStates[index].Position;
        Vector3D v = InertialStates[index].Velocity;
        Vector3D d = ComparisonStates[index].Position - r;
        Vector3D rHat = r.Normalized();
        Vector3D wHat = Vector3D.Cross(r, v).Normalized();
        Vector3D sHat = Vector3D.Cross(wHat, rHat);
        return new Vector3D(Vector3D.Dot(d, rHat), Vector3D.Dot(d, sHat), Vector3D.Dot(d, wHat));
    }

    // ───────────────────────── 관측 ─────────────────────────

    void ObserveAll()
    {
        for (int k = 0; k < Times.Count; k++)
        {
            StateVector ecef = EcefStateAt(k);
            Observations.Add(Station.Observe(ecef.Position, ecef.Velocity));
        }
    }

    /// <summary>
    /// 표본 index 의 ECEF 상태.
    /// 궤도요소 모드: SimpleEarthRotation (θ = ωₑ t). TLE 모드: TEME → PEF (GMST82, 극운동·UT1 − UTC 무시, M7-07 검증).
    /// </summary>
    public StateVector EcefStateAt(int index)
    {
        if (Input.UseTle)
        {
            double gmst = GmstAt(Times[index]);
            Vector3D r = InertialStates[index].Position;
            Vector3D v = InertialStates[index].Velocity;
            return new StateVector(TemeConversion.TemeToPefPosition(r, gmst), TemeConversion.TemeToPefVelocity(r, v, gmst));
        }
        return SimpleEarthRotation.InertialToEcef(Times[index], InertialStates[index]);
    }

    /// <summary>
    /// 고각이 MinElevation 을 넘는 구간을 통과로 묶는다.
    /// AOS·LOS 는 이웃 표본 사이 선형 보간이다.
    /// TCA 와 최대 고각은 최대 고각 표본 앞뒤 구간에서 에르미트 보간 위치로 황금분할 탐색한다 (RefinePeak).
    /// 표본 최대만 쓰면 높은 통과(78°)에서 최대 고각이 0.4° 낮게 나온다 (VZ-04 첫 실행).
    /// </summary>
    void FindPasses()
    {
        double minEl = Input.MinElevationDeg * DegToRad;
        bool inPass = false;
        PredictedPass pass = new PredictedPass();
        int peakIndex = 0;

        for (int k = 0; k < Observations.Count; k++)
        {
            double el = Observations[k].Elevation;
            bool visible = el >= minEl;

            if (visible && !inPass)
            {
                inPass = true;
                pass = new PredictedPass();
                pass.MaxElevationDeg = -90.0;
                if (k == 0)
                {
                    pass.AosTime = Times[0];
                    pass.StartedVisible = true;
                }
                else
                {
                    pass.AosTime = CrossingTime(k - 1, k, minEl);
                }
                pass.AosAzimuthDeg = Observations[k].Azimuth * RadToDeg;
            }

            if (visible && el * RadToDeg > pass.MaxElevationDeg)
            {
                pass.MaxElevationDeg = el * RadToDeg;
                pass.TcaTime = Times[k];
                pass.TcaRange = Observations[k].Range;
                peakIndex = k;
            }

            if (!visible && inPass)
            {
                inPass = false;
                pass.LosTime = CrossingTime(k - 1, k, minEl);
                pass.LosAzimuthDeg = Observations[k - 1].Azimuth * RadToDeg;
                RefinePeak(ref pass, peakIndex);
                Passes.Add(pass);
            }
        }

        if (inPass)
        {
            int last = Observations.Count - 1;
            pass.LosTime = Times[last];
            pass.LosAzimuthDeg = Observations[last].Azimuth * RadToDeg;
            pass.EndedVisible = true;
            RefinePeak(ref pass, peakIndex);
            Passes.Add(pass);
        }
    }

    /// <summary>
    /// 최대 고각 표본 k 의 앞뒤 구간 [t(k−1), t(k+1)] 에서 고각이 가장 큰 시각을 황금분할로 찾는다.
    /// 표본 사이 위치는 지구 고정 좌표의 위치·속도로 만든 3차 에르미트 보간이다 (EcefHermite).
    /// 세 표본 포물선은 천정 근처(78°)에서 고각 곡선이 뾰족해 0.13° 가 남아 쓰지 않는다 (VZ-04 둘째 실행).
    /// 표본이 구간 끝에 있으면 표본 값을 그대로 둔다. 거리(TcaRange)도 보간 위치로 다시 구한다.
    /// </summary>
    void RefinePeak(ref PredictedPass pass, int k)
    {
        if (k <= 0 || k >= Observations.Count - 1) return;
        const double GoldenRatio = 0.6180339887498949;   // (√5 − 1) / 2
        const double ToleranceSec = 1e-3;
        double lo = Times[k - 1];
        double hi = Times[k + 1];
        double x1 = hi - GoldenRatio * (hi - lo);
        double x2 = lo + GoldenRatio * (hi - lo);
        double f1 = ElevationAt(x1, k);
        double f2 = ElevationAt(x2, k);
        while (hi - lo > ToleranceSec)
        {
            if (f1 < f2)
            {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + GoldenRatio * (hi - lo);
                f2 = ElevationAt(x2, k);
            }
            else
            {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - GoldenRatio * (hi - lo);
                f1 = ElevationAt(x1, k);
            }
        }
        double tca = 0.5 * (lo + hi);
        double peak = ElevationAt(tca, k);
        if (peak * RadToDeg <= pass.MaxElevationDeg) return;   // 보간이 표본보다 낮으면 표본 값을 둔다
        pass.TcaTime = tca;
        pass.MaxElevationDeg = peak * RadToDeg;
        pass.TcaRange = Station.Observe(EcefHermite(tca, k), new Vector3D(0, 0, 0)).Range;
    }

    /// <summary>시각 t (표본 k−1 ~ k+1 사이) 의 고각 [rad]</summary>
    double ElevationAt(double t, int k)
    {
        return Station.Observe(EcefHermite(t, k), new Vector3D(0, 0, 0)).Elevation;
    }

    /// <summary>
    /// 표본 k−1 ~ k+1 사이 시각 t 의 지구 고정 위치. 이웃 두 표본의 위치 p₀, p₁ 과 속도 v₀, v₁ 로 3차 에르미트 보간한다.
    ///  τ = (t − t₀)/h,  p = (2τ³ − 3τ² + 1) p₀ + (τ³ − 2τ² + τ) h v₀ + (−2τ³ + 3τ²) p₁ + (τ³ − τ²) h v₁
    /// 10 s 간격 저궤도에서 보간 오차는 mm 수준이다.
    /// </summary>
    Vector3D EcefHermite(double t, int k)
    {
        int i0 = t < Times[k] ? k - 1 : k;
        StateVector a = EcefStateAt(i0);
        StateVector b = EcefStateAt(i0 + 1);
        double h = Times[i0 + 1] - Times[i0];
        double tau = (t - Times[i0]) / h;
        double tau2 = tau * tau;
        double tau3 = tau2 * tau;
        return (2.0 * tau3 - 3.0 * tau2 + 1.0) * a.Position + ((tau3 - 2.0 * tau2 + tau) * h) * a.Velocity
             + (-2.0 * tau3 + 3.0 * tau2) * b.Position + ((tau3 - tau2) * h) * b.Velocity;
    }

    /// <summary>표본 i0, i1 사이에서 고각이 level 을 지나는 시각 (선형 보간)</summary>
    double CrossingTime(int i0, int i1, double level)
    {
        double e0 = Observations[i0].Elevation;
        double e1 = Observations[i1].Elevation;
        double fraction = (level - e0) / (e1 - e0);
        return Times[i0] + fraction * (Times[i1] - Times[i0]);
    }

    /// <summary>
    /// 시각 t 의 관성계 위치를 이웃 표본 사이 선형 보간으로 구한다 (화면 표시용).
    /// 10 s 간격 저궤도에서 현(chord)과 호의 차이는 약 0.2 km 로, 화면 축척(1 단위 = 1000 km)에서 보이지 않는다.
    /// </summary>
    public Vector3D InertialPositionAt(double t)
    {
        int index;
        double fraction;
        Locate(t, out index, out fraction);
        Vector3D r0 = InertialStates[index].Position;
        if (fraction <= 0.0) return r0;
        return Vector3D.Lerp(r0, InertialStates[index + 1].Position, fraction);
    }

    /// <summary>t 바로 앞 표본 번호와 그 다음 표본까지의 비율 [0, 1)</summary>
    public void Locate(double t, out int index, out double fraction)
    {
        if (t <= Times[0])
        {
            index = 0;
            fraction = 0.0;
            return;
        }
        int last = Times.Count - 1;
        if (t >= Times[last])
        {
            index = last;
            fraction = 0.0;
            return;
        }
        // 출력 간격이 일정하므로 나눗셈으로 바로 찾는다
        index = (int)Math.Floor(t / Input.OutputInterval);
        if (index >= last) index = last - 1;
        fraction = (t - Times[index]) / (Times[index + 1] - Times[index]);
    }
}
