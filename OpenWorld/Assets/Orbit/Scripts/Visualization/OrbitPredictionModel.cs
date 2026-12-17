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
/// 궤도요소 → 상태벡터 → 전파 → 지상국 관측 → 통과 예측.
/// 모두 검증을 마친 코드(M1 OrbitConverter·OrbitPropagator, M2 J2Force, M3 GroundStation·SimpleEarthRotation)를 조합한다.
/// 시각 0 에서 관성계와 ECEF 의 축이 일치한다고 둔다 (SimpleEarthRotation 과 같은 가정, 실제 날짜·UT1 과 연결하지 않음).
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

    public OrbitPredictionModel(OrbitPredictionInput input)
    {
        Validate(input);
        Input = input;
        Station = new GroundStation(new Geodetic(input.StationLatitudeDeg * DegToRad,
                                                 input.StationLongitudeDeg * DegToRad,
                                                 input.StationHeightKm));
        Propagate();
        ObserveAll();
        FindPasses();
    }

    static void Validate(OrbitPredictionInput input)
    {
        if (input.PerigeeAltitude <= 0.0) throw new ArgumentException("근지점 고도는 0 km 보다 커야 한다");
        if (input.ApogeeAltitude < input.PerigeeAltitude) throw new ArgumentException("원지점 고도는 근지점 고도 이상이어야 한다");
        if (input.DurationHours <= 0.0) throw new ArgumentException("예측 기간은 0 h 보다 커야 한다");
        if (input.OutputInterval <= 0.0) throw new ArgumentException("출력 간격은 0 s 보다 커야 한다");
    }

    /// <summary>궤도요소 → t = 0 상태벡터 (관성계)</summary>
    public StateVector InitialState()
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

    /// <summary>출력 간격의 정수배로 끝 시각을 맞춘다 (EKF 시연이 관측 시각을 스텝 번호로 쓰기 때문)</summary>
    public int StepCount
    {
        get { return (int)Math.Floor(Input.DurationHours * 3600.0 / Input.OutputInterval); }
    }

    void Propagate()
    {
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

        EndTime = StepCount * Input.OutputInterval;
        List<PropagationSample> samples = new List<PropagationSample>();
        new OrbitPropagator(force).Propagate(InitialState(), 0.0, EndTime, settings, samples);

        for (int k = 0; k < samples.Count; k++)
        {
            Times.Add(samples[k].Time);
            InertialStates.Add(samples[k].State);
        }
    }

    void ObserveAll()
    {
        for (int k = 0; k < Times.Count; k++)
        {
            StateVector ecef = SimpleEarthRotation.InertialToEcef(Times[k], InertialStates[k]);
            Observations.Add(Station.Observe(ecef.Position, ecef.Velocity));
        }
    }

    /// <summary>t 의 ECEF 상태</summary>
    public StateVector EcefStateAt(int index)
    {
        return SimpleEarthRotation.InertialToEcef(Times[index], InertialStates[index]);
    }

    /// <summary>
    /// 고각이 MinElevation 을 넘는 구간을 통과로 묶는다.
    /// AOS·LOS 는 이웃 표본 사이 선형 보간, TCA 는 표본 가운데 최대 고각 시각이다.
    /// </summary>
    void FindPasses()
    {
        double minEl = Input.MinElevationDeg * DegToRad;
        bool inPass = false;
        PredictedPass pass = new PredictedPass();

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
            }

            if (!visible && inPass)
            {
                inPass = false;
                pass.LosTime = CrossingTime(k - 1, k, minEl);
                pass.LosAzimuthDeg = Observations[k - 1].Azimuth * RadToDeg;
                Passes.Add(pass);
            }
        }

        if (inPass)
        {
            int last = Observations.Count - 1;
            pass.LosTime = Times[last];
            pass.LosAzimuthDeg = Observations[last].Azimuth * RadToDeg;
            pass.EndedVisible = true;
            Passes.Add(pass);
        }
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
