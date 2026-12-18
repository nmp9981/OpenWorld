using System.Collections.Generic;

/// <summary>EKF 추적 시연 설정</summary>
public struct EkfDemoSettings
{
    /// <summary>거리 잡음 σ [m]</summary>
    public double SigmaRangeM;
    /// <summary>방위각·고각 잡음 σ [deg]</summary>
    public double SigmaAngleDeg;
    /// <summary>사전 위치 오차 σ [m] (축마다)</summary>
    public double PriorPositionSigmaM;
    /// <summary>사전 속도 오차 σ [m/s] (축마다)</summary>
    public double PriorVelocitySigmaMps;
    public ulong Seed;
}

/// <summary>갱신 한 번의 결과</summary>
public struct EkfEpoch
{
    public double Time;
    /// <summary>추정 위치 오차 |r̂ − r| [m]</summary>
    public double PositionErrorM;
    /// <summary>3σ 위치 불확도 [m]. 3 × √(Pxx + Pyy + Pzz)</summary>
    public double ThreeSigmaM;
    /// <summary>정규화 혁신 제곱 (자유도 3)</summary>
    public double Nis;
}

/// <summary>
/// M5 와 같은 방식의 EKF 추적 시연 (docs/m5-answer-key.md).
///  ① 참값: 초기 상태(prediction.InitialState)를 VariationalPropagator(RK4) 로 출력 간격마다 전파한다. 필터와 같은 모델이다.
///     TLE 모드의 초기 상태는 SGP4 기점 상태이고, 참값 궤적은 SGP4 가 아니라 이 수치 전파다(합성 관측 시연).
///  ② 관측: 고각이 최소 고각 이상인 시각마다 ρ, Az, El 에 정규 잡음을 더한다.
///  ③ 사전 상태: 참값 + σ ⊙ 정규 난수. 필터는 이 값과 대각 P₀ 에서 출발한다.
///     궤도요소 모드는 시각 0 에서, TLE 모드는 첫 관측 시각에서 출발한다. TLE 기점과 첫 통과는 수 시간 떨어질 수 있는데
///     (ISS 예: 9.4 h), 그동안 P₀ 를 전파하면 위치 불확도가 수십 km 로 커져 첫 갱신의 선형화가 깨지고 필터가 거짓 수렴한다
///     (실제 오차 10 km, 3σ 14 m. M5 보고서의 「큰 초기 오차」 한계와 같은 현상).
///  ④ 갱신마다 위치 오차와 3σ 를 기록한다.
/// 결과를 미리 한 번에 계산하고, 화면은 시각에 맞춰 꺼내 보여 주기만 한다.
/// </summary>
public sealed class EkfTrackingDemo
{
    const double DegToRad = ConstUtility.PI / 180.0;

    public readonly List<EkfEpoch> Epochs = new List<EkfEpoch>();
    /// <summary>필터 시작 시점(사전 상태)의 위치 오차 [m]</summary>
    public double PriorPositionErrorM { get; private set; }
    /// <summary>필터 시작 시각 [s]. 궤도요소 모드 0, TLE 모드 첫 관측 시각</summary>
    public double PriorTime { get; private set; }
    public double PriorThreeSigmaM { get; private set; }
    public bool Diverged { get; private set; }
    /// <summary>관측이 하나도 없으면 false (통과가 없는 경우)</summary>
    public bool HasObservations { get; private set; }

    public EkfTrackingDemo(OrbitPredictionModel prediction, EkfDemoSettings settings)
    {
        OrbitPredictionInput input = prediction.Input;
        double step = input.OutputInterval;
        int stepCount = prediction.StepCount;
        double j2 = prediction.UsesJ2 ? EarthConstants.J2 : 0.0;
        double minEl = input.MinElevationDeg * DegToRad;
        double sigmaRange = settings.SigmaRangeM * 1e-3;     // km
        double sigmaAngle = settings.SigmaAngleDeg * DegToRad;

        RangeAzElModel model = new RangeAzElModel(prediction.Station, EarthConstants.RotationRate);

        // ① 참값 궤적과 ② 참 관측
        StateVector s0 = prediction.InitialState();
        double[] x0 = { s0.Position.x, s0.Position.y, s0.Position.z, s0.Velocity.x, s0.Velocity.y, s0.Velocity.z };
        VariationalPropagator truthPropagator = new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2);
        double[] s = VariationalPropagator.InitialAugmentedState(x0);

        List<double[]> truthStates = new List<double[]>();
        List<int> epochSteps = new List<int>();
        List<double> truthMeasurements = new List<double>();
        double[] y = new double[3];
        for (int k = 0; k <= stepCount; k++)
        {
            Vector3D r = new Vector3D(s[0], s[1], s[2]);
            truthStates.Add(new double[] { s[0], s[1], s[2], s[3], s[4], s[5] });
            Observation o = model.Predict(k * step, r, y);
            if (o.Elevation >= minEl)
            {
                epochSteps.Add(k);
                truthMeasurements.Add(y[0]);
                truthMeasurements.Add(y[1]);
                truthMeasurements.Add(y[2]);
            }
            if (k < stepCount) truthPropagator.Step(s, step);
        }

        HasObservations = epochSteps.Count > 0;

        // 필터 시작 표본. TLE 모드는 첫 관측 표본에서 시작한다 (위 ③ 설명)
        int startStep = 0;
        if (prediction.IsTleMode && HasObservations) startStep = epochSteps[0];
        PriorTime = startStep * step;

        // 관측 모델은 시각 τ 에서 ECEF = R₃(ωₑ τ) × 관성계로 계산한다. 시작 시각 t₀ 를 τ = 0 으로 옮기려면
        // 관성계를 ωₑ t₀ 만큼 돌린다: R₃(ωₑ τ) R₃(ωₑ t₀) = R₃(ωₑ (t₀ + τ)). 관측값(ρ, Az, El)은 그대로다.
        double shiftAngle = EarthConstants.RotationRate * PriorTime;
        double[] start = RotateState(truthStates[startStep], shiftAngle);
        for (int i = 0; i < 6; i++) x0[i] = start[i];

        // ③ 사전 상태와 잡음 관측 (M5 와 같은 순서: 사전 오차 6개 → 관측 시각 순서로 ρ, Az, El)
        GaussianRandom rng = new GaussianRandom(settings.Seed);
        double[] priorSigma = new double[6];
        double[] priorState = new double[6];
        double[,] p0 = new double[6, 6];
        for (int i = 0; i < 6; i++)
        {
            priorSigma[i] = i < 3 ? settings.PriorPositionSigmaM * 1e-3 : settings.PriorVelocitySigmaMps * 1e-3;
            priorState[i] = x0[i] + priorSigma[i] * rng.Next();
            p0[i, i] = priorSigma[i] * priorSigma[i];
        }
        PriorPositionErrorM = Distance(priorState, x0) * 1e3;
        PriorThreeSigmaM = 3.0 * MathUtility.Sqrt(p0[0, 0] + p0[1, 1] + p0[2, 2]) * 1e3;

        if (!HasObservations) return;

        double[] measurements = new double[truthMeasurements.Count];
        for (int e = 0; e < epochSteps.Count; e++)
        {
            measurements[3 * e] = truthMeasurements[3 * e] + sigmaRange * rng.Next();
            measurements[3 * e + 1] = truthMeasurements[3 * e + 1] + sigmaAngle * rng.Next();
            measurements[3 * e + 2] = truthMeasurements[3 * e + 2] + sigmaAngle * rng.Next();
        }

        // ④ EKF 실행
        int[] steps = epochSteps.ToArray();
        int[] filterSteps = new int[steps.Length];
        for (int e = 0; e < steps.Length; e++) filterSteps[e] = steps[e] - startStep;
        OrbitKalmanFilter filter = new OrbitKalmanFilter(
            new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2),
            model, step, stepCount - startStep, filterSteps, measurements, sigmaRange, sigmaAngle);
        KalmanFilterResult result = filter.Run(priorState, p0);
        Diverged = result.Diverged;

        for (int e = 0; e < result.UpdateCount; e++)
        {
            double[] truthRotated = RotateState(truthStates[steps[e]], shiftAngle);
            Vector3D truth = new Vector3D(truthRotated[0], truthRotated[1], truthRotated[2]);
            double dx = result.PosteriorStates[e, 0] - truth.x;
            double dy = result.PosteriorStates[e, 1] - truth.y;
            double dz = result.PosteriorStates[e, 2] - truth.z;
            double sx = result.PosteriorSigmas[e, 0];
            double sy = result.PosteriorSigmas[e, 1];
            double sz = result.PosteriorSigmas[e, 2];

            EkfEpoch epoch = new EkfEpoch();
            epoch.Time = steps[e] * step;
            epoch.PositionErrorM = MathUtility.Sqrt(dx * dx + dy * dy + dz * dz) * 1e3;
            epoch.ThreeSigmaM = 3.0 * MathUtility.Sqrt(sx * sx + sy * sy + sz * sz) * 1e3;
            epoch.Nis = result.Nis[e];
            Epochs.Add(epoch);
        }
    }

    /// <summary>상태 [r, v] 를 z 축으로 angle 만큼 돌린다 (좌표축 회전 R₃, SimpleEarthRotation 과 같은 방향). 속도도 회전만 한다</summary>
    static double[] RotateState(double[] x, double angle)
    {
        double c = MathUtility.Cos(angle);
        double sn = MathUtility.Sin(angle);
        return new double[]
        {
            c * x[0] + sn * x[1], -sn * x[0] + c * x[1], x[2],
            c * x[3] + sn * x[4], -sn * x[3] + c * x[4], x[5]
        };
    }

    static double Distance(double[] a, double[] b)
    {
        double dx = a[0] - b[0];
        double dy = a[1] - b[1];
        double dz = a[2] - b[2];
        return MathUtility.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    /// <summary>시각 t 까지 마지막으로 끝난 갱신의 번호. 아직 갱신이 없으면 −1</summary>
    public int LastEpochAtOrBefore(double t)
    {
        int found = -1;
        for (int e = 0; e < Epochs.Count; e++)
        {
            if (Epochs[e].Time > t) break;
            found = e;
        }
        return found;
    }
}
