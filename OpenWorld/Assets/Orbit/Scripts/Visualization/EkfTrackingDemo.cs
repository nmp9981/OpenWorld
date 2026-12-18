using System.Collections.Generic;

/// <summary>참값에 항력이 있을 때 필터가 그 모델 오차를 다루는 방식 (M6 의 F0·F1·F2)</summary>
public enum DragFilterModel
{
    /// <summary>F0: 항력 없는 6상태, 공정 잡음 없음</summary>
    IgnoreDrag,
    /// <summary>F1: 항력 없는 6상태 + 백색 가속도 공정 잡음(SNC)</summary>
    ProcessNoise,
    /// <summary>F2: 항력 포함 7상태, 탄도계수 B 추정</summary>
    EstimateBallistic
}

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
    /// <summary>true 면 첫 통과 관측으로 배치 궤도결정(M4)을 먼저 하고, 그 해와 공분산으로 EKF 를 시작한다</summary>
    public bool UseBatchInitialization;
    /// <summary>참값에 항력이 있을 때(prediction.UsesDrag) 필터 모델. 항력이 없으면 무시하고 F0 와 같다</summary>
    public DragFilterModel FilterModel;
    /// <summary>F2 의 B 사전 불확도 = 이 비율 × 참값 B (M6 기준 0.02)</summary>
    public double BPriorFraction;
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
    /// <summary>F2 의 탄도계수 추정값과 σ [m²/kg]. 다른 필터는 0</summary>
    public double BallisticEstimate;
    public double BallisticSigma;
}

/// <summary>
/// M5 와 같은 방식의 EKF 추적 시연 (docs/m5-answer-key.md).
///  ① 참값: 초기 상태(prediction.InitialState)를 VariationalPropagator(RK4) 로 출력 간격마다 전파한다. 필터와 같은 모델이다.
///     TLE 모드의 초기 상태는 SGP4 기점 상태이고, 참값 궤적은 SGP4 가 아니라 이 수치 전파다(합성 관측 시연).
///  ② 관측: 고각이 최소 고각 이상인 시각마다 ρ, Az, El 에 정규 잡음을 더한다.
///  ③ 사전 상태: 참값 + σ ⊙ 정규 난수. 필터는 이 값과 대각 P₀ 에서 출발한다.
///     궤도요소 모드는 시각 0 에서, TLE 모드와 배치 초기화는 첫 관측 시각에서 출발한다. TLE 기점과 첫 통과는 수 시간 떨어질 수 있는데
///     (ISS 예: 9.4 h), 그동안 P₀ 를 전파하면 위치 불확도가 수십 km 로 커져 첫 갱신의 선형화가 깨지고 필터가 거짓 수렴한다
///     (실제 오차 10 km, 3σ 14 m. M5 보고서의 「큰 초기 오차」 한계와 같은 현상).
///  ③′ 배치 초기화(선택): 첫 통과 관측만으로 M4 배치 최소제곱(사전 정보 없음)을 풀어 첫 관측 시각의 상태와 공분산을 얻는다.
///     사전 상태는 반복의 첫 추정값으로만 쓴다. EKF 는 그 해에서 출발해 둘째 통과부터 갱신한다(첫 통과 관측을 두 번 쓰지 않는다).
///     실제 운용의 「초기 궤도결정 → 추적」 순서다. 배치가 수렴하지 않으면 사전 상태에서 EKF 를 시작한다.
///  ③″ 항력(M6): 궤도요소 모드에서 항력을 넣으면 참값은 DragVariationalPropagator(B 상수)로 전파한다. 필터는
///     F0(항력 모름), F1(공정 잡음 q = 2×10⁻¹⁴ km²/s³), F2(B 를 7번째 상태로 추정, 사전 σ_B = 비율 × B) 가운데 하나다.
///     세 필터가 같은 관측을 쓰도록 B 사전 오차의 난수는 관측 잡음 뒤에 뽑는다.
///  ④ 갱신마다 위치 오차와 3σ 를 기록한다.
/// 결과를 미리 한 번에 계산하고, 화면은 시각에 맞춰 꺼내 보여 주기만 한다.
/// </summary>
public sealed class EkfTrackingDemo
{
    const double DegToRad = ConstUtility.PI / 180.0;
    /// <summary>배치 궤도결정에 필요한 첫 통과 관측 시각 수의 최소값 (관측 3×3 = 9 개 ≥ 상태 6 개)</summary>
    const int MinBatchEpochs = 3;
    /// <summary>F1 공정 잡음 스펙트럼 밀도 [km²/s³] (M6 Q-62)</summary>
    public const double DragProcessNoise = 2e-14;
    /// <summary>배치 초기화(F2)에서 위치·속도에 주는 사실상 무정보 사전 σ [km, km/s]</summary>
    const double UninformativePositionSigma = 1e3;
    const double UninformativeVelocitySigma = 1.0;

    public readonly List<EkfEpoch> Epochs = new List<EkfEpoch>();
    /// <summary>필터 시작 시점(사전 상태)의 위치 오차 [m]</summary>
    public double PriorPositionErrorM { get; private set; }
    /// <summary>필터 시작 시각 [s]. 궤도요소 모드 0, TLE 모드·배치 초기화는 첫 관측 시각</summary>
    public double PriorTime { get; private set; }
    public double PriorThreeSigmaM { get; private set; }
    public bool Diverged { get; private set; }
    /// <summary>관측이 하나도 없으면 false (통과가 없는 경우)</summary>
    public bool HasObservations { get; private set; }

    // ── 배치 초기화 결과 ──
    /// <summary>배치 초기화를 시도했는가</summary>
    public bool BatchAttempted { get; private set; }
    /// <summary>배치가 수렴해 EKF 초기값으로 쓰였는가</summary>
    public bool BatchUsed { get; private set; }
    /// <summary>배치를 쓰지 못한 이유 (BatchAttempted 이고 BatchUsed 가 아닐 때)</summary>
    public string BatchNote { get; private set; } = "";
    public int BatchEpochCount { get; private set; }
    public int BatchIterations { get; private set; }
    /// <summary>잔차 제곱합 J (정규화). 기대값은 관측 수 − 6</summary>
    public double BatchCost { get; private set; }
    public int BatchMeasurementCount { get; private set; }
    /// <summary>배치 해의 첫 관측 시각 위치 오차 [m]와 3σ [m]</summary>
    public double BatchPositionErrorM { get; private set; }
    public double BatchThreeSigmaM { get; private set; }
    /// <summary>배치에 쓴 마지막 관측 시각 [s] (첫 통과의 끝)</summary>
    public double BatchEndTime { get; private set; }

    // ── 항력 ──
    /// <summary>참값에 항력이 있는가</summary>
    public bool TruthHasDrag { get; private set; }
    /// <summary>실제로 쓴 필터 모델 (참값에 항력이 없으면 IgnoreDrag)</summary>
    public DragFilterModel FilterModel { get; private set; }
    public double TrueBallistic { get; private set; }
    public double PriorBallistic { get; private set; }
    public double PriorBallisticSigma { get; private set; }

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

        TruthHasDrag = prediction.UsesDrag;
        FilterModel = TruthHasDrag ? settings.FilterModel : DragFilterModel.IgnoreDrag;
        TrueBallistic = TruthHasDrag ? input.BallisticCoefficient : 0.0;
        bool estimateB = FilterModel == DragFilterModel.EstimateBallistic;
        int n = estimateB ? DragVariationalPropagator.Size : 6;
        ExponentialDrag atmosphere = DemoAtmosphere.Create();

        // ① 참값 궤적과 ② 참 관측. 항력이 있으면 7상태 적분기에 B 를 상수로 넣는다
        StateVector s0 = prediction.InitialState();
        double[] x0 = { s0.Position.x, s0.Position.y, s0.Position.z, s0.Velocity.x, s0.Velocity.y, s0.Velocity.z };
        IVariationalPropagator truthPropagator;
        double[] s;
        if (TruthHasDrag)
        {
            truthPropagator = new DragVariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2, atmosphere);
            double[] x0b = { x0[0], x0[1], x0[2], x0[3], x0[4], x0[5], TrueBallistic };
            s = AugmentedState.Create(x0b, DragVariationalPropagator.Size);
        }
        else
        {
            truthPropagator = new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2);
            s = VariationalPropagator.InitialAugmentedState(x0);
        }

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

        // 필터 시작 표본. TLE 모드와 배치 초기화는 첫 관측 표본에서 시작한다 (위 ③ 설명)
        int startStep = 0;
        if ((prediction.IsTleMode || settings.UseBatchInitialization) && HasObservations) startStep = epochSteps[0];
        PriorTime = startStep * step;

        // 관측 모델은 시각 τ 에서 ECEF = R₃(ωₑ τ) × 관성계로 계산한다. 시작 시각 t₀ 를 τ = 0 으로 옮기려면
        // 관성계를 ωₑ t₀ 만큼 돌린다: R₃(ωₑ τ) R₃(ωₑ t₀) = R₃(ωₑ (t₀ + τ)). 관측값(ρ, Az, El)은 그대로다.
        double shiftAngle = EarthConstants.RotationRate * PriorTime;
        double[] start = RotateState(truthStates[startStep], shiftAngle);
        for (int i = 0; i < 6; i++) x0[i] = start[i];

        // ③ 사전 상태와 잡음 관측 (M5 와 같은 순서: 사전 오차 6개 → 관측 시각 순서로 ρ, Az, El)
        GaussianRandom rng = new GaussianRandom(settings.Seed);
        double[] priorSigma = new double[n];
        double[] priorState = new double[n];
        double[,] p0 = new double[n, n];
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

        // F2 의 B 사전값. 관측 잡음 뒤에 뽑아 F0·F1·F2 가 같은 관측을 쓰게 한다
        if (estimateB)
        {
            priorSigma[6] = settings.BPriorFraction * TrueBallistic;
            priorState[6] = TrueBallistic + priorSigma[6] * rng.Next();
            p0[6, 6] = priorSigma[6] * priorSigma[6];
            PriorBallistic = priorState[6];
            PriorBallisticSigma = priorSigma[6];
        }

        int[] steps = epochSteps.ToArray();
        int[] filterSteps = new int[steps.Length];
        for (int e = 0; e < steps.Length; e++) filterSteps[e] = steps[e] - startStep;

        // EKF 가 처리할 관측의 첫 번호와 출발 상태·공분산. 기본은 모든 관측, 사전 상태, P₀
        int firstFilterEpoch = 0;
        double[] filterState = priorState;
        double[,] filterCovariance = p0;

        // ③′ 배치 초기화
        if (settings.UseBatchInitialization)
        {
            BatchAttempted = true;
            int passEpochs = FirstPassEpochCount(steps);
            BatchEpochCount = passEpochs;
            if (passEpochs < MinBatchEpochs)
            {
                BatchNote = "첫 통과의 관측 시각이 " + passEpochs + "개라 배치를 풀 수 없다 (" + MinBatchEpochs + "개 이상 필요)";
            }
            else
            {
                int[] batchSteps = new int[passEpochs];
                double[] batchMeasurements = new double[3 * passEpochs];
                for (int e = 0; e < passEpochs; e++)
                {
                    batchSteps[e] = filterSteps[e];
                    for (int i = 0; i < 3; i++) batchMeasurements[3 * e + i] = measurements[3 * e + i];
                }
                BatchMeasurementCount = batchMeasurements.Length;
                BatchEndTime = steps[passEpochs - 1] * step;

                BatchOrbitDetermination batch = new BatchOrbitDetermination(
                    NewFilterPropagator(estimateB, j2, atmosphere),
                    model, step, batchSteps[passEpochs - 1], batchSteps, batchMeasurements, sigmaRange, sigmaAngle);
                if (estimateB)
                {
                    // 한 통과로는 B 를 가늠할 수 없어 B 에만 사전 정보를 준다. 위치·속도 사전 σ 는 사실상 무정보로 둔다
                    double[] batchSigma = new double[n];
                    for (int i = 0; i < 3; i++) batchSigma[i] = UninformativePositionSigma;
                    for (int i = 3; i < 6; i++) batchSigma[i] = UninformativeVelocitySigma;
                    batchSigma[6] = priorSigma[6];
                    batch.SetPrior(priorState, batchSigma);
                }
                BatchResult result = batch.Run(priorState);
                BatchIterations = result.Iterations;
                BatchCost = result.Cost;

                if (result.SingularNormal)
                {
                    BatchNote = "정규방정식이 특이해 배치를 풀 수 없다";
                }
                else if (!result.Converged)
                {
                    BatchNote = "배치가 " + result.Iterations + "회 안에 수렴하지 않았다";
                }
                else
                {
                    BatchUsed = true;
                    BatchPositionErrorM = Distance(result.Estimate, x0) * 1e3;
                    BatchThreeSigmaM = 3.0 * MathUtility.Sqrt(result.Covariance[0, 0] + result.Covariance[1, 1] + result.Covariance[2, 2]) * 1e3;
                    filterState = result.Estimate;
                    filterCovariance = result.Covariance;
                    firstFilterEpoch = passEpochs;
                }
            }
        }

        // ④ EKF 실행 (배치를 썼으면 둘째 통과의 관측부터)
        int filterEpochCount = steps.Length - firstFilterEpoch;
        if (filterEpochCount == 0) return;
        int[] ekfSteps = new int[filterEpochCount];
        double[] ekfMeasurements = new double[3 * filterEpochCount];
        for (int e = 0; e < filterEpochCount; e++)
        {
            ekfSteps[e] = filterSteps[firstFilterEpoch + e];
            for (int i = 0; i < 3; i++) ekfMeasurements[3 * e + i] = measurements[3 * (firstFilterEpoch + e) + i];
        }

        OrbitKalmanFilter filter = new OrbitKalmanFilter(
            NewFilterPropagator(estimateB, j2, atmosphere),
            model, step, stepCount - startStep, ekfSteps, ekfMeasurements, sigmaRange, sigmaAngle);
        if (FilterModel == DragFilterModel.ProcessNoise) filter.ProcessNoise = DragProcessNoise;
        KalmanFilterResult filterResult = filter.Run(filterState, filterCovariance);
        Diverged = filterResult.Diverged;

        for (int e = 0; e < filterResult.UpdateCount; e++)
        {
            int originalStep = steps[firstFilterEpoch + e];
            double[] truthRotated = RotateState(truthStates[originalStep], shiftAngle);
            double dx = filterResult.PosteriorStates[e, 0] - truthRotated[0];
            double dy = filterResult.PosteriorStates[e, 1] - truthRotated[1];
            double dz = filterResult.PosteriorStates[e, 2] - truthRotated[2];
            double sx = filterResult.PosteriorSigmas[e, 0];
            double sy = filterResult.PosteriorSigmas[e, 1];
            double sz = filterResult.PosteriorSigmas[e, 2];

            EkfEpoch epoch = new EkfEpoch();
            epoch.Time = originalStep * step;
            epoch.PositionErrorM = MathUtility.Sqrt(dx * dx + dy * dy + dz * dz) * 1e3;
            epoch.ThreeSigmaM = 3.0 * MathUtility.Sqrt(sx * sx + sy * sy + sz * sz) * 1e3;
            epoch.Nis = filterResult.Nis[e];
            if (estimateB)
            {
                epoch.BallisticEstimate = filterResult.PosteriorStates[e, 6];
                epoch.BallisticSigma = filterResult.PosteriorSigmas[e, 6];
            }
            Epochs.Add(epoch);
        }
    }

    /// <summary>필터·배치의 동역학 모델. F2 는 항력 포함 7상태, 나머지는 2체(+ J2) 6상태</summary>
    static IVariationalPropagator NewFilterPropagator(bool estimateB, double j2, ExponentialDrag atmosphere)
    {
        if (estimateB) return new DragVariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2, atmosphere);
        return new VariationalPropagator(EarthConstants.Mu, EarthConstants.Radius, j2);
    }

    /// <summary>첫 통과의 관측 시각 수. 관측 표본 번호가 1 씩 이어지는 동안을 한 통과로 본다</summary>
    static int FirstPassEpochCount(int[] steps)
    {
        int count = 1;
        while (count < steps.Length && steps[count] == steps[count - 1] + 1) count++;
        return count;
    }

    /// <summary>
    /// 상태 [r, v] 를 z 축으로 angle 만큼 돌린다 (좌표축 회전 R₃, SimpleEarthRotation 과 같은 방향). 속도도 회전만 한다.
    /// 항력 가속도는 v − ω×r 로 계산하므로 z 축 회전에 대해 형태가 같다
    /// </summary>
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
