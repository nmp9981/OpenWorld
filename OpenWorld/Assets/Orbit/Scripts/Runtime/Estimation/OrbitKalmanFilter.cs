/// <summary>순차 필터(EKF·LKF) 궤도 추적 결과. 배열 크기는 상태 개수 n (M5 는 6, M6 의 항력 포함 필터는 7)</summary>
public sealed class KalmanFilterResult
{
    public readonly int StateSize;

    /// <summary>호 끝(t_f) 의 추정 상태 [km, km/s, (B m²/kg)]. LKF 는 기준 궤적 + 편차</summary>
    public double[] State;
    /// <summary>호 끝의 공분산 P</summary>
    public double[,] Covariance;
    /// <summary>LKF 만: 호 끝의 편차 δx (EKF 는 0)</summary>
    public double[] Deviation;
    /// <summary>갱신마다의 NIS (관측 시각 순서)</summary>
    public double[] Nis;
    public double NisSum;
    /// <summary>수행한 갱신 수</summary>
    public int UpdateCount;
    /// <summary>S 가 양의 정부호가 아니어서 멈췄는가 (발산)</summary>
    public bool Diverged;

    /// <summary>모든 갱신, 모든 성분에서의 max P⁺ᵢᵢ / P⁻ᵢᵢ (M5-05, M6-09)</summary>
    public double MaxDiagonalRatio;
    /// <summary>갱신 뒤 P 의 콜레스키가 실패한 횟수 (M5-05, M6-09)</summary>
    public int NonPositiveUpdates;

    /// <summary>갱신마다 갱신 직후의 x̂⁺ 와 √P⁺ᵢᵢ ([관측 번호, 성분]). M6 관찰 O-5 (B 추정 과정)</summary>
    public double[,] PosteriorStates;
    public double[,] PosteriorSigmas;

    // 첫 갱신 기록 (M5-03 ①, M6-06 ①)
    public int FirstUpdateStep = -1;
    public double[] FirstPriorState;
    public double[,] FirstPriorCovariance;
    public double[] FirstPredicted = new double[3];
    public double[] FirstInnovation = new double[3];
    public double[,] FirstInnovationCovariance = new double[3, 3];
    public double[,] FirstGain;
    public double[] FirstPosteriorState;
    public double[,] FirstPosteriorCovariance;
    public double FirstNis;

    public KalmanFilterResult(int stateSize, int epochCount)
    {
        StateSize = stateSize;
        State = new double[stateSize];
        Covariance = new double[stateSize, stateSize];
        Deviation = new double[stateSize];
        Nis = new double[epochCount];
        PosteriorStates = new double[epochCount, stateSize];
        PosteriorSigmas = new double[epochCount, stateSize];
        FirstPriorState = new double[stateSize];
        FirstPriorCovariance = new double[stateSize, stateSize];
        FirstGain = new double[stateSize, 3];
        FirstPosteriorState = new double[stateSize];
        FirstPosteriorCovariance = new double[stateSize, stateSize];
    }
}

/// <summary>
/// 지상국 거리·방위각·고각 관측으로 궤도를 순차 추적하는 칼만 필터 (docs/m5-answer-key.md 1.3절, 2.2·2.3절).
///  스텝 k = 0, 1, …, stepCount 에서 ① k 가 관측 시각이면 갱신 ② k < stepCount 이면 한 스텝 전파.
///  전파: 상태와 Φ(초기값 I)를 RK4 한 스텝 적분한 뒤 P ← Φ P Φᵀ. 스텝마다 Φ 를 I 에서 다시 시작한다.
///  갱신: 세 관측을 한 번에 처리하는 벡터 갱신 (KalmanUpdate). 방위각 혁신은 (−π, π] 로 감싼다.
/// 두 방식:
///  EKF (Linearized = false): 관측 시각마다 현재 추정 x̂⁻ 에서 h, H 를 계산한다 (식 (2.1)~(2.8)).
///  LKF (Linearized = true): 기준 궤적 x* 를 사전 상태에서 출발해 고정하고 편차 δx 만 추정한다 (식 (2.9)).
///   y = z − h(x*) − H δx⁻, δx 전파는 δx ← Φ δx.
/// 상태 크기는 적분기가 정한다 (6: 위치·속도, 7: 위치·속도·탄도계수 B, docs/m6-answer-key.md 식 (2.5)).
///  관측은 위치에만 의존하므로 H 의 위치 열 밖은 모두 0 이다.
/// 공정 잡음 (docs/m6-answer-key.md 식 (2.6)): ProcessNoise = q > 0 이면 전파마다 위치·속도 블록에 Q_d 를 더한다.
///  P⁻ = Φ P⁺ Φᵀ + Q_d. q = 0 (기본값) 이면 M5 와 같다.
/// </summary>
public sealed class OrbitKalmanFilter
{
    /// <summary>true 이면 LKF, false 이면 EKF</summary>
    public bool Linearized;
    /// <summary>백색 가속도 잡음 스펙트럼 밀도 q [km²/s³] (세 축 같음). 0 이면 공정 잡음 없음</summary>
    public double ProcessNoise;

    readonly IVariationalPropagator propagator;
    readonly RangeAzElModel model;
    readonly double step;
    readonly int stepCount;
    readonly int[] epochSteps;
    readonly double[] measurements;
    readonly double[] rDiag = new double[RangeAzElModel.Size];
    readonly int n;

    readonly KalmanUpdate updater;
    readonly double[] augmented;
    readonly double[,] phi;
    readonly double[,] work;
    readonly double[,] noise = new double[6, 6];
    readonly double[] predicted = new double[RangeAzElModel.Size];
    readonly double[,] hPosition = new double[3, 3];
    readonly double[,] h;
    readonly double[] innovation = new double[RangeAzElModel.Size];
    readonly double[] priorDiagonal;
    readonly double[,] lower;

    /// <param name="step">적분 스텝 [s]</param>
    /// <param name="stepCount">적분 스텝 수 (호 끝 = step × stepCount)</param>
    /// <param name="epochSteps">관측 시각의 스텝 번호 (오름차순)</param>
    /// <param name="measurements">관측값. 시각마다 ρ [km], Az [rad], El [rad] 순서</param>
    /// <param name="sigmaRange">ρ 잡음 σ [km]</param>
    /// <param name="sigmaAngle">Az·El 잡음 σ [rad]</param>
    public OrbitKalmanFilter(IVariationalPropagator propagator, RangeAzElModel model, double step, int stepCount,
                             int[] epochSteps, double[] measurements, double sigmaRange, double sigmaAngle)
    {
        this.propagator = propagator;
        this.model = model;
        this.step = step;
        this.stepCount = stepCount;
        this.epochSteps = epochSteps;
        this.measurements = measurements;
        rDiag[0] = sigmaRange * sigmaRange;
        rDiag[1] = sigmaAngle * sigmaAngle;
        rDiag[2] = sigmaAngle * sigmaAngle;

        n = propagator.StateSize;
        updater = new KalmanUpdate(n, RangeAzElModel.Size);
        augmented = new double[n + n * n];
        phi = new double[n, n];
        work = new double[n, n];
        h = new double[RangeAzElModel.Size, n];
        priorDiagonal = new double[n];
        lower = new double[n, n];
    }

    /// <summary>
    /// 식 (2.6) 한 스텝(dt)의 이산 공정 잡음 Q_d (6×6) 를 qd 에 쓴다.
    ///  위치-위치 q dt³/3, 위치-속도 q dt²/2, 속도-속도 q dt (축마다 같고 축끼리는 0)
    /// </summary>
    public static void WhiteAccelerationNoise(double q, double dt, double[,] qd)
    {
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) qd[i, j] = 0.0;
        for (int i = 0; i < 3; i++)
        {
            qd[i, i] = q * dt * dt * dt / 3.0;
            qd[i, i + 3] = q * dt * dt / 2.0;
            qd[i + 3, i] = qd[i, i + 3];
            qd[i + 3, i + 3] = q * dt;
        }
    }

    /// <summary>사전 상태 x̄₀ 와 사전 공분산 P₀ 에서 출발해 호 끝까지 추적한다</summary>
    public KalmanFilterResult Run(double[] priorState, double[,] priorCovariance)
    {
        KalmanFilterResult result = new KalmanFilterResult(n, epochSteps.Length);
        if (ProcessNoise > 0.0) WhiteAccelerationNoise(ProcessNoise, step, noise);

        // EKF: x = 추정 상태. LKF: x = 기준 궤적 x*, deviation = δx
        double[] x = new double[n];
        double[] deviation = new double[n];
        double[,] p = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            x[i] = priorState[i];
            for (int j = 0; j < n; j++) p[i, j] = priorCovariance[i, j];
        }

        int next = 0;   // 다음에 처리할 관측 시각의 번호
        for (int k = 0; k <= stepCount; k++)
        {
            if (next < epochSteps.Length && k == epochSteps[next])
            {
                if (!Update(k, next, x, deviation, p, result))
                {
                    result.Diverged = true;
                    break;
                }
                next++;
            }
            if (k < stepCount) Propagate(x, deviation, p);
        }

        for (int i = 0; i < n; i++)
        {
            result.State[i] = Linearized ? x[i] + deviation[i] : x[i];
            result.Deviation[i] = deviation[i];
            for (int j = 0; j < n; j++) result.Covariance[i, j] = p[i, j];
        }
        return result;
    }

    /// <summary>관측 시각 k 의 갱신. S 가 양의 정부호가 아니면 false</summary>
    bool Update(int k, int index, double[] x, double[] deviation, double[,] p, KalmanFilterResult result)
    {
        double t = k * step;
        model.PredictWithPartials(t, new Vector3D(x[0], x[1], x[2]), predicted, hPosition, null);

        // 식 (2.4) H = [∂h/∂r_관성, 0]  (속도·B 열은 0)
        for (int i = 0; i < RangeAzElModel.Size; i++)
        {
            for (int j = 0; j < n; j++) h[i, j] = j < 3 ? hPosition[i, j] : 0.0;
        }

        // 식 (2.3) 혁신. LKF 는 식 (2.9) y = z − h(x*) − H δx⁻
        for (int i = 0; i < RangeAzElModel.Size; i++)
        {
            double y = measurements[3 * index + i] - predicted[i];
            if (i == 1) y = MathUtility.WrapToPi(y);
            if (Linearized)
            {
                for (int j = 0; j < n; j++) y -= h[i, j] * deviation[j];
            }
            innovation[i] = y;
        }

        bool first = result.FirstUpdateStep < 0;
        if (first)
        {
            result.FirstUpdateStep = k;
            for (int i = 0; i < n; i++)
            {
                result.FirstPriorState[i] = Linearized ? x[i] + deviation[i] : x[i];
                for (int j = 0; j < n; j++) result.FirstPriorCovariance[i, j] = p[i, j];
            }
            for (int i = 0; i < 3; i++)
            {
                result.FirstPredicted[i] = predicted[i];
                result.FirstInnovation[i] = innovation[i];
            }
        }
        for (int i = 0; i < n; i++) priorDiagonal[i] = p[i, i];

        double[] target = Linearized ? deviation : x;
        if (!updater.Apply(target, p, h, innovation, rDiag)) return false;

        result.Nis[index] = updater.Nis;
        result.NisSum += updater.Nis;
        result.UpdateCount++;

        // M5-05·M6-09 기록: 대각 감소와 양의 정부호
        for (int i = 0; i < n; i++)
        {
            double ratio = p[i, i] / priorDiagonal[i];
            if (ratio > result.MaxDiagonalRatio) result.MaxDiagonalRatio = ratio;
        }
        if (!NormalEquations.Cholesky(p, n, lower)) result.NonPositiveUpdates++;

        for (int i = 0; i < n; i++)
        {
            result.PosteriorStates[index, i] = Linearized ? x[i] + deviation[i] : x[i];
            result.PosteriorSigmas[index, i] = MathUtility.Sqrt(p[i, i]);
        }

        if (first)
        {
            for (int i = 0; i < n; i++)
            {
                result.FirstPosteriorState[i] = Linearized ? x[i] + deviation[i] : x[i];
                for (int j = 0; j < n; j++) result.FirstPosteriorCovariance[i, j] = p[i, j];
                for (int j = 0; j < 3; j++) result.FirstGain[i, j] = updater.Gain[i, j];
            }
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) result.FirstInnovationCovariance[i, j] = updater.InnovationCovariance[i, j];
            result.FirstNis = updater.Nis;
        }
        return true;
    }

    /// <summary>한 스텝 전파: 상태와 Φ 를 RK4 로 적분하고 P ← Φ P Φᵀ (+ Q_d). LKF 는 δx ← Φ δx 도</summary>
    void Propagate(double[] x, double[] deviation, double[,] p)
    {
        // 확장 상태 [x, I] 를 작업 배열에 채운다 (스텝마다 Φ 를 I 에서 다시 시작)
        AugmentedState.Reset(augmented, x, n);
        propagator.Step(augmented, step);

        for (int i = 0; i < n; i++)
        {
            x[i] = augmented[i];
            for (int j = 0; j < n; j++) phi[i, j] = AugmentedState.Phi(augmented, n, i, j);
        }

        if (Linearized)
        {
            double[] moved = new double[n];
            for (int i = 0; i < n; i++)
            {
                double sum = 0.0;
                for (int j = 0; j < n; j++) sum += phi[i, j] * deviation[j];
                moved[i] = sum;
            }
            for (int i = 0; i < n; i++) deviation[i] = moved[i];
        }

        KalmanUpdate.Propagate(p, phi, n, work);

        // 식 (2.6) 공정 잡음. Q_d 는 대칭이므로 더한 뒤에도 P 는 대칭이다
        if (ProcessNoise > 0.0)
        {
            for (int i = 0; i < 6; i++)
                for (int j = 0; j < 6; j++) p[i, j] += noise[i, j];
        }
    }
}
