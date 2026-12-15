/// <summary>순차 필터(EKF·LKF) 궤도 추적 결과</summary>
public sealed class KalmanFilterResult
{
    /// <summary>호 끝(t_f) 의 추정 상태 [km, km/s]. LKF 는 기준 궤적 + 편차</summary>
    public double[] State = new double[6];
    /// <summary>호 끝의 공분산 P</summary>
    public double[,] Covariance = new double[6, 6];
    /// <summary>LKF 만: 호 끝의 편차 δx (EKF 는 0)</summary>
    public double[] Deviation = new double[6];
    /// <summary>갱신마다의 NIS (관측 시각 순서)</summary>
    public double[] Nis;
    public double NisSum;
    /// <summary>수행한 갱신 수</summary>
    public int UpdateCount;
    /// <summary>S 가 양의 정부호가 아니어서 멈췄는가 (발산)</summary>
    public bool Diverged;

    /// <summary>모든 갱신, 모든 성분에서의 max P⁺ᵢᵢ / P⁻ᵢᵢ (M5-05)</summary>
    public double MaxDiagonalRatio;
    /// <summary>갱신 뒤 P 의 콜레스키가 실패한 횟수 (M5-05)</summary>
    public int NonPositiveUpdates;

    // 첫 갱신 기록 (M5-03 ①, 정답지 표 3)
    public int FirstUpdateStep = -1;
    public double[] FirstPriorState = new double[6];
    public double[,] FirstPriorCovariance = new double[6, 6];
    public double[] FirstPredicted = new double[3];
    public double[] FirstInnovation = new double[3];
    public double[,] FirstInnovationCovariance = new double[3, 3];
    public double[,] FirstGain = new double[6, 3];
    public double[] FirstPosteriorState = new double[6];
    public double[,] FirstPosteriorCovariance = new double[6, 6];
    public double FirstNis;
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
/// 공정 잡음 Q 는 0 이다 (필터 모델 = 참값 모델).
/// </summary>
public sealed class OrbitKalmanFilter
{
    /// <summary>true 이면 LKF, false 이면 EKF</summary>
    public bool Linearized;

    readonly VariationalPropagator propagator;
    readonly RangeAzElModel model;
    readonly double step;
    readonly int stepCount;
    readonly int[] epochSteps;
    readonly double[] measurements;
    readonly double[] rDiag = new double[RangeAzElModel.Size];

    readonly KalmanUpdate updater = new KalmanUpdate(6, RangeAzElModel.Size);
    readonly double[] augmented = new double[VariationalPropagator.AugmentedSize];
    readonly double[,] phi = new double[6, 6];
    readonly double[,] work = new double[6, 6];
    readonly double[] predicted = new double[RangeAzElModel.Size];
    readonly double[,] hPosition = new double[3, 3];
    readonly double[,] h = new double[RangeAzElModel.Size, 6];
    readonly double[] innovation = new double[RangeAzElModel.Size];
    readonly double[] priorDiagonal = new double[6];
    readonly double[,] lower = new double[6, 6];

    /// <param name="step">적분 스텝 [s]</param>
    /// <param name="stepCount">적분 스텝 수 (호 끝 = step × stepCount)</param>
    /// <param name="epochSteps">관측 시각의 스텝 번호 (오름차순)</param>
    /// <param name="measurements">관측값. 시각마다 ρ [km], Az [rad], El [rad] 순서</param>
    /// <param name="sigmaRange">ρ 잡음 σ [km]</param>
    /// <param name="sigmaAngle">Az·El 잡음 σ [rad]</param>
    public OrbitKalmanFilter(VariationalPropagator propagator, RangeAzElModel model, double step, int stepCount,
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
    }

    /// <summary>사전 상태 x̄₀ 와 사전 공분산 P₀ 에서 출발해 호 끝까지 추적한다</summary>
    public KalmanFilterResult Run(double[] priorState, double[,] priorCovariance)
    {
        KalmanFilterResult result = new KalmanFilterResult();
        result.Nis = new double[epochSteps.Length];

        // EKF: x = 추정 상태. LKF: x = 기준 궤적 x*, deviation = δx
        double[] x = new double[6];
        double[] deviation = new double[6];
        double[,] p = new double[6, 6];
        for (int i = 0; i < 6; i++)
        {
            x[i] = priorState[i];
            for (int j = 0; j < 6; j++) p[i, j] = priorCovariance[i, j];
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

        for (int i = 0; i < 6; i++)
        {
            result.State[i] = Linearized ? x[i] + deviation[i] : x[i];
            result.Deviation[i] = deviation[i];
            for (int j = 0; j < 6; j++) result.Covariance[i, j] = p[i, j];
        }
        return result;
    }

    /// <summary>관측 시각 k 의 갱신. S 가 양의 정부호가 아니면 false</summary>
    bool Update(int k, int index, double[] x, double[] deviation, double[,] p, KalmanFilterResult result)
    {
        double t = k * step;
        model.PredictWithPartials(t, new Vector3D(x[0], x[1], x[2]), predicted, hPosition, null);

        // 식 (2.4) H = [∂h/∂r_관성, 0]
        for (int i = 0; i < RangeAzElModel.Size; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                h[i, j] = hPosition[i, j];
                h[i, j + 3] = 0.0;
            }
        }

        // 식 (2.3) 혁신. LKF 는 식 (2.9) y = z − h(x*) − H δx⁻
        for (int i = 0; i < RangeAzElModel.Size; i++)
        {
            double y = measurements[3 * index + i] - predicted[i];
            if (i == 1) y = MathUtility.WrapToPi(y);
            if (Linearized)
            {
                for (int j = 0; j < 6; j++) y -= h[i, j] * deviation[j];
            }
            innovation[i] = y;
        }

        bool first = result.FirstUpdateStep < 0;
        if (first)
        {
            result.FirstUpdateStep = k;
            for (int i = 0; i < 6; i++)
            {
                result.FirstPriorState[i] = Linearized ? x[i] + deviation[i] : x[i];
                for (int j = 0; j < 6; j++) result.FirstPriorCovariance[i, j] = p[i, j];
            }
            for (int i = 0; i < 3; i++)
            {
                result.FirstPredicted[i] = predicted[i];
                result.FirstInnovation[i] = innovation[i];
            }
        }
        for (int i = 0; i < 6; i++) priorDiagonal[i] = p[i, i];

        double[] target = Linearized ? deviation : x;
        if (!updater.Apply(target, p, h, innovation, rDiag)) return false;

        result.Nis[index] = updater.Nis;
        result.NisSum += updater.Nis;
        result.UpdateCount++;

        // M5-05 기록: 대각 감소와 양의 정부호
        for (int i = 0; i < 6; i++)
        {
            double ratio = p[i, i] / priorDiagonal[i];
            if (ratio > result.MaxDiagonalRatio) result.MaxDiagonalRatio = ratio;
        }
        if (!NormalEquations.Cholesky(p, 6, lower)) result.NonPositiveUpdates++;

        if (first)
        {
            for (int i = 0; i < 6; i++)
            {
                result.FirstPosteriorState[i] = Linearized ? x[i] + deviation[i] : x[i];
                for (int j = 0; j < 6; j++) result.FirstPosteriorCovariance[i, j] = p[i, j];
                for (int j = 0; j < 3; j++) result.FirstGain[i, j] = updater.Gain[i, j];
            }
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++) result.FirstInnovationCovariance[i, j] = updater.InnovationCovariance[i, j];
            result.FirstNis = updater.Nis;
        }
        return true;
    }

    /// <summary>한 스텝 전파: 상태와 Φ 를 RK4 로 적분하고 P ← Φ P Φᵀ (LKF 는 δx ← Φ δx 도)</summary>
    void Propagate(double[] x, double[] deviation, double[,] p)
    {
        // 확장 상태 [x, I₆] 를 작업 배열에 채운다 (스텝마다 Φ 를 I 에서 다시 시작)
        for (int i = 0; i < VariationalPropagator.AugmentedSize; i++) augmented[i] = 0.0;
        for (int i = 0; i < 6; i++)
        {
            augmented[i] = x[i];
            augmented[6 + 6 * i + i] = 1.0;
        }
        propagator.Step(augmented, step);

        for (int i = 0; i < 6; i++)
        {
            x[i] = augmented[i];
            for (int j = 0; j < 6; j++) phi[i, j] = VariationalPropagator.Phi(augmented, i, j);
        }

        if (Linearized)
        {
            double[] moved = new double[6];
            for (int i = 0; i < 6; i++)
            {
                double sum = 0.0;
                for (int j = 0; j < 6; j++) sum += phi[i, j] * deviation[j];
                moved[i] = sum;
            }
            for (int i = 0; i < 6; i++) deviation[i] = moved[i];
        }

        KalmanUpdate.Propagate(p, phi, 6, work);
    }
}
