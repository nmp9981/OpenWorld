using System.Collections.Generic;

/// <summary>배치 최소제곱 궤도결정 결과. 배열 크기는 상태 개수 n (M4·M5 는 6, M6 의 항력 포함 배치는 7)</summary>
public sealed class BatchResult
{
    /// <summary>추정 초기 상태 x̂ (마지막 보정 후) [km, km/s, (B m²/kg)]</summary>
    public double[] Estimate;
    /// <summary>공분산 P (마지막 반복)</summary>
    public double[,] Covariance;
    /// <summary>정규행렬 N = P⁻¹ (마지막 반복). NEES 계산에 쓴다</summary>
    public double[,] Normal;
    /// <summary>가중 잔차 제곱합 J (마지막 반복)</summary>
    public double Cost;
    /// <summary>수행한 반복 수</summary>
    public int Iterations;
    /// <summary>멈춤 조건에 도달했는가</summary>
    public bool Converged;
    /// <summary>정규행렬 콜레스키 실패로 멈췄는가</summary>
    public bool SingularNormal;
    /// <summary>반복마다의 J (보정 전 상태에서 계산)</summary>
    public readonly List<double> CostHistory = new List<double>();
    /// <summary>반복마다의 max |Δxᵢ| / √Pᵢᵢ</summary>
    public readonly List<double> StepRatioHistory = new List<double>();
    /// <summary>첫 반복의 보정량 Δx (M5-02: 선형화 칼만 필터와 비교)</summary>
    public double[] FirstStep;
    /// <summary>첫 반복의 공분산 P</summary>
    public double[,] FirstCovariance;
    /// <summary>마지막 반복의 정규화 잔차 Δy/σ (관측 시각 순서, 시각마다 ρ, Az, El)</summary>
    public double[] NormalizedResiduals;

    public BatchResult(int stateSize)
    {
        Estimate = new double[stateSize];
        Covariance = new double[stateSize, stateSize];
        Normal = new double[stateSize, stateSize];
        FirstStep = new double[stateSize];
        FirstCovariance = new double[stateSize, stateSize];
    }
}

/// <summary>
/// 배치 최소제곱 궤도결정, 가우스-뉴턴 (docs/m4-answer-key.md 1.3절, 2.5절).
///  1. x ← 초기값
///  2. x 로 상태와 Φ 를 적분하고 관측 시각마다 Δy = z − h(x(t)), H_x = [H_r, 0] Φ 를 구해 N, b, J 를 쌓는다
///  3. 콜레스키로 Δx = N⁻¹ b, P = L⁻ᵀ L⁻¹
///  4. x ← x + Δx. 모든 |Δxᵢ| < StopRatio √Pᵢᵢ 이면 멈춤, 아니면 2 로. MaxIterations 를 넘으면 수렴 실패
/// 사전 정보(SetPrior)를 주면 N, b, J 에 사전 항을 더한다 (docs/m5-answer-key.md 식 (2.10)).
///  N = P₀⁻¹ + Σ Hᵀ W H, b = P₀⁻¹ (x̄₀ − x) + Σ Hᵀ W Δy, J = (x − x̄₀)ᵀ P₀⁻¹ (x − x̄₀) + Σ Δyᵀ W Δy
///  P₀ 는 대각만 받는다. 사전 항은 단위 행 eᵢ 를 관측 하나처럼 더해 같은 NormalEquations.Add 로 쌓는다.
/// 상태 크기 n 은 적분기가 정한다 (6, 또는 B 를 포함한 7: docs/m6-answer-key.md 식 (2.5)). 관측은 위치에만 의존하므로 H_x = [H_r, 0] Φ.
/// 관측 시각은 적분 스텝의 정수배로 준다 (epochSteps[k] × step 초). 목록은 반복 중에 바꾸지 않는다.
/// </summary>
public sealed class BatchOrbitDetermination
{
    public int MaxIterations = 20;
    public double StopRatio = 1e-5;

    readonly IVariationalPropagator propagator;
    readonly int n;
    readonly RangeAzElModel model;
    readonly double step;
    readonly int stepCount;
    readonly int[] epochSteps;
    readonly double[] measurements;
    readonly double[] weights = new double[RangeAzElModel.Size];
    readonly double[] sigmas = new double[RangeAzElModel.Size];

    readonly NormalEquations normal;
    readonly double[] predicted = new double[RangeAzElModel.Size];
    readonly double[,] hPosition = new double[3, 3];
    readonly double[] hRow;

    double[] priorState;                         // null 이면 사전 정보 없음 (M4)
    readonly double[] priorWeight;

    /// <param name="step">적분 스텝 [s]</param>
    /// <param name="stepCount">적분 스텝 수 (호 길이 = step × stepCount)</param>
    /// <param name="epochSteps">관측 시각의 스텝 번호 (오름차순)</param>
    /// <param name="measurements">관측값. 시각마다 ρ [km], Az [rad], El [rad] 순서 (길이 3 × 시각 수)</param>
    /// <param name="sigmaRange">ρ 잡음 σ [km]</param>
    /// <param name="sigmaAngle">Az·El 잡음 σ [rad]</param>
    public BatchOrbitDetermination(IVariationalPropagator propagator, RangeAzElModel model, double step, int stepCount,
                                   int[] epochSteps, double[] measurements, double sigmaRange, double sigmaAngle)
    {
        this.propagator = propagator;
        this.model = model;
        this.step = step;
        this.stepCount = stepCount;
        this.epochSteps = epochSteps;
        this.measurements = measurements;
        sigmas[0] = sigmaRange; sigmas[1] = sigmaAngle; sigmas[2] = sigmaAngle;
        for (int i = 0; i < RangeAzElModel.Size; i++) weights[i] = 1.0 / (sigmas[i] * sigmas[i]);

        n = propagator.StateSize;
        normal = new NormalEquations(n);
        hRow = new double[n];
        priorWeight = new double[n];
    }

    /// <summary>사전 상태 x̄₀ 와 사전 표준편차 σ (P₀ = diag(σ²)) 를 준다</summary>
    public void SetPrior(double[] state, double[] sigma)
    {
        priorState = new double[n];
        for (int i = 0; i < n; i++)
        {
            priorState[i] = state[i];
            priorWeight[i] = 1.0 / (sigma[i] * sigma[i]);
        }
    }

    public BatchResult Run(double[] initialGuess)
    {
        BatchResult result = new BatchResult(n);
        result.NormalizedResiduals = new double[measurements.Length];
        double[] x = new double[n];
        for (int i = 0; i < n; i++) x[i] = initialGuess[i];
        double[] dx = new double[n];

        for (int iter = 1; iter <= MaxIterations; iter++)
        {
            Accumulate(x, result.NormalizedResiduals);
            result.Iterations = iter;
            result.CostHistory.Add(normal.Cost);
            result.Cost = normal.Cost;
            CopyMatrix(normal.Matrix, result.Normal);

            if (!normal.Solve(dx, result.Covariance))
            {
                result.SingularNormal = true;
                break;
            }

            if (iter == 1)
            {
                for (int i = 0; i < n; i++) result.FirstStep[i] = dx[i];
                CopyMatrix(result.Covariance, result.FirstCovariance);
            }

            double worstRatio = 0.0;
            for (int i = 0; i < n; i++)
            {
                x[i] += dx[i];
                double ratio = MathUtility.Abs(dx[i]) / MathUtility.Sqrt(result.Covariance[i, i]);
                if (ratio > worstRatio) worstRatio = ratio;
            }
            result.StepRatioHistory.Add(worstRatio);

            if (worstRatio < StopRatio)
            {
                result.Converged = true;
                break;
            }
        }

        for (int i = 0; i < n; i++) result.Estimate[i] = x[i];
        return result;
    }

    /// <summary>상태 x 로 한 번 적분하며 정규방정식을 쌓는다 (식 (2.12))</summary>
    void Accumulate(double[] x, double[] normalizedResiduals)
    {
        normal.Clear();
        if (priorState != null)
        {
            // 사전 항: 단위 행 eᵢ, 잔차 x̄₀ᵢ − xᵢ, 가중치 1/σᵢ²
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++) hRow[j] = i == j ? 1.0 : 0.0;
                normal.Add(hRow, priorState[i] - x[i], priorWeight[i]);
            }
        }
        double[] s = AugmentedState.Create(x, n);
        int next = 0;   // 다음에 처리할 관측 시각의 번호

        for (int k = 0; k <= stepCount && next < epochSteps.Length; k++)
        {
            if (k == epochSteps[next])
            {
                double t = k * step;
                Vector3D r = new Vector3D(s[0], s[1], s[2]);
                model.PredictWithPartials(t, r, predicted, hPosition, null);

                for (int i = 0; i < RangeAzElModel.Size; i++)
                {
                    int index = 3 * next + i;
                    double residual = measurements[index] - predicted[i];
                    if (i == 1) residual = MathUtility.WrapToPi(residual);   // 방위각 잔차는 (−π, π] 로 감싼다

                    // H_x 행 i = Σ_m H_r[i, m] Φ[m, ·]  (속도 편미분 블록은 0, 식 (2.11))
                    for (int j = 0; j < n; j++)
                    {
                        hRow[j] = hPosition[i, 0] * AugmentedState.Phi(s, n, 0, j)
                                + hPosition[i, 1] * AugmentedState.Phi(s, n, 1, j)
                                + hPosition[i, 2] * AugmentedState.Phi(s, n, 2, j);
                    }
                    normal.Add(hRow, residual, weights[i]);
                    normalizedResiduals[index] = residual / sigmas[i];
                }
                next++;
            }
            if (k < stepCount) propagator.Step(s, step);
        }
    }

    static void CopyMatrix(double[,] from, double[,] to)
    {
        int n = from.GetLength(0);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) to[i, j] = from[i, j];
    }
}
