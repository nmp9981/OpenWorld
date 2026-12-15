/// <summary>
/// 칼만 필터의 측정 갱신 한 번과 공분산 전파 (docs/m5-answer-key.md 식 (2.2), (2.5)~(2.8)).
///  S = H P Hᵀ + R, K = P Hᵀ S⁻¹, x ← x + K y
///  P ← (I − KH) P (I − KH)ᵀ + K R Kᵀ (조셉 형식), 끝에 P ← (P + Pᵀ)/2 (Q-51)
///  NIS ν = yᵀ S⁻¹ y
/// R 은 대각(관측끼리 독립)이라 대각 성분만 받는다. S⁻¹ 은 콜레스키로 구한다.
/// 상태 크기·관측 크기를 생성자에서 받으므로 선형 손계산 모형(2×1, M5-01)과 궤도 필터(6×3)가 같은 코드를 쓴다.
/// 작업 배열을 미리 잡아 두므로 한 인스턴스를 여러 스레드에서 같이 쓰면 안 된다.
/// </summary>
public sealed class KalmanUpdate
{
    public readonly int StateSize;
    public readonly int MeasurementSize;

    /// <summary>마지막 갱신의 이득 K (n×m)</summary>
    public readonly double[,] Gain;
    /// <summary>마지막 갱신의 혁신 공분산 S (m×m)</summary>
    public readonly double[,] InnovationCovariance;
    /// <summary>마지막 갱신의 S⁻¹</summary>
    public readonly double[,] InnovationCovarianceInverse;
    /// <summary>마지막 갱신의 NIS</summary>
    public double Nis;

    readonly double[,] pht;       // P Hᵀ (n×m)
    readonly double[,] ikh;       // I − K H (n×n)
    readonly double[,] temp;      // (I − K H) P (n×n)

    public KalmanUpdate(int stateSize, int measurementSize)
    {
        StateSize = stateSize;
        MeasurementSize = measurementSize;
        Gain = new double[stateSize, measurementSize];
        InnovationCovariance = new double[measurementSize, measurementSize];
        InnovationCovarianceInverse = new double[measurementSize, measurementSize];
        pht = new double[stateSize, measurementSize];
        ikh = new double[stateSize, stateSize];
        temp = new double[stateSize, stateSize];
    }

    /// <summary>
    /// x, p 를 제자리에서 갱신한다. h 는 관측 행렬 (m×n), y 는 혁신 (m), rDiag 는 R 의 대각 (m).
    /// S 가 양의 정부호가 아니면 x, p 를 바꾸지 않고 false 를 돌려준다 (필터 발산).
    /// </summary>
    public bool Apply(double[] x, double[,] p, double[,] h, double[] y, double[] rDiag)
    {
        int n = StateSize;
        int m = MeasurementSize;

        // P Hᵀ
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < m; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < n; k++) sum += p[i, k] * h[j, k];
                pht[i, j] = sum;
            }
        }

        // 식 (2.5) S = H (P Hᵀ) + R
        for (int a = 0; a < m; a++)
        {
            for (int b = 0; b < m; b++)
            {
                double sum = 0.0;
                for (int k = 0; k < n; k++) sum += h[a, k] * pht[k, b];
                InnovationCovariance[a, b] = sum;
            }
            InnovationCovariance[a, a] += rDiag[a];
        }
        if (!NormalEquations.CholeskyInverse(InnovationCovariance, m, InnovationCovarianceInverse)) return false;

        // 식 (2.6) K = P Hᵀ S⁻¹, x ← x + K y
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < m; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < m; k++) sum += pht[i, k] * InnovationCovarianceInverse[k, j];
                Gain[i, j] = sum;
            }
        }
        for (int i = 0; i < n; i++)
        {
            double sum = 0.0;
            for (int j = 0; j < m; j++) sum += Gain[i, j] * y[j];
            x[i] += sum;
        }

        // 식 (2.8) NIS
        double nis = 0.0;
        for (int i = 0; i < m; i++)
        {
            double sum = 0.0;
            for (int j = 0; j < m; j++) sum += InnovationCovarianceInverse[i, j] * y[j];
            nis += y[i] * sum;
        }
        Nis = nis;

        // 식 (2.7) 조셉 형식: I − K H
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < m; k++) sum += Gain[i, k] * h[k, j];
                ikh[i, j] = (i == j ? 1.0 : 0.0) - sum;
            }
        }
        // temp = (I − KH) P
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < n; k++) sum += ikh[i, k] * p[k, j];
                temp[i, j] = sum;
            }
        }
        // P = temp (I − KH)ᵀ + K R Kᵀ
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < n; k++) sum += temp[i, k] * ikh[j, k];
                double krk = 0.0;
                for (int k = 0; k < m; k++) krk += Gain[i, k] * rDiag[k] * Gain[j, k];
                p[i, j] = sum + krk;
            }
        }
        Symmetrize(p, n);
        return true;
    }

    /// <summary>식 (2.2) P ← Φ P Φᵀ (Q = 0) 뒤 대칭화. work 는 n×n 작업 배열</summary>
    public static void Propagate(double[,] p, double[,] phi, int n, double[,] work)
    {
        // work = Φ P
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < n; k++) sum += phi[i, k] * p[k, j];
                work[i, j] = sum;
            }
        }
        // P = work Φᵀ
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double sum = 0.0;
                for (int k = 0; k < n; k++) sum += work[i, k] * phi[j, k];
                p[i, j] = sum;
            }
        }
        Symmetrize(p, n);
    }

    /// <summary>P ← (P + Pᵀ)/2. 반올림으로 생긴 비대칭을 지운다 (Q-51)</summary>
    public static void Symmetrize(double[,] p, int n)
    {
        for (int i = 0; i < n; i++)
        {
            for (int j = i + 1; j < n; j++)
            {
                double mean = 0.5 * (p[i, j] + p[j, i]);
                p[i, j] = mean;
                p[j, i] = mean;
            }
        }
    }
}
