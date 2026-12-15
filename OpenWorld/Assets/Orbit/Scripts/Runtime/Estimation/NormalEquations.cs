/// <summary>
/// 가중 최소제곱의 정규방정식 (docs/m4-answer-key.md 2.5절, 식 (2.12)·(2.13)).
///  N = Σ hᵀ w h, b = Σ hᵀ w Δy, J = Σ w Δy²  (관측 하나씩 더한다)
///  콜레스키 N = L Lᵀ, Δx = N⁻¹ b, P = L⁻ᵀ L⁻¹
/// P 는 L⁻¹ 을 구한 뒤 Pᵢⱼ = Σ_k (L⁻¹)ₖᵢ (L⁻¹)ₖⱼ 로 계산한다. (i, j) 와 (j, i) 가 같은 순서로 더해져 대칭이 정확히 보장된다.
/// 직선 맞춤 (M4-01) 과 궤도결정 (M4-02~) 이 이 클래스를 같이 쓴다.
/// </summary>
public sealed class NormalEquations
{
    public readonly int Size;
    /// <summary>정규행렬 N (대칭)</summary>
    public readonly double[,] Matrix;
    /// <summary>오른쪽 벡터 b</summary>
    public readonly double[] Vector;
    /// <summary>가중 잔차 제곱합 J</summary>
    public double Cost;
    /// <summary>더한 관측 수</summary>
    public int Count;

    public NormalEquations(int size)
    {
        Size = size;
        Matrix = new double[size, size];
        Vector = new double[size];
    }

    public void Clear()
    {
        for (int i = 0; i < Size; i++)
        {
            Vector[i] = 0.0;
            for (int j = 0; j < Size; j++) Matrix[i, j] = 0.0;
        }
        Cost = 0.0;
        Count = 0;
    }

    /// <summary>관측 하나: 편미분 행 h (길이 Size), 잔차 Δy, 가중치 w = 1/σ²</summary>
    public void Add(double[] h, double residual, double weight)
    {
        for (int a = 0; a < Size; a++)
        {
            double wh = weight * h[a];
            Vector[a] += wh * residual;
            for (int b = 0; b < Size; b++) Matrix[a, b] += wh * h[b];
        }
        Cost += weight * residual * residual;
        Count++;
    }

    /// <summary>
    /// Δx 와 P 를 구한다. N 이 양의 정부호가 아니면(피벗 ≤ 0) false.
    /// </summary>
    public bool Solve(double[] dx, double[,] covariance)
    {
        if (!CholeskyInverse(Matrix, Size, covariance)) return false;

        // Δx = P b
        for (int i = 0; i < Size; i++)
        {
            double sum = 0.0;
            for (int j = 0; j < Size; j++) sum += covariance[i, j] * Vector[j];
            dx[i] = sum;
        }
        return true;
    }

    /// <summary>
    /// 대칭 양의 정부호 행렬 m 의 역행렬. m = L Lᵀ 로 나눈 뒤 m⁻¹ = L⁻ᵀ L⁻¹.
    /// m 은 아래삼각(j ≤ i)만 읽는다. 피벗이 0 이하이면 false.
    /// 칼만 필터의 S⁻¹ (M5) 도 이 함수를 쓴다.
    /// </summary>
    public static bool CholeskyInverse(double[,] m, int n, double[,] inverse)
    {
        double[,] lower = new double[n, n];
        if (!Cholesky(m, n, lower)) return false;

        double[,] lowerInv = LowerTriangularInverse(lower, n);

        // (L⁻¹)ₖᵢ 는 k ≥ i 에서만 0 이 아니므로 k 는 max(i, j) 부터 더한다
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                int start = i > j ? i : j;
                double sum = 0.0;
                for (int k = start; k < n; k++) sum += lowerInv[k, i] * lowerInv[k, j];
                inverse[i, j] = sum;
            }
        }
        return true;
    }

    /// <summary>콜레스키 분해 m = L Lᵀ. 피벗이 0 이하이면 false (양의 정부호 아님)</summary>
    public static bool Cholesky(double[,] m, int n, double[,] lower)
    {
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double s = m[i, j];
                for (int k = 0; k < j; k++) s -= lower[i, k] * lower[j, k];
                if (i == j)
                {
                    if (!(s > 0.0)) return false;   // NaN 도 실패로 본다
                    lower[i, i] = MathUtility.Sqrt(s);
                }
                else
                {
                    lower[i, j] = s / lower[j, j];
                }
            }
        }
        return true;
    }

    /// <summary>아래삼각행렬의 역행렬 (역시 아래삼각)</summary>
    static double[,] LowerTriangularInverse(double[,] lower, int n)
    {
        double[,] inv = new double[n, n];
        for (int i = 0; i < n; i++)
        {
            inv[i, i] = 1.0 / lower[i, i];
            for (int j = 0; j < i; j++)
            {
                double s = 0.0;
                for (int k = j; k < i; k++) s += lower[i, k] * inv[k, j];
                inv[i, j] = -s / lower[i, i];
            }
        }
        return inv;
    }

    /// <summary>가우스 소거 (부분 피벗) 로 행렬식을 구한다. m 은 바꾸지 않는다 (M4-05)</summary>
    public static double Determinant(double[,] m, int n)
    {
        double[,] a = new double[n, n];
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) a[i, j] = m[i, j];

        double det = 1.0;
        for (int c = 0; c < n; c++)
        {
            // 피벗 행: 열 c 에서 절댓값이 가장 큰 행
            int p = c;
            for (int r = c + 1; r < n; r++)
                if (MathUtility.Abs(a[r, c]) > MathUtility.Abs(a[p, c])) p = r;
            if (p != c)
            {
                for (int k = 0; k < n; k++)
                {
                    double tmp = a[c, k]; a[c, k] = a[p, k]; a[p, k] = tmp;
                }
                det = -det;
            }
            det *= a[c, c];
            if (a[c, c] == 0.0) return 0.0;
            for (int r = c + 1; r < n; r++)
            {
                double f = a[r, c] / a[c, c];
                for (int k = c; k < n; k++) a[r, k] -= f * a[c, k];
            }
        }
        return det;
    }
}
