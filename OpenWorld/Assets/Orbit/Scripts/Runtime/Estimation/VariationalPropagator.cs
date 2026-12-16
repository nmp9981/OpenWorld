/// <summary>
/// 상태 6개와 상태천이행렬 Φ 36개를 함께 RK4 로 적분한다 (docs/m4-answer-key.md 2.3절, Q-41·42).
///  확장 상태 s (42개): s[0..2] = r, s[3..5] = v, s[6 + 6i + j] = Φᵢⱼ (행 우선)
///  ṙ = v, v̇ = a(r), Φ̇ = AΦ, A = [[0, I], [G, 0]]
///   → Φ̇ 의 위 3행 = Φ 의 아래 3행, 아래 3행 = G × (Φ 의 위 3행)
/// 한 스텝마다 배열을 새로 만들지 않도록 작업 배열을 미리 잡아 둔다. 그래서 한 인스턴스를 여러 스레드에서 같이 쓰면 안 된다.
/// </summary>
public sealed class VariationalPropagator : IVariationalPropagator
{
    public const int AugmentedSize = 42;

    public int StateSize { get { return 6; } }

    readonly double mu;
    readonly double re;
    readonly double j2;

    readonly double[] k1 = new double[AugmentedSize];
    readonly double[] k2 = new double[AugmentedSize];
    readonly double[] k3 = new double[AugmentedSize];
    readonly double[] k4 = new double[AugmentedSize];
    readonly double[] work = new double[AugmentedSize];
    readonly double[,] g = new double[3, 3];

    /// <param name="j2">J2 계수. 2체만 쓰려면 0 을 넘긴다</param>
    public VariationalPropagator(double mu, double re, double j2)
    {
        this.mu = mu;
        this.re = re;
        this.j2 = j2;
    }

    /// <summary>초기 상태 x0 (6개) 와 Φ(0) = I 로 확장 상태를 만든다</summary>
    public static double[] InitialAugmentedState(double[] x0)
    {
        double[] s = new double[AugmentedSize];
        for (int i = 0; i < 6; i++) s[i] = x0[i];
        for (int i = 0; i < 6; i++) s[6 + 6 * i + i] = 1.0;
        return s;
    }

    /// <summary>Φᵢⱼ 를 꺼낸다 (행 = 시각 t 의 상태 성분, 열 = 초기 상태 성분)</summary>
    public static double Phi(double[] s, int i, int j)
    {
        return s[6 + 6 * i + j];
    }

    /// <summary>확장 상태의 시간 미분 ds = f(s)</summary>
    public void Derivative(double[] s, double[] ds)
    {
        Vector3D r = new Vector3D(s[0], s[1], s[2]);
        Vector3D a = GravityGradient.Acceleration(r, mu, re, j2);
        GravityGradient.Gradient(r, mu, re, j2, g);

        ds[0] = s[3]; ds[1] = s[4]; ds[2] = s[5];
        ds[3] = a.x; ds[4] = a.y; ds[5] = a.z;

        for (int row = 0; row < 3; row++)
        {
            for (int col = 0; col < 6; col++)
            {
                // 위 3행: Φ̇[row] = Φ[row + 3]
                ds[6 + 6 * row + col] = s[6 + 6 * (row + 3) + col];
                // 아래 3행: Φ̇[row + 3] = Σ_m G[row, m] Φ[m]
                ds[6 + 6 * (row + 3) + col] = g[row, 0] * s[6 + col]
                                            + g[row, 1] * s[6 + 6 + col]
                                            + g[row, 2] * s[6 + 12 + col];
            }
        }
    }

    /// <summary>고전 RK4 한 스텝. s 를 제자리에서 h 만큼 진행한다</summary>
    public void Step(double[] s, double h)
    {
        int n = AugmentedSize;
        Derivative(s, k1);
        for (int i = 0; i < n; i++) work[i] = s[i] + 0.5 * h * k1[i];
        Derivative(work, k2);
        for (int i = 0; i < n; i++) work[i] = s[i] + 0.5 * h * k2[i];
        Derivative(work, k3);
        for (int i = 0; i < n; i++) work[i] = s[i] + h * k3[i];
        Derivative(work, k4);
        for (int i = 0; i < n; i++) s[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
}
