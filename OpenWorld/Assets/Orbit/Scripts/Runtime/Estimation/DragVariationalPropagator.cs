/// <summary>
/// 상태 7개 (r, v, B) 와 Φ 49개를 함께 RK4 로 적분한다 (docs/m6-answer-key.md 식 (2.5)).
///  확장 상태 s (56개): s[0..2] = r, s[3..5] = v, s[6] = B, s[7 + 7i + j] = Φᵢⱼ (행 우선)
///  ṙ = v, v̇ = a_grav(r) + a_d(r, v, B), Ḃ = 0, Φ̇ = AΦ
///  A = [[0, I, 0], [G + ∂a_d/∂r, ∂a_d/∂v, ∂a_d/∂B], [0, 0, 0]]
///   → Φ̇ 의 위치 행 = Φ 의 속도 행
///     Φ̇ 의 속도 행 = (G + D_r) Φ_위치 + D_v Φ_속도 + ∂a/∂B Φ_B
///     Φ̇ 의 B 행 = 0
/// M4 의 VariationalPropagator 와 달리 A 의 (속도, 속도) 블록이 0 이 아니다.
/// 작업 배열을 미리 잡아 두므로 한 인스턴스를 여러 스레드에서 같이 쓰면 안 된다.
/// </summary>
public sealed class DragVariationalPropagator : IVariationalPropagator
{
    public const int Size = 7;
    public const int AugmentedSize = Size + Size * Size;

    public int StateSize { get { return Size; } }

    readonly double mu;
    readonly double re;
    readonly double j2;
    readonly ExponentialDrag drag;

    readonly double[] k1 = new double[AugmentedSize];
    readonly double[] k2 = new double[AugmentedSize];
    readonly double[] k3 = new double[AugmentedSize];
    readonly double[] k4 = new double[AugmentedSize];
    readonly double[] work = new double[AugmentedSize];
    readonly double[,] g = new double[3, 3];
    readonly double[] dragAccel = new double[3];
    readonly double[,] dAdR = new double[3, 3];
    readonly double[,] dAdV = new double[3, 3];
    readonly double[] dAdB = new double[3];

    /// <param name="j2">J2 계수. 2체만 쓰려면 0 을 넘긴다</param>
    public DragVariationalPropagator(double mu, double re, double j2, ExponentialDrag drag)
    {
        this.mu = mu;
        this.re = re;
        this.j2 = j2;
        this.drag = drag;
    }

    /// <summary>확장 상태의 시간 미분 ds = f(s)</summary>
    public void Derivative(double[] s, double[] ds)
    {
        Vector3D r = new Vector3D(s[0], s[1], s[2]);
        Vector3D a = GravityGradient.Acceleration(r, mu, re, j2);
        GravityGradient.Gradient(r, mu, re, j2, g);
        drag.Evaluate(s, s[6], dragAccel, dAdR, dAdV, dAdB);

        ds[0] = s[3]; ds[1] = s[4]; ds[2] = s[5];
        ds[3] = a.x + dragAccel[0];
        ds[4] = a.y + dragAccel[1];
        ds[5] = a.z + dragAccel[2];
        ds[6] = 0.0;

        for (int col = 0; col < Size; col++)
        {
            for (int row = 0; row < 3; row++)
            {
                // 위치 행: Φ̇[row] = Φ[row + 3]
                ds[Size + Size * row + col] = s[Size + Size * (row + 3) + col];

                // 속도 행: Σ_m (G + D_r)[row, m] Φ[m] + Σ_m D_v[row, m] Φ[m + 3] + ∂a/∂B[row] Φ[6]
                double sum = 0.0;
                for (int m = 0; m < 3; m++)
                {
                    sum += (g[row, m] + dAdR[row, m]) * s[Size + Size * m + col];
                    sum += dAdV[row, m] * s[Size + Size * (m + 3) + col];
                }
                sum += dAdB[row] * s[Size + Size * 6 + col];
                ds[Size + Size * (row + 3) + col] = sum;
            }
            // B 행: 0
            ds[Size + Size * 6 + col] = 0.0;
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
