/// <summary>
/// 표준 정규 난수 (평균 0, 분산 1). Box–Muller 변환 (docs/m4-answer-key.md 식 (2.15)).
///  u₁ = 1 − U, u₂ = U′ (U, U′ = RandomD.NextDouble(), [0, 1))
///  z₀ = √(−2 ln u₁) cos(2πu₂), z₁ = √(−2 ln u₁) sin(2πu₂)
/// u₁ 을 1 − U 로 두어 ln 0 을 피한다. 한 쌍을 만들어 z₀, z₁ 순서로 내준다.
/// </summary>
public sealed class GaussianRandom
{
    RandomD uniform;      // 구조체라 필드로 들고 제자리에서 상태를 바꾼다
    double spare;
    bool hasSpare;

    public GaussianRandom(ulong seed)
    {
        uniform = new RandomD(seed);
    }

    public double Next()
    {
        if (hasSpare)
        {
            hasSpare = false;
            return spare;
        }

        double u1 = 1.0 - uniform.NextDouble();
        double u2 = uniform.NextDouble();
        double z0, z1;
        BoxMuller(u1, u2, out z0, out z1);
        spare = z1;
        hasSpare = true;
        return z0;
    }

    /// <summary>균등난수 한 쌍 (u₁ ∈ (0, 1], u₂ ∈ [0, 1)) → 정규 난수 한 쌍. H-10 손계산 확인용으로 따로 둔다</summary>
    public static void BoxMuller(double u1, double u2, out double z0, out double z1)
    {
        double radius = MathUtility.Sqrt(-2.0 * MathUtility.Log(u1));
        double angle = ConstUtility.TWO_PI * u2;
        z0 = radius * MathUtility.Cos(angle);
        z1 = radius * MathUtility.Sin(angle);
    }
}
