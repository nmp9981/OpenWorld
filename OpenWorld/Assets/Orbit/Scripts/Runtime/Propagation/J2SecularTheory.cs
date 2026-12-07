/// <summary>
/// J2 1차 영년율 해석식 (docs/m2-answer-key.md 2.2절).
/// p = a(1 − e²), n = √(μ/a³), K = n J2 (Rₑ/p)²
///  - Ω̇ = −(3/2) K cos i
///  - ω̇ = (3/4) K (5cos²i − 1)
/// 단위: 거리 km, 각 rad, 변화율 rad/s.
/// </summary>
public static class J2SecularTheory
{
    /// <summary>K = n J2 (Rₑ/p)² [rad/s]</summary>
    public static double RateScale(double mu, double radius, double j2, double a, double e)
    {
        double n = MathUtility.Sqrt(mu / (a * a * a));
        double p = a * (1.0 - e * e);
        double ratio = radius / p;
        return n * j2 * ratio * ratio;
    }

    /// <summary>승교점 적경 변화율 Ω̇ [rad/s]</summary>
    public static double RaanRate(double mu, double radius, double j2, double a, double e, double inc)
    {
        double k = RateScale(mu, radius, j2, a, e);
        return -1.5 * k * MathUtility.Cos(inc);
    }

    /// <summary>근지점 인수 변화율 ω̇ [rad/s]</summary>
    public static double ArgpRate(double mu, double radius, double j2, double a, double e, double inc)
    {
        double k = RateScale(mu, radius, j2, a, e);
        double c = MathUtility.Cos(inc);
        return 0.75 * k * (5.0 * c * c - 1.0);
    }

    /// <summary>
    /// 목표 세차율 raanRate [rad/s] 를 내는 경사각 [rad]. cos i = −Ω̇ / (1.5 K).
    /// 해가 없으면(|cos i| > 1) NaN.
    /// </summary>
    public static double InclinationForRaanRate(double mu, double radius, double j2, double a, double e, double raanRate)
    {
        double k = RateScale(mu, radius, j2, a, e);
        double c = -raanRate / (1.5 * k);
        if (c > 1.0 || c < -1.0) return double.NaN;
        return Acos(c);
    }

    /// <summary>
    /// 임계 경사각 i_c = arccos(1/√5) [rad] (순행 쪽 해).
    /// cos i = 1/√5 이면 sin i = 2/√5 이므로 atan2(2, 1) 과 같다. 제곱근 반올림이 들어가지 않는 식을 쓴다.
    /// </summary>
    public static double CriticalInclination()
    {
        return MathUtility.ArkTan2(2.0, 1.0);
    }

    /// <summary>
    /// arccos(x) = atan2(√((1−x)(1+x)), x).
    /// 기존 MathUtility.ArkCos 는 x/√(1−x²) 를 거쳐 x → ±1 에서 정밀도를 잃으므로 쓰지 않는다
    /// (docs/verification-plan.md 6.2절).
    /// </summary>
    static double Acos(double x)
    {
        return MathUtility.ArkTan2(MathUtility.Sqrt((1.0 - x) * (1.0 + x)), x);
    }
}
