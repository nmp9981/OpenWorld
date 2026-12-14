/// <summary>
/// 2체 + J2 가속도와 그 기울기 G = ∂a/∂r (docs/m4-answer-key.md 2.1절, 2.2절).
/// J2 계수는 반드시 인자로 받는다. 기본값을 두면 2체 계산에 J2 가 섞이는 실수가 생긴다 (정답지 6장).
/// </summary>
public static class GravityGradient
{
    /// <summary>
    /// 가속도 a = a_2체 + a_J2 [km/s²]. J2Force 와 같은 식 (기존 Gravity.TwoBody, Perturbation.J2Accel).
    /// j2 = 0 이면 2체만 남는다.
    /// </summary>
    public static Vector3D Acceleration(Vector3D r, double mu, double re, double j2)
    {
        Vector3D a = Gravity.TwoBody(r, mu);
        if (j2 != 0.0) a = a + Perturbation.J2Accel(r, new Vector3D(0.0, 0.0, 1.0), mu, re, j2);
        return a;
    }

    /// <summary>
    /// 기울기 G (3×3, 행 = 가속도 성분, 열 = 위치 성분) [1/s²] 를 g 에 쓴다.
    ///  2체 (2.4): G = (μ/r³)(3 r̂r̂ᵀ − I)
    ///  J2  (2.5): s = z²/r², k′ = k/r⁵, k = −(3/2) J2 μ Rₑ²
    ///    i, j ∈ {x, y}: k′[(1 − 5s)δᵢⱼ + (35s − 5) rᵢrⱼ/r²]
    ///    i ∈ {x, y}, j = z (와 대칭): k′(35s − 15) rᵢ z / r²
    ///    i = j = z: k′(3 − 30s + 35s²)
    /// </summary>
    public static void Gradient(Vector3D r, double mu, double re, double j2, double[,] g)
    {
        double r2 = r.x * r.x + r.y * r.y + r.z * r.z;
        double rn = MathUtility.Sqrt(r2);
        double m3 = mu / (r2 * rn);                               // μ/r³
        double s = r.z * r.z / r2;
        double kp = -1.5 * j2 * mu * re * re / (r2 * r2 * rn);    // k/r⁵

        // 적분 한 스텝마다 4번 불리므로 배열을 새로 만들지 않고 Component 로 성분을 꺼낸다
        for (int i = 0; i < 3; i++)
        {
            double pi = Component(r, i);
            for (int j = 0; j < 3; j++)
            {
                double pj = Component(r, j);
                double delta = i == j ? 1.0 : 0.0;
                double twoBody = m3 * (3.0 * pi * pj / r2 - delta);

                double zonal;
                if (i < 2 && j < 2)
                    zonal = kp * ((1.0 - 5.0 * s) * delta + (35.0 * s - 5.0) * pi * pj / r2);
                else if (i == 2 && j == 2)
                    zonal = kp * (3.0 - 30.0 * s + 35.0 * s * s);
                else
                    zonal = kp * (35.0 * s - 15.0) * pi * pj / r2;   // 한쪽이 z 인 성분

                g[i, j] = twoBody + zonal;
            }
        }
    }

    static double Component(Vector3D r, int index)
    {
        if (index == 0) return r.x;
        if (index == 1) return r.y;
        return r.z;
    }
}
