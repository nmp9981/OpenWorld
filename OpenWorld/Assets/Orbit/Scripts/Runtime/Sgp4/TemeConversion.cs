/// <summary>
/// GMST(IAU 1982)와 TEME → 지구 고정 좌표(PEF) 변환.
/// 근거: docs/m7-answer-key.md 2.5절. GMST 식은 Vallado 외(2006) C++ gstime_SGP4, ERFA eraGmst82 와 같다.
/// 극운동과 UT1 − UTC 는 넣지 않는다(PEF ≈ ITRS, 지표 10 m 수준 차이, 정답지 2.5절).
/// </summary>
public static class TemeConversion
{
    const double TwoPi = 2.0 * ConstUtility.PI;

    /// <summary>
    /// 그리니치 평균 항성시 [rad], 0 ≤ θ &lt; 2π. JD_UT1 = jd1 + jd2 (두 부분으로 받아 자릿수를 지킨다).
    /// 식: θ = [67310.54841 + (876600·3600 + 8640184.812866) T + 0.093104 T² − 6.2e-6 T³] · 2π/86400,  T = (JD_UT1 − 2451545)/36525
    /// 계산 순서는 ERFA eraGmst82 를 따른다. 876600·3600·T = 86400·(JD − 2451545) 는 하루 단위 정수 + 86400·frac(JD) 이므로,
    /// 정수 일수는 버리고 frac(jd1) + frac(jd2) 만 초로 바꿔 더한다(값은 같고 큰 수의 반올림을 피한다).
    /// 그래서 상수항이 67310.54841 대신 24110.54841 − 43200 이 된다(차이는 86400 초, 하루 한 바퀴).
    /// </summary>
    public static double Gmst82(double jd1, double jd2)
    {
        const double A = 24110.54841 - 86400.0 / 2.0;
        const double B = 8640184.812866;
        const double C = 0.093104;
        const double D = -6.2e-6;
        const double SecondsToRad = TwoPi / 86400.0;

        // 작은 쪽을 d1 에 둔다 (ERFA 와 같은 순서)
        double d1, d2;
        if (jd1 < jd2) { d1 = jd1; d2 = jd2; } else { d1 = jd2; d2 = jd1; }
        // 큰 쪽에서 J2000 을 먼저 빼야 작은 쪽의 소수 자릿수를 잃지 않는다
        // (d1 − 2451545 을 먼저 하면 결과가 2.45e6 크기가 되어 4.7e-10 일 단위로 반올림된다)
        double t = (d1 + (d2 - 2451545.0)) / 36525.0;
        double f = 86400.0 * (Fmod(d1, 1.0) + Fmod(d2, 1.0));   // 그날의 경과 초
        double gmst = Fmod(SecondsToRad * ((A + (B + (C + D * t) * t) * t) + f), TwoPi);
        if (gmst < 0.0) gmst += TwoPi;
        return gmst;
    }

    /// <summary>JD 를 한 수로 줄 때. 입력 자체의 반올림(현재 JD 에서 약 4.7e-10 일 = 3e-9 rad)이 그대로 남는다</summary>
    public static double Gmst82(double julianDayUt1)
    {
        return Gmst82(julianDayUt1, 0.0);
    }

    /// <summary>r_PEF = R₃(θ) r_TEME. R₃ 는 z 축 회전 [[cos, sin, 0], [−sin, cos, 0], [0, 0, 1]]</summary>
    public static Vector3D TemeToPefPosition(Vector3D rTeme, double gmst)
    {
        double c = MathUtility.Cos(gmst);
        double s = MathUtility.Sin(gmst);
        return new Vector3D(c * rTeme.x + s * rTeme.y, -s * rTeme.x + c * rTeme.y, rTeme.z);
    }

    /// <summary>r_TEME = R₃(−θ) r_PEF (TemeToPefPosition 의 역)</summary>
    public static Vector3D PefToTemePosition(Vector3D rPef, double gmst)
    {
        double c = MathUtility.Cos(gmst);
        double s = MathUtility.Sin(gmst);
        return new Vector3D(c * rPef.x - s * rPef.y, s * rPef.x + c * rPef.y, rPef.z);
    }

    /// <summary>v_PEF = R₃(θ) v_TEME − ω⊕ × r_PEF, ω⊕ = (0, 0, EarthConstants.RotationRate)</summary>
    public static Vector3D TemeToPefVelocity(Vector3D rTeme, Vector3D vTeme, double gmst)
    {
        Vector3D rPef = TemeToPefPosition(rTeme, gmst);
        Vector3D vRot = TemeToPefPosition(vTeme, gmst);
        double w = EarthConstants.RotationRate;
        // ω × r = (−w·y, w·x, 0)
        return new Vector3D(vRot.x + w * rPef.y, vRot.y - w * rPef.x, vRot.z);
    }

    static double Fmod(double x, double y)
    {
        double q = x / y;
        double truncated = q >= 0.0 ? MathUtility.Floor(q) : -MathUtility.Floor(-q);
        return x - truncated * y;
    }
}
