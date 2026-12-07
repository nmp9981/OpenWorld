// 자동 생성 파일 — 손으로 고치지 말 것.
// 생성: python docs/reference/m2_reference.py --cs <이 파일 경로>
// 근거: docs/m2-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)
public static class M2ReferenceData
{
    public sealed class AccelPoint
    {
        public string Name; public double Rx, Ry, Rz, Ax, Ay, Az;
    }

    public static readonly AccelPoint[] AccelPoints =
    {
        new AccelPoint { Name = "P-EQ", Rx = 6.77813630000000000e3, Ry = 0.0, Rz = 0.0,
            Ax = -1.24753908582538162e-5, Ay = 0.0, Az = 0.0 },
        new AccelPoint { Name = "P-POLE", Rx = 0.0, Ry = 0.0, Rz = 6.77813630000000000e3,
            Ax = 0.0, Ay = 0.0, Az = 2.49507817165076324e-5 },
        new AccelPoint { Name = "P-GEN", Rx = 3.00000000000000000e3, Ry = -4.00000000000000000e3, Rz = 5.00000000000000000e3,
            Ax = 6.70321045697583484e-6, Ay = -8.93761394263444646e-6, Az = -3.72400580943101936e-6 },
    };

    public sealed class SecularCase
    {
        public string Name; public double A, E, IncDeg, RaanDot, ArgpDot;   // rad/s
    }

    public static readonly SecularCase[] Secular =
    {
        new SecularCase { Name = "ORB-A", A = 6.77813630000000000e3, E = 0.0, IncDeg = 51.6,
            RaanDot = -1.01049777054890840e-6, ArgpDot = 7.55759396361674813e-7 },
        new SecularCase { Name = "ORB-B", A = 7.53126255555555556e3, E = 1.00000000000000000e-1, IncDeg = 51.6,
            RaanDot = -7.13039770143245283e-7, ArgpDot = 5.33288169426242336e-7 },
        new SecularCase { Name = "ORB-C", A = 2.25937876666666667e4, E = 7.00000000000000000e-1, IncDeg = 51.6,
            RaanDot = -5.74538847652231798e-8, ArgpDot = 4.29702217405304909e-8 },
    };

    public const double TropicalYearDays = 3.65242189700000000e2;
    public const double SunRate = 1.99106385344371948e-7;          // rad/s
    public const double SsoSemiMajorAxis = 7.07813630000000000e3;    // km
    public const double SsoInclination = 1.71370355123037793e0;      // rad
    public const double CriticalInclination = 1.10714871779409050e0; // rad
}
