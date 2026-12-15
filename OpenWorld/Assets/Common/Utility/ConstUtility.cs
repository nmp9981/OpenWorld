using System.Runtime.CompilerServices;

/// <summary>
/// 상수 모음
/// </summary>
public static class ConstUtility
{
    //천문 거리
    public const double AU = 150000000000;
    //중력 상수
    public const double G = 6.67387;
    //중력 가속도
    public const double gravity = 9.81;
    //지구 반지름
    public const double EarthRadius = 6378.1363;
    //지구 자전 각속도
    public const double EarthW_E = 7.2921159e-5;
    //지구 J2
    public const double EarthJ2 = 0.0010826267;

    //타 전체
    public const double muMoon = 4902.800066;   // 달 중력상수 (km^3/s^2)
    public const double muSun = 1.32712440018e11;   // 태양 중력상수 (km^3/s^2)

    //원주율
    public const double PI = 3.14159265358979323846;
    public const double TWO_OVER_PI = 0.63661977236758134308;
    // π/2 를 33비트씩 나눈 세 조각과 각 조각 뒤의 나머지(T). fdlibm e_rem_pio2.c 값.
    // PIO2_1 + PIO2_1T ≈ π/2 (약 86비트), PIO2_1 + PIO2_2 + PIO2_2T (약 119비트), ... 3조각 + PIO2_3T (약 152비트)
    public const double PIO2_1 = 1.57079632673412561417e+00;
    public const double PIO2_1T = 6.07710050650619224932e-11;
    public const double PIO2_2 = 6.07710050630396597660e-11;
    public const double PIO2_2T = 2.02226624879595063154e-21;
    public const double PIO2_3 = 2.02226624871116645580e-21;
    public const double PIO2_3T = 8.47842766036889956997e-32;
    public const double PI_2 = 1.57079632679489661923;   // π/2
    public const double PI_3 = 1.04719755119659774615;   // π/3
    public const double PI_4 = 0.78539816339744830962;   // π/4
    public const double PI_6 = 0.52359877559829887308;   // π/6
    public const double TWO_PI = 6.28318530717958647693;   // 2π

    //삼각함수 변환
    public const double Rad2Deg = 57.29578f;
    public const double Deg2Rad = 0.0174533f;

    //거듭제곱 상수
    public const double Epcilon12 = 1e-12;
    public const double Epcilon16 = 1e-16;
    public const double DBL_EPSILON = 2.220446049250313e-16;
    public const double PowM11 = 1e-11;
    public const double e = 2.71828183;

    //로그 상수
    public const double ln2 = 0.69314718055994530942;
    public const double root2 = 1.4142135623730951;
    public const double INV_LN2 = 1.44269504088896340736;   // 1/ln2

    // ln2 = LN2_HI + LN2_LO (Cody-Waite)
    public const double LN2_HI = 6.93147180369123816490e-01;
    public const double LN2_LO = 1.90821492927058770002e-10;

    //탄전트 상수
    public const double TanPi12 = 0.2679491924311227;
    //루트 상수
    public const double InvSqrt3 = 0.57735026918962576451;

    // 홀수 팩토리얼 역수 (sin)
    public const double INV_FACT3 = 1.0 / 6.0;
    public const double INV_FACT5 = 1.0 / 120.0;
    public const double INV_FACT7 = 1.0 / 5040.0;
    public const double INV_FACT9 = 1.0 / 362880.0;
    public const double INV_FACT11 = 1.0 / 39916800.0;
    public const double INV_FACT13 = 1.0 / 6227020800.0;
    public const double INV_FACT15 = 1.0 / 1307674368000.0;

    // 짝수 팩토리얼 역수 (cos)
    public const double INV_FACT2 = 1.0 / 2.0;
    public const double INV_FACT4 = 1.0 / 24.0;
    public const double INV_FACT6 = 1.0 / 720.0;
    public const double INV_FACT8 = 1.0 / 40320.0;
    public const double INV_FACT10 = 1.0 / 3628800.0;
    public const double INV_FACT12 = 1.0 / 479001600.0;
    public const double INV_FACT14 = 1.0 / 87178291200.0;
    public const double INV_FACT16 = 1.0 / 20922789888000.0;

    //시간 변환 관련
    public const double TT_TAI = 32.184;   // TT - TAI (초)
    public const double ERA_UT1 = 0.7790572732640;
    public const double ERA_UT1_RATE = 1.00273781191135448;
    // ERA_UT1_RATE − 1 을 따로 적은 값. ERA_UT1_RATE 를 double 로 저장한 뒤 1 을 빼면 1.0e-16 어긋난다(M0 F-03).
    public const double ERA_UT1_RATE_FRAC = 0.00273781191135448;

    //좌표계 변환 관련
    public const double AngleSecondToRad = 4.848136811095359935899141e-6;   // 1초각 → 라디안
    public const double ERFA_DMAS2R = 4.848136811095359935899141e-9;   // 1초각 → 라디안
    public const double OMEGA_EARTH = 7.292115146706979e-5;   // 지구 자전각속도 (rad/s)
}
