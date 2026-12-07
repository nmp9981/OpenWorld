/// <summary>
/// 궤도 시뮬레이터가 쓰는 지구 상수. 이 프로젝트의 모든 계산은 여기 값만 쓴다.
/// 근거: docs/verification-plan.md 2장, 질문 Q-01 결정(2026-12-07).
///  - 중력 상수 세트: EGM2008 계열 (기존 J2 시험과 같은 값)
///  - 지상국 타원체: WGS84 (중력 상수 세트와 따로 둠)
/// ConstUtility 의 EarthRadius·EarthJ2·EarthW_E 와 CentralBody.Earth 는 값이 서로 달라 쓰지 않는다.
/// </summary>
public static class EarthConstants
{
    /// <summary>지구 중력 상수 μ [km³/s²]</summary>
    public const double Mu = 398600.4418;

    /// <summary>J2 와 짝을 이루는 기준 반지름 Rₑ [km]</summary>
    public const double Radius = 6378.1363;

    /// <summary>J2 (무차원)</summary>
    public const double J2 = 1.08262668e-3;

    /// <summary>지구 자전 각속도 ωₑ [rad/s]. 기존 ConstUtility.OMEGA_EARTH 와 같은 값 (12-08 확정)</summary>
    public const double RotationRate = 7.292115146706979e-5;

    /// <summary>WGS84 장반경 a [km]</summary>
    public const double Wgs84SemiMajorAxis = 6378.137;

    /// <summary>WGS84 편평률 f</summary>
    public const double Wgs84Flattening = 1.0 / 298.257223563;

    /// <summary>2체 전파용 중심 천체 (J2·자전은 0 으로 둠)</summary>
    public static readonly CentralBody TwoBodyEarth = new CentralBody(Mu, Radius);
}
