/// <summary>지상국에서 본 관측량</summary>
public struct Observation
{
    /// <summary>지평 성분 (동, 북, 천정) [km]</summary>
    public double East, North, Up;
    /// <summary>거리 ρ [km]</summary>
    public double Range;
    /// <summary>방위각 [rad], 북쪽에서 동쪽으로 잰 각, [0, 2π)</summary>
    public double Azimuth;
    /// <summary>고각 [rad], [−π/2, π/2]</summary>
    public double Elevation;
    /// <summary>거리변화율 ρ̇ [km/s]. 멀어지면 +, 다가오면 −</summary>
    public double RangeRate;
}

/// <summary>
/// 지상국 (docs/m3-answer-key.md 2.2절). 위치와 지평 기저는 만들 때 한 번 계산한다.
///  Ê = (−sin λ, cos λ, 0), N̂ = (−sin φ cos λ, −sin φ sin λ, cos φ), Û = (cos φ cos λ, cos φ sin λ, sin φ)
///  d = r_sat − r_st (ECEF), (e, n, u) = (d·Ê, d·N̂, d·Û)
///  Az = atan2(e, n) → [0, 2π), El = atan2(u, √(e² + n²)), ρ̇ = d·v_sat / ρ
/// 위성 상태는 지구 고정 좌표계(ECEF 또는 ITRS)로 넣는다. 지상국은 그 좌표계에서 정지해 있다.
/// </summary>
public sealed class GroundStation
{
    public readonly Geodetic Location;
    /// <summary>지상국 위치 (ECEF) [km]</summary>
    public readonly Vector3D Position;
    /// <summary>지평 기저: 동, 북, 천정 (ECEF 성분, 단위벡터)</summary>
    public readonly Vector3D EastAxis, NorthAxis, UpAxis;

    /// <summary>WGS84 타원체 위의 지상국</summary>
    public GroundStation(Geodetic location)
        : this(location, EarthConstants.Wgs84SemiMajorAxis, EarthConstants.Wgs84Flattening)
    {
    }

    public GroundStation(Geodetic location, double a, double f)
    {
        Location = location;
        Position = GeodeticConverter.ToEcef(a, f, location);

        double sinLat = MathUtility.Sin(location.Latitude);
        double cosLat = MathUtility.Cos(location.Latitude);
        double sinLon = MathUtility.Sin(location.Longitude);
        double cosLon = MathUtility.Cos(location.Longitude);
        EastAxis = new Vector3D(-sinLon, cosLon, 0.0);
        NorthAxis = new Vector3D(-sinLat * cosLon, -sinLat * sinLon, cosLat);
        UpAxis = new Vector3D(cosLat * cosLon, cosLat * sinLon, sinLat);
    }

    /// <param name="satPosition">위성 위치 (ECEF) [km]</param>
    /// <param name="satVelocity">위성 속도 (ECEF, 지구에 대한 상대 속도) [km/s]</param>
    public Observation Observe(Vector3D satPosition, Vector3D satVelocity)
    {
        Vector3D d = satPosition - Position;
        Observation o = new Observation();
        o.East = Vector3D.Dot(d, EastAxis);
        o.North = Vector3D.Dot(d, NorthAxis);
        o.Up = Vector3D.Dot(d, UpAxis);

        double horizontal = MathUtility.Sqrt(o.East * o.East + o.North * o.North);
        o.Range = MathUtility.Sqrt(Vector3D.Dot(d, d));
        o.Elevation = MathUtility.ArkTan2(o.Up, horizontal);    // arcsin(u/ρ) 는 90° 근처에서 정밀도를 잃어 쓰지 않음
        o.Azimuth = MathUtility.ArkTan2(o.East, o.North);
        if (o.Azimuth < 0.0) o.Azimuth += ConstUtility.TWO_PI;  // (−π, 0) → (π, 2π)
        o.RangeRate = Vector3D.Dot(d, satVelocity) / o.Range;
        return o;
    }

    /// <summary>
    /// 관측량 (ρ, Az, El) → 위성 위치 (ECEF) [km]. Observe 의 역변환 (M3-10).
    ///  e = ρ cos El sin Az, n = ρ cos El cos Az, u = ρ sin El, r = r_st + e Ê + n N̂ + u Û
    /// </summary>
    public Vector3D PositionFrom(double range, double azimuth, double elevation)
    {
        double cosEl = MathUtility.Cos(elevation);
        double e = range * cosEl * MathUtility.Sin(azimuth);
        double n = range * cosEl * MathUtility.Cos(azimuth);
        double u = range * MathUtility.Sin(elevation);
        return Position + EastAxis * e + NorthAxis * n + UpAxis * u;
    }
}
