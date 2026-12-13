using System;

/// <summary>측지 좌표. 위도·경도 [rad], 타원체 위 고도 [km]</summary>
public struct Geodetic
{
    public double Latitude;
    public double Longitude;
    public double Height;

    public Geodetic(double latitude, double longitude, double height)
    {
        Latitude = latitude;
        Longitude = longitude;
        Height = height;
    }
}

/// <summary>
/// 측지 좌표 ↔ ECEF 변환 (docs/m3-answer-key.md 2.1절).
///  e² = f(2 − f), N = a / √(1 − e² sin²φ), b = a(1 − f)
///  - 측지 → ECEF: x = (N + h) cos φ cos λ, y = (N + h) cos φ sin λ, z = (N(1 − e²) + h) sin φ
///  - ECEF → 측지: 경도는 atan2(y, x), 위도는 반복법 (Q-35)
/// 단위: 거리 km, 각 rad. 타원체는 인자로 받고, WGS84 편의 함수를 따로 둔다.
/// </summary>
public static class GeodeticConverter
{
    /// <summary>위도 반복의 멈춤 기준 [rad] (정답지 2.1절)</summary>
    const double LatitudeTolerance = 1e-15;
    const int MaxIterations = 20;
    /// <summary>45° = π/4. 이보다 위도가 크면 고도를 z 식으로 구한다 (p/cos φ 가 0/0 에 가까워지므로)</summary>
    const double HighLatitude = ConstUtility.PI_4;

    public static Vector3D ToEcef(double a, double f, Geodetic g)
    {
        double e2 = f * (2.0 - f);
        double sinLat = MathUtility.Sin(g.Latitude);
        double cosLat = MathUtility.Cos(g.Latitude);
        double n = a / MathUtility.Sqrt(1.0 - e2 * sinLat * sinLat);

        double x = (n + g.Height) * cosLat * MathUtility.Cos(g.Longitude);
        double y = (n + g.Height) * cosLat * MathUtility.Sin(g.Longitude);
        double z = (n * (1.0 - e2) + g.Height) * sinLat;
        return new Vector3D(x, y, z);
    }

    public static Geodetic ToGeodetic(double a, double f, Vector3D r)
    {
        double e2 = f * (2.0 - f);
        double p = MathUtility.Sqrt(r.x * r.x + r.y * r.y);

        // 극 위 (p = 0): 경도가 정의되지 않으므로 0 으로 둔다
        if (p == 0.0)
        {
            double b = a * (1.0 - f);
            double pole = r.z >= 0.0 ? ConstUtility.PI_2 : -ConstUtility.PI_2;
            return new Geodetic(pole, 0.0, MathUtility.Abs(r.z) - b);
        }

        double lon = MathUtility.ArkTan2(r.y, r.x);
        double lat = MathUtility.ArkTan2(r.z, p * (1.0 - e2));     // 초기값: 고도 0 가정
        bool converged = false;

        for (int iter = 0; iter < MaxIterations; iter++)
        {
            double h = HeightAt(a, e2, lat, p, r.z);
            double n = PrimeVerticalRadius(a, e2, lat);
            double next = MathUtility.ArkTan2(r.z, p * (1.0 - e2 * n / (n + h)));
            double change = MathUtility.Abs(next - lat);
            lat = next;
            if (change < LatitudeTolerance)
            {
                converged = true;
                break;
            }
        }
        if (!converged)
            throw new InvalidOperationException("측지 위도 반복이 " + MaxIterations + "회 안에 수렴하지 않음");

        // 마지막 위도로 고도를 다시 계산해 위도·고도가 같은 φ 에서 나오게 한다
        return new Geodetic(lat, lon, HeightAt(a, e2, lat, p, r.z));
    }

    /// <summary>묘유선 곡률반경 N [km]</summary>
    public static double PrimeVerticalRadius(double a, double e2, double lat)
    {
        double s = MathUtility.Sin(lat);
        return a / MathUtility.Sqrt(1.0 - e2 * s * s);
    }

    /// <summary>위도 φ 에서의 고도. |φ| > 45° 이면 z 식, 아니면 p 식을 쓴다.</summary>
    static double HeightAt(double a, double e2, double lat, double p, double z)
    {
        double n = PrimeVerticalRadius(a, e2, lat);
        if (MathUtility.Abs(lat) > HighLatitude)
            return z / MathUtility.Sin(lat) - n * (1.0 - e2);
        return p / MathUtility.Cos(lat) - n;
    }

    public static Vector3D Wgs84ToEcef(Geodetic g)
    {
        return ToEcef(EarthConstants.Wgs84SemiMajorAxis, EarthConstants.Wgs84Flattening, g);
    }

    public static Geodetic EcefToWgs84(Vector3D r)
    {
        return ToGeodetic(EarthConstants.Wgs84SemiMajorAxis, EarthConstants.Wgs84Flattening, r);
    }
}
