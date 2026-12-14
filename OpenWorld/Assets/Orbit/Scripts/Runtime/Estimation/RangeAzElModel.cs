/// <summary>
/// 지상국 1개의 거리·방위각·고각 관측 모델과 그 편미분 (docs/m4-answer-key.md 2.4절).
/// 위성 위치는 관성계로 받고, 단순 지구 회전 R3(θ), θ = ωₑ t 로 ECEF 에 옮긴다 (M3 와 같음).
///  (2.8)  ∂ρ/∂(e,n,u) = (e, n, u)/ρ, ∂Az/∂(e,n,u) = (n, −e, 0)/h_z², ∂El/∂(e,n,u) = (−eu, −nu, h_z²)/(ρ² h_z)
///  (2.9)  ∂/∂r_ECEF = ∂/∂(e,n,u) × [Ê; N̂; Û]
///  (2.10) ∂/∂r_관성 = ∂/∂r_ECEF × R3(θ)
/// </summary>
public sealed class RangeAzElModel
{
    /// <summary>관측 하나에 들어 있는 값의 수 (ρ, Az, El)</summary>
    public const int Size = 3;

    public readonly GroundStation Station;
    public readonly double RotationRate;

    public RangeAzElModel(GroundStation station, double rotationRate)
    {
        Station = station;
        RotationRate = rotationRate;
    }

    /// <summary>관성계 위치 → ECEF 위치. r_E = R3(θ) r_I</summary>
    public Vector3D EcefPosition(double t, Vector3D rInertial)
    {
        double theta = RotationRate * t;
        double c = MathUtility.Cos(theta);
        double s = MathUtility.Sin(theta);
        return new Vector3D(c * rInertial.x + s * rInertial.y, -s * rInertial.x + c * rInertial.y, rInertial.z);
    }

    /// <summary>관측값 (ρ [km], Az [rad, 0~2π), El [rad]) 을 y 에 쓰고, 지평 성분이 담긴 Observation 을 돌려준다</summary>
    public Observation Predict(double t, Vector3D rInertial, double[] y)
    {
        Observation o = Station.Observe(EcefPosition(t, rInertial), Vector3D.Zero);
        y[0] = o.Range;
        y[1] = o.Azimuth;
        y[2] = o.Elevation;
        return o;
    }

    /// <summary>
    /// 관측값과 함께 ∂(ρ, Az, El)/∂r_관성 (3×3) 을 hInertial 에 쓴다.
    /// hEcef 가 null 이 아니면 ∂/∂r_ECEF 도 쓴다 (M4-03 기록용).
    /// </summary>
    public Observation PredictWithPartials(double t, Vector3D rInertial, double[] y, double[,] hInertial, double[,] hEcef)
    {
        Observation o = Predict(t, rInertial, y);
        double e = o.East, n = o.North, u = o.Up;
        double hz2 = e * e + n * n;
        double hz = MathUtility.Sqrt(hz2);
        double rho2 = hz2 + u * u;
        double rho = MathUtility.Sqrt(rho2);

        // 식 (2.8): 행 = ρ, Az, El / 열 = e, n, u
        double[,] dEnu = new double[3, 3];
        dEnu[0, 0] = e / rho; dEnu[0, 1] = n / rho; dEnu[0, 2] = u / rho;
        dEnu[1, 0] = n / hz2; dEnu[1, 1] = -e / hz2; dEnu[1, 2] = 0.0;
        dEnu[2, 0] = -e * u / (rho2 * hz); dEnu[2, 1] = -n * u / (rho2 * hz); dEnu[2, 2] = hz / rho2;

        Vector3D[] axes = { Station.EastAxis, Station.NorthAxis, Station.UpAxis };
        double theta = RotationRate * t;
        double c = MathUtility.Cos(theta);
        double s = MathUtility.Sin(theta);

        for (int i = 0; i < 3; i++)
        {
            // 식 (2.9): 행 i 의 ECEF 기울기 = Σ_k dEnu[i, k] × (축 k)
            Vector3D row = axes[0] * dEnu[i, 0] + axes[1] * dEnu[i, 1] + axes[2] * dEnu[i, 2];
            if (hEcef != null)
            {
                hEcef[i, 0] = row.x; hEcef[i, 1] = row.y; hEcef[i, 2] = row.z;
            }
            // 식 (2.10): × R3(θ) = [[c, s, 0], [−s, c, 0], [0, 0, 1]]
            hInertial[i, 0] = row.x * c - row.y * s;
            hInertial[i, 1] = row.x * s + row.y * c;
            hInertial[i, 2] = row.z;
        }
        return o;
    }
}
