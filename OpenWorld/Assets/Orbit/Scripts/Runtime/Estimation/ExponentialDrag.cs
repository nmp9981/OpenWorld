/// <summary>
/// 단일 지수 대기의 항력 가속도와 편미분 (docs/m6-answer-key.md 식 (2.1)~(2.4)).
///  (2.1) ρ = ρ₀ exp(−(h − h₀)/H), h = |r| − Rₑ (구면 고도)
///  (2.2) v_rel = v − ω⊕ × r = (vx + ωₑ y, vy − ωₑ x, vz)   (대기가 지구와 함께 회전)
///  (2.3) a_d = −k |v_rel| v_rel, k = ½ ρ B × 1000           (ρB [1/m] → [1/km])
///  (2.4) M = |v_rel| I + v_rel v_relᵀ / |v_rel|
///        ∂a/∂v = −k M
///        ∂a/∂r = (k/H) |v_rel| v_rel r̂ᵀ + k M W,  W = [[0, −ωₑ, 0], [ωₑ, 0, 0], [0, 0, 0]]
///        ∂a/∂B = a_d / B
///  ∂a/∂r 의 첫 항은 밀도가 높이에 따라 변하는 몫(∂ρ/∂r = −(ρ/H) r̂), 둘째 항은 v_rel 이 r 에 따라 변하는 몫(∂v_rel/∂r = −W).
/// 기존 PhysicsFormula.Rho·Perturbation.DragAccel 은 높이 구간별 표와 다른 단위를 쓰므로 쓰지 않는다 (계획서 6.3절).
/// 작업 배열이 없으므로 여러 스레드에서 같이 써도 된다.
/// </summary>
public sealed class ExponentialDrag
{
    /// <summary>기준 고도의 밀도 ρ₀ [kg/m³]</summary>
    public readonly double ReferenceDensity;
    /// <summary>기준 고도 h₀ [km]</summary>
    public readonly double ReferenceAltitude;
    /// <summary>척도 높이 H [km]</summary>
    public readonly double ScaleHeight;
    /// <summary>고도의 기준 반지름 Rₑ [km]</summary>
    public readonly double BodyRadius;
    /// <summary>대기 회전 각속도 ωₑ [rad/s] (z 축)</summary>
    public readonly double RotationRate;

    public ExponentialDrag(double referenceDensity, double referenceAltitude, double scaleHeight, double bodyRadius, double rotationRate)
    {
        ReferenceDensity = referenceDensity;
        ReferenceAltitude = referenceAltitude;
        ScaleHeight = scaleHeight;
        BodyRadius = bodyRadius;
        RotationRate = rotationRate;
    }

    /// <summary>식 (2.1) 반지름 |r| [km] 에서의 밀도 [kg/m³]</summary>
    public double Density(double radius)
    {
        return ReferenceDensity * MathUtility.Exp(-(radius - BodyRadius - ReferenceAltitude) / ScaleHeight);
    }

    /// <summary>
    /// state[0..2] = r [km], state[3..5] = v [km/s], 탄도계수 b [m²/kg] 에서 항력 가속도를 accel (3) 에 쓴다 [km/s²].
    /// dAdR, dAdV (3×3) 와 dAdB (3) 가 null 이 아니면 편미분도 쓴다.
    /// </summary>
    public void Evaluate(double[] state, double b, double[] accel, double[,] dAdR, double[,] dAdV, double[] dAdB)
    {
        double x = state[0], y = state[1], z = state[2];
        double radius = MathUtility.Sqrt(x * x + y * y + z * z);
        double rho = Density(radius);

        // 식 (2.2)
        double w = RotationRate;
        double ux = state[3] + w * y;
        double uy = state[4] - w * x;
        double uz = state[5];
        double speed = MathUtility.Sqrt(ux * ux + uy * uy + uz * uz);

        // 식 (2.3)
        double k = 500.0 * rho * b;
        accel[0] = -k * speed * ux;
        accel[1] = -k * speed * uy;
        accel[2] = -k * speed * uz;

        if (dAdB != null)
        {
            for (int i = 0; i < 3; i++) dAdB[i] = accel[i] / b;
        }
        if (dAdR == null && dAdV == null) return;

        // 식 (2.4) M = |u| I + u uᵀ / |u|
        double[] u = { ux, uy, uz };
        double[] rHat = { x / radius, y / radius, z / radius };
        double[,] m = new double[3, 3];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                m[i, j] = u[i] * u[j] / speed;
            }
            m[i, i] += speed;
        }

        for (int i = 0; i < 3; i++)
        {
            // M W 의 i 행: W 의 0 열 = (0, ωₑ, 0), 1 열 = (−ωₑ, 0, 0), 2 열 = 0
            double mw0 = m[i, 1] * w;
            double mw1 = -m[i, 0] * w;
            double densityTerm = k / ScaleHeight * speed * u[i];
            if (dAdR != null)
            {
                dAdR[i, 0] = densityTerm * rHat[0] + k * mw0;
                dAdR[i, 1] = densityTerm * rHat[1] + k * mw1;
                dAdR[i, 2] = densityTerm * rHat[2];
            }
            if (dAdV != null)
            {
                for (int j = 0; j < 3; j++) dAdV[i, j] = -k * m[i, j];
            }
        }
    }
}
