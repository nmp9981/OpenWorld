/// <summary>
/// 관성계 → ECEF 단순 지구 회전 (docs/m3-answer-key.md 1.3절, 2.3절).
/// t = 0 에서 두 좌표계의 축이 일치하고, 지구는 z 축 둘레로 θ = ωₑ t 만큼 돈다.
/// 세차·장동·극운동·UT1 보정은 넣지 않는다. 관측 기하 시험용이며,
/// 실제 GCRS ↔ ITRS 변환은 CoordinateSystemUtility 를 쓴다.
///  - 위치: r_E = R3(θ) r_I, R3 는 좌표축 회전 (x' = x cos θ + y sin θ, y' = −x sin θ + y cos θ, z' = z)
///  - 속도: v_E = R3(θ) v_I − ω × r_E, ω = (0, 0, ωₑ)
/// </summary>
public static class SimpleEarthRotation
{
    public static StateVector InertialToEcef(double t, StateVector inertial, double rotationRate)
    {
        double theta = rotationRate * t;
        double c = MathUtility.Cos(theta);
        double s = MathUtility.Sin(theta);

        Vector3D r = RotateAxes(inertial.Position, c, s);
        Vector3D rotatedVelocity = RotateAxes(inertial.Velocity, c, s);
        Vector3D omegaCrossR = new Vector3D(-rotationRate * r.y, rotationRate * r.x, 0.0);
        return new StateVector(r, rotatedVelocity - omegaCrossR);
    }

    public static StateVector InertialToEcef(double t, StateVector inertial)
    {
        return InertialToEcef(t, inertial, EarthConstants.RotationRate);
    }

    static Vector3D RotateAxes(Vector3D v, double c, double s)
    {
        return new Vector3D(v.x * c + v.y * s, -v.x * s + v.y * c, v.z);
    }
}
