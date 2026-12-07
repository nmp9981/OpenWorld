/// <summary>
/// 전파기에 넣는 힘 모델. 시각 t 와 위치 r 로 가속도를 돌려준다.
/// 속도 의존 힘(항력)은 이 프로젝트 범위 밖이라 인자에 속도를 두지 않는다.
/// </summary>
public interface IForceModel
{
    /// <param name="t">시각 [s] (적분 독립변수)</param>
    /// <param name="r">위치 [km]</param>
    /// <returns>가속도 [km/s²]</returns>
    Vector3D Acceleration(double t, Vector3D r);
}

/// <summary>2체(점질량) 중력. a = −μ r / |r|³</summary>
public sealed class TwoBodyForce : IForceModel
{
    readonly double mu;

    public TwoBodyForce(double mu)
    {
        this.mu = mu;
    }

    public Vector3D Acceleration(double t, Vector3D r)
    {
        return Gravity.TwoBody(r, mu);
    }
}

/// <summary>
/// 2체 + J2 중력. a = −μ r / |r|³ + a_J2
/// a_J2 는 기존 Perturbation.J2Accel 을 그대로 쓴다 (docs/m2-answer-key.md 2.1절).
/// 극축 k 는 GCRS z 축으로 고정한다 (세차·장동 무시, 정답지 1.1절).
/// </summary>
public sealed class J2Force : IForceModel
{
    static readonly Vector3D PolarAxis = new Vector3D(0, 0, 1);

    readonly double mu;
    readonly double radius;
    readonly double j2;

    public J2Force(double mu, double radius, double j2)
    {
        this.mu = mu;
        this.radius = radius;
        this.j2 = j2;
    }

    public Vector3D Acceleration(double t, Vector3D r)
    {
        return Gravity.TwoBody(r, mu) + Perturbation.J2Accel(r, PolarAxis, mu, radius, j2);
    }
}
