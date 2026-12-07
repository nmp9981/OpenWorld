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
