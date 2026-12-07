using System;
using System.Collections.Generic;

/// <summary>적분기 종류</summary>
public enum IntegratorKind
{
    ExplicitEuler,     // 1차
    SymplecticEuler,   // 1차, 심플렉틱
    VelocityVerlet,    // 2차, 심플렉틱
    RK4,               // 4차
    RK45               // Dormand–Prince 5(4) 적응 스텝
}

/// <summary>전파 설정</summary>
public struct PropagatorSettings
{
    public IntegratorKind Kind;
    /// <summary>고정 스텝 크기 [s]. RK45 에서는 첫 시도 스텝. 항상 양수로 준다(방향은 종료 시각으로 정함).</summary>
    public double Step;
    /// <summary>RK45 상대 허용오차</summary>
    public double RelTol;
    /// <summary>RK45 절대 허용오차 [km, km/s]</summary>
    public double AbsTol;
    /// <summary>출력 간격 [s]. 양수. 출력 시각에는 스텝을 잘라 정확히 멈춘다.</summary>
    public double OutputInterval;
}

/// <summary>출력 시각 하나의 상태</summary>
public struct PropagationSample
{
    public double Time;
    public StateVector State;

    public PropagationSample(double time, StateVector state)
    {
        Time = time;
        State = state;
    }
}

/// <summary>전파 결과 요약</summary>
public struct PropagationResult
{
    public double FinalTime;
    public StateVector FinalState;
    public int AcceptedSteps;
    public int RejectedSteps;      // RK45 만 0 이 아님
    public long ForceEvaluations;  // 힘 모델 호출 수
}

/// <summary>
/// 궤도 전파기. 기존 IntegratorUtility 의 한 스텝 함수들을 구동한다.
///  - 출력 시각과 종료 시각에서 마지막 스텝을 잘라 정확히 도달한다 (M1-11).
///  - 종료 시각이 시작 시각보다 앞이면 거꾸로 전파한다 (M1-10).
/// </summary>
public sealed class OrbitPropagator
{
    // 스텝을 자를지 판단할 때 쓰는 여유. 남은 시간이 스텝보다 이 비율만큼만 길면
    // 남은 시간을 한 스텝으로 처리해, 덧셈 반올림 때문에 1e-12 s 같은 쪼가리 스텝이 생기지 않게 한다.
    const double StepSnapRatio = 1e-9;

    readonly IForceModel force;
    readonly IntegratorUtility.AccelFuncT accelWithTime;
    readonly IntegratorUtility.AccelFunc accelAtStepStart;

    long forceEvaluations;
    double stepStartTime;

    public OrbitPropagator(IForceModel force)
    {
        this.force = force;
        // 메서드 그룹을 델리게이트로 넘긴다 (람다 없이 호출 수를 세기 위해 래퍼 메서드를 씀)
        accelWithTime = CountedAcceleration;
        accelAtStepStart = CountedAccelerationAtStepStart;
    }

    Vector3D CountedAcceleration(double t, Vector3D r)
    {
        forceEvaluations++;
        return force.Acceleration(t, r);
    }

    /// <summary>
    /// 시각 인자가 없는 기존 Euler 계열 함수용. 스텝 시작 시각에서 힘을 계산한다.
    /// Euler·Symplectic Euler 는 원래 스텝 시작 시각의 가속도만 쓰므로 이 처리가 식과 같다.
    /// </summary>
    Vector3D CountedAccelerationAtStepStart(Vector3D r)
    {
        forceEvaluations++;
        return force.Acceleration(stepStartTime, r);
    }

    /// <summary>
    /// s0(시각 t0)를 tEnd 까지 전파한다.
    /// samples 가 null 이 아니면 t0, t0 ± k·OutputInterval, tEnd 의 상태를 차례로 담는다.
    /// </summary>
    public PropagationResult Propagate(StateVector s0, double t0, double tEnd,
                                       PropagatorSettings settings, List<PropagationSample> samples)
    {
        if (settings.Step <= 0.0) throw new ArgumentOutOfRangeException(nameof(settings.Step), "Step 은 양수여야 함");
        if (settings.OutputInterval <= 0.0) throw new ArgumentOutOfRangeException(nameof(settings.OutputInterval), "OutputInterval 은 양수여야 함");

        forceEvaluations = 0;
        double direction = tEnd >= t0 ? 1.0 : -1.0;

        Vector3D r = s0.Position;
        Vector3D v = s0.Velocity;
        double t = t0;

        int accepted = 0;
        int rejected = 0;
        double rk45Step = direction * settings.Step;   // RK45 가 다음에 시도할 스텝 (부호 포함)

        if (samples != null) samples.Add(new PropagationSample(t, new StateVector(r, v)));

        int outputIndex = 1;
        double target = NextOutputTime(t0, tEnd, direction, settings.OutputInterval, outputIndex);

        while (t != tEnd)
        {
            double remaining = target - t;
            bool reachedTarget;

            if (settings.Kind == IntegratorKind.RK45)
            {
                double proposed = rk45Step;
                double h = proposed;
                bool clipped = false;
                if (MathUtility.Abs(remaining) <= MathUtility.Abs(h) * (1.0 + StepSnapRatio))
                {
                    h = remaining;
                    clipped = true;
                }

                stepStartTime = t;
                IntegratorUtility.RK45(ref r, ref v, ref h, t, accelWithTime,
                                       settings.RelTol, settings.AbsTol, out bool ok, out double hUsed);
                if (!ok)
                {
                    rejected++;
                    rk45Step = h;      // 줄어든 스텝으로 다시 시도
                    continue;
                }

                accepted++;
                reachedTarget = clipped;
                t = clipped ? target : t + hUsed;

                // 잘린 스텝이 채택되면 제어기가 짧은 스텝 기준으로 다음 스텝을 정하므로,
                // 자르기 전 제안과 새 제안 중 큰 쪽을 다음 시도 스텝으로 쓴다.
                rk45Step = clipped && MathUtility.Abs(proposed) > MathUtility.Abs(h) ? proposed : h;
            }
            else
            {
                double h = direction * settings.Step;
                reachedTarget = false;
                if (MathUtility.Abs(remaining) <= MathUtility.Abs(h) * (1.0 + StepSnapRatio))
                {
                    h = remaining;
                    reachedTarget = true;
                }

                FixedStep(settings.Kind, ref r, ref v, t, h);
                accepted++;
                t = reachedTarget ? target : t + h;
            }

            if (reachedTarget)
            {
                if (samples != null) samples.Add(new PropagationSample(t, new StateVector(r, v)));
                outputIndex++;
                target = NextOutputTime(t0, tEnd, direction, settings.OutputInterval, outputIndex);
            }
        }

        PropagationResult result = new PropagationResult();
        result.FinalTime = t;
        result.FinalState = new StateVector(r, v);
        result.AcceptedSteps = accepted;
        result.RejectedSteps = rejected;
        result.ForceEvaluations = forceEvaluations;
        return result;
    }

    /// <summary>k 번째 출력 시각. 덧셈 누적 대신 t0 + k·간격 으로 매번 새로 계산해 반올림이 쌓이지 않게 한다.</summary>
    static double NextOutputTime(double t0, double tEnd, double direction, double interval, int k)
    {
        double candidate = t0 + direction * interval * k;
        if (direction * (candidate - tEnd) >= 0.0) return tEnd;
        return candidate;
    }

    void FixedStep(IntegratorKind kind, ref Vector3D r, ref Vector3D v, double t, double h)
    {
        stepStartTime = t;
        switch (kind)
        {
            case IntegratorKind.ExplicitEuler:
                IntegratorUtility.ExplicitEuler(ref r, ref v, h, accelAtStepStart);
                break;
            case IntegratorKind.SymplecticEuler:
                IntegratorUtility.SymplecticEuler(ref r, ref v, h, accelAtStepStart);
                break;
            case IntegratorKind.VelocityVerlet:
                IntegratorUtility.VelocityVerlet(ref r, ref v, h, t, accelWithTime);
                break;
            case IntegratorKind.RK4:
                IntegratorUtility.RK4(ref r, ref v, t, h, accelWithTime);
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(kind), "고정 스텝 적분기가 아님");
        }
    }
}
