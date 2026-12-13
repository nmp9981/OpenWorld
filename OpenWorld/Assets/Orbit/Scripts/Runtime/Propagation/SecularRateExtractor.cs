using System;
using System.Collections.Generic;

/// <summary>영년율 추출 결과</summary>
public struct SecularRateResult
{
    /// <summary>수치 Ω̇ [rad/s]</summary>
    public double RaanRate;
    /// <summary>수치 ω̇ [rad/s]. 원궤도에서는 의미 없음</summary>
    public double ArgpRate;
    /// <summary>전 구간 시간평균 접촉요소 a [km], e, i [rad]</summary>
    public double MeanA, MeanE, MeanI;
    /// <summary>기록한 승교점 수</summary>
    public int NodeCount;
    /// <summary>반복 풀이로 찾은 승교점들의 |z| 최댓값 [km]</summary>
    public double MaxNodeResidual;
    /// <summary>승교점 시각 [s]. 그림·보고서용 기록이며 영년율 계산에는 아래 기울기만 쓴다</summary>
    public List<double> NodeTimes;
    /// <summary>승교점마다 기록한 Ω [rad], 연속화(±2π 보정)한 값</summary>
    public List<double> NodeRaans;
    /// <summary>승교점마다 기록한 ω [rad], 연속화(±2π 보정)한 값</summary>
    public List<double> NodeArgps;
}

/// <summary>
/// 수치 전파에서 J2 영년율을 뽑는다 (docs/m2-answer-key.md 2.3절).
///  1. 고정 스텝(RK4)으로 전파하며 매 스텝 끝의 접촉요소 a, e, i 를 더해 시간평균을 낸다.
///  2. z 가 음 → 양으로 바뀐 스텝에서 승교점 시각을 뉴턴 반복으로 찾는다.
///     스텝 시작 상태에서 τ 만큼 한 스텝 전파한 z(τ) 를 0 으로 만든다 (dz/dτ = v_z).
///  3. 승교점마다 Ω, ω 를 기록해 연속화하고 선형 최소제곱 기울기를 영년율로 쓴다.
/// </summary>
public sealed class SecularRateExtractor
{
    const int MaxNewtonIterations = 20;
    /// <summary>승교점 z 허용치 [km]. 1e-9 km = 1 µm. 위치 7000 km 의 ulp(1e-12 km) 보다 충분히 큼</summary>
    const double NodeTolerance = 1e-9;

    readonly OrbitPropagator propagator;
    readonly CentralBody central;

    public SecularRateExtractor(IForceModel force, CentralBody central)
    {
        propagator = new OrbitPropagator(force);
        this.central = central;
    }

    /// <param name="s0">시작 상태 (시각 0)</param>
    /// <param name="duration">전파 기간 [s]</param>
    /// <param name="step">RK4 스텝 [s]</param>
    public SecularRateResult Measure(StateVector s0, double duration, double step)
    {
        PropagatorSettings settings = new PropagatorSettings();
        settings.Kind = IntegratorKind.RK4;
        settings.Step = step;
        settings.OutputInterval = step;

        int stepCount = (int)MathUtility.RoundToInt(duration / step);
        List<double> nodeTimes = new List<double>();
        List<double> raans = new List<double>();
        List<double> argps = new List<double>();

        double sumA = 0.0, sumE = 0.0, sumI = 0.0;
        double maxResidual = 0.0;
        StateVector s = s0;

        for (int k = 0; k < stepCount; k++)
        {
            double t = k * step;                // 덧셈 누적 대신 매번 새로 계산
            double tNext = (k + 1) * step;
            StateVector next = propagator.Propagate(s, t, tNext, settings, null).FinalState;

            OrbitalElements oe = OrbitConverter.ToElements(central, next);
            sumA += oe.p / (1.0 - oe.e * oe.e);
            sumE += oe.e;
            sumI += oe.i;

            if (s.Position.z < 0.0 && next.Position.z >= 0.0)
            {
                double tau;
                StateVector node = FindAscendingNode(s, t, step, settings, out tau);
                double residual = MathUtility.Abs(node.Position.z);
                if (residual > maxResidual) maxResidual = residual;

                OrbitalElements ne = OrbitConverter.ToElements(central, node);
                nodeTimes.Add(t + tau);
                raans.Add(ne.raan);
                argps.Add(ne.argp);
            }
            s = next;
        }

        List<double> raanSeries = Unwrap(raans);
        List<double> argpSeries = Unwrap(argps);
        SecularRateResult result = new SecularRateResult();
        result.RaanRate = FitSlope(nodeTimes, raanSeries);
        result.ArgpRate = FitSlope(nodeTimes, argpSeries);
        result.NodeTimes = nodeTimes;
        result.NodeRaans = raanSeries;
        result.NodeArgps = argpSeries;
        result.MeanA = sumA / stepCount;
        result.MeanE = sumE / stepCount;
        result.MeanI = sumI / stepCount;
        result.NodeCount = nodeTimes.Count;
        result.MaxNodeResidual = maxResidual;
        return result;
    }

    /// <summary>스텝 시작 상태 s(시각 t)에서 z = 0 이 되는 τ ∈ (0, step] 를 뉴턴 반복으로 찾는다.</summary>
    StateVector FindAscendingNode(StateVector s, double t, double step, PropagatorSettings settings, out double tau)
    {
        tau = -s.Position.z / s.Velocity.z;     // 직선 근사 초기값
        StateVector at = s;
        for (int iter = 0; iter < MaxNewtonIterations; iter++)
        {
            if (tau <= 0.0) tau = step * 1e-6;  // 스텝 시작점 바로 뒤로 (0 스텝은 전파기가 처리하지 않음)
            if (tau > step) tau = step;
            at = propagator.Propagate(s, t, t + tau, settings, null).FinalState;
            double z = at.Position.z;
            if (MathUtility.Abs(z) < NodeTolerance) return at;
            tau -= z / at.Velocity.z;
        }
        throw new InvalidOperationException("승교점 뉴턴 반복이 수렴하지 않음 (t = " + t + " s)");
    }

    /// <summary>±π 경계를 넘을 때 2π 를 보정해 각을 연속으로 만든다.</summary>
    static List<double> Unwrap(List<double> angles)
    {
        List<double> result = new List<double>(angles.Count);
        double offset = 0.0;
        for (int k = 0; k < angles.Count; k++)
        {
            if (k > 0)
            {
                double d = angles[k] - angles[k - 1];
                if (d > ConstUtility.PI) offset -= ConstUtility.TWO_PI;
                else if (d < -ConstUtility.PI) offset += ConstUtility.TWO_PI;
            }
            result.Add(angles[k] + offset);
        }
        return result;
    }

    /// <summary>선형 최소제곱 기울기. 평균을 빼고 계산해 큰 시각값의 반올림을 줄인다.</summary>
    static double FitSlope(List<double> t, List<double> y)
    {
        int n = t.Count;
        if (n < 2) return double.NaN;
        double tMean = 0.0, yMean = 0.0;
        for (int k = 0; k < n; k++) { tMean += t[k]; yMean += y[k]; }
        tMean /= n;
        yMean /= n;
        double num = 0.0, den = 0.0;
        for (int k = 0; k < n; k++)
        {
            double dt = t[k] - tMean;
            num += dt * (y[k] - yMean);
            den += dt * dt;
        }
        return num / den;
    }
}
