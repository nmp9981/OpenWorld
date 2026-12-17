using System.Collections.Generic;

/// <summary>
/// M7 관찰 O-1~O-3 계산 (판정 없음). 정답지 5장 관찰 항목.
/// Unity 에 의존하지 않아 편집기 밖 하네스에서도 같은 코드로 돌릴 수 있다.
///  - O-1·O-2: SGP4 기점 상태(TEME)를 초기값으로 수치 전파기(2체 + J2, RK45)를 돌려 SGP4 와 비교한다.
///    TEME 를 관성계로 본다(24시간 동안 TEME 축의 세차 변화는 약 0.14″, 7000 km 에서 5 m 수준).
///  - O-3: 지상국 통과(AOS·TCA·LOS)를 SGP4 와 수치 전파기로 각각 예측해 비교한다.
/// </summary>
public static class M7Comparison
{
    /// <summary>시각 t [s, 기점 기준] 의 TEME 위치 [km]</summary>
    public delegate Vector3D PositionAt(double t);

    // ───────────────────────── 수치 궤적 ─────────────────────────

    /// <summary>RK45 로 미리 전파해 둔 궤적. 임의 시각은 가장 가까운 앞 표본에서 다시 전파해 구한다.</summary>
    public sealed class NumericalTrajectory
    {
        readonly OrbitPropagator propagator;
        readonly PropagatorSettings settings;
        readonly List<PropagationSample> samples = new List<PropagationSample>();
        readonly double interval;

        public NumericalTrajectory(IForceModel force, StateVector initial, double duration, double outputInterval)
        {
            propagator = new OrbitPropagator(force);
            settings = new PropagatorSettings();
            settings.Kind = IntegratorKind.RK45;
            settings.Step = 10.0;
            settings.RelTol = 1e-12;
            settings.AbsTol = 1e-15;
            settings.OutputInterval = outputInterval;
            interval = outputInterval;
            propagator.Propagate(initial, 0.0, duration, settings, samples);
        }

        public IList<PropagationSample> Samples => samples;

        public Vector3D Position(double t)
        {
            int k = (int)MathUtility.Floor(t / interval);
            if (k < 0) k = 0;
            if (k > samples.Count - 1) k = samples.Count - 1;
            PropagationSample s = samples[k];
            if (t == s.Time) return s.State.Position;
            PropagatorSettings one = settings;
            one.OutputInterval = MathUtility.Abs(t - s.Time) + 1.0;
            return propagator.Propagate(s.State, s.Time, t, one, null).FinalState.Position;
        }
    }

    /// <summary>오차를 SGP4 상태 기준 RSW 축으로 나눈 값 [km]: 반지름(R), 진행(S), 궤도면 수직(W)</summary>
    public static Vector3D ToRsw(Vector3D difference, Vector3D r, Vector3D v)
    {
        Vector3D rHat = r / r.Magnitude();
        Vector3D h = Vector3D.Cross(r, v);
        Vector3D wHat = h / h.Magnitude();
        Vector3D sHat = Vector3D.Cross(wHat, rHat);
        return new Vector3D(Vector3D.Dot(difference, rHat), Vector3D.Dot(difference, sHat), Vector3D.Dot(difference, wHat));
    }

    /// <summary>2체 접촉 장반경 a = 1 / (2/r − v²/μ) [km]</summary>
    public static double OsculatingSemiMajorAxis(StateVector s, double mu)
    {
        double r = s.Position.Magnitude();
        double v2 = Vector3D.Dot(s.Velocity, s.Velocity);
        return 1.0 / (2.0 / r - v2 / mu);
    }

    /// <summary>
    /// TLE 의 B* 칸(54~61번째)을 0 으로 바꾼 TLE. 항력의 몫을 분리할 때 쓴다(체크섬은 맞추지 않는다).
    /// </summary>
    public static TwoLineElement WithoutDrag(string name, string line1, string line2)
    {
        string l1 = line1.Substring(0, 53) + " 00000-0" + line1.Substring(61);
        return TwoLineElement.Parse(name, l1, line2);
    }

    // ───────────────────────── 지상국 통과 ─────────────────────────

    public struct Pass
    {
        public double Aos, Tca, Los;          // s, 기점 기준
        public double MaxElevation;           // rad
        public bool StartsInside, EndsInside; // 구간 처음·끝에 이미 보이는 중이면 참 (그쪽 시각은 구간 끝)
    }

    /// <summary>
    /// 지구 고정 위치 → 고각을 주는 함수와 함께 통과를 찾는다.
    /// gmstOffsetSec 는 UT1 − UTC [s] 를 흉내 낸다(GMST 를 그만큼 늦게 계산). polarRad 는 지구 고정 좌표를 x·y 축으로 각각 그만큼 돌린다(극운동 크기 시험).
    /// </summary>
    public sealed class PassPredictor
    {
        readonly GroundStation station;
        readonly TwoLineElement epoch;
        readonly double maskRad;
        readonly double gmstOffsetSec;
        readonly double polarRad;

        public PassPredictor(GroundStation station, TwoLineElement epoch, double maskRad, double gmstOffsetSec, double polarRad)
        {
            this.station = station;
            this.epoch = epoch;
            this.maskRad = maskRad;
            this.gmstOffsetSec = gmstOffsetSec;
            this.polarRad = polarRad;
        }

        public double Elevation(PositionAt teme, double t)
        {
            double gmst = TemeConversion.Gmst82(epoch.EpochJulianDayBase, epoch.EpochDayOfYear + (t + gmstOffsetSec) / 86400.0);
            Vector3D r = TemeConversion.TemeToPefPosition(teme(t), gmst);
            if (polarRad != 0.0) r = PolarRotate(r, polarRad);
            return station.Observe(r, new Vector3D(0, 0, 0)).Elevation;
        }

        /// <summary>[0, duration] 을 scanStep 간격으로 훑어 통과를 찾고, AOS·LOS 는 이분법, TCA 는 황금분할로 tol 까지 좁힌다</summary>
        public List<Pass> Find(PositionAt teme, double duration, double scanStep, double tol)
        {
            List<Pass> passes = new List<Pass>();
            double prevT = 0.0;
            double prevE = Elevation(teme, 0.0) - maskRad;
            bool inside = prevE > 0.0;
            Pass current = new Pass();
            if (inside) { current.Aos = 0.0; current.StartsInside = true; }

            int n = (int)MathUtility.Floor(duration / scanStep);
            for (int k = 1; k <= n; k++)
            {
                double t = k * scanStep;
                double e = Elevation(teme, t) - maskRad;
                if (!inside && e > 0.0)
                {
                    current = new Pass();
                    current.Aos = Crossing(teme, prevT, t, tol);
                    inside = true;
                }
                else if (inside && e <= 0.0)
                {
                    current.Los = Crossing(teme, prevT, t, tol);
                    Finish(teme, ref current, tol);
                    passes.Add(current);
                    inside = false;
                }
                prevT = t;
                prevE = e;
            }
            if (inside)
            {
                current.Los = prevT;
                current.EndsInside = true;
                Finish(teme, ref current, tol);
                passes.Add(current);
            }
            return passes;
        }

        double Crossing(PositionAt teme, double a, double b, double tol)
        {
            double fa = Elevation(teme, a) - maskRad;
            while (b - a > tol)
            {
                double m = 0.5 * (a + b);
                double fm = Elevation(teme, m) - maskRad;
                if ((fm > 0.0) == (fa > 0.0)) { a = m; fa = fm; }
                else b = m;
            }
            return 0.5 * (a + b);
        }

        void Finish(PositionAt teme, ref Pass p, double tol)
        {
            // 황금분할로 고각 최대 시각
            const double InvPhi = 0.6180339887498949;
            double a = p.Aos, b = p.Los;
            double c = b - InvPhi * (b - a);
            double d = a + InvPhi * (b - a);
            double fc = Elevation(teme, c), fd = Elevation(teme, d);
            while (b - a > tol)
            {
                if (fc > fd) { b = d; d = c; fd = fc; c = b - InvPhi * (b - a); fc = Elevation(teme, c); }
                else { a = c; c = d; fc = fd; d = a + InvPhi * (b - a); fd = Elevation(teme, d); }
            }
            p.Tca = 0.5 * (a + b);
            p.MaxElevation = Elevation(teme, p.Tca);
        }

        static Vector3D PolarRotate(Vector3D r, double angle)
        {
            // x 축으로 angle, 이어서 y 축으로 angle 돌린다 (극운동 x_p, y_p 의 크기 시험용)
            double c = MathUtility.Cos(angle), s = MathUtility.Sin(angle);
            Vector3D a = new Vector3D(r.x, c * r.y + s * r.z, -s * r.y + c * r.z);
            return new Vector3D(c * a.x - s * a.z, a.y, s * a.x + c * a.z);
        }
    }
}
