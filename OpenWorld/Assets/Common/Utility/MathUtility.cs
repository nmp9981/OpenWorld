using System.IO.Hashing;
using Unity.Mathematics;
using UnityEngine;

public static class MathUtility
{
    #region 기초 함수
    /// <summary>
    /// 더 작은 값
    /// </summary>
    /// <param name="x"></param>
    /// <param name="y"></param>
    /// <returns></returns>
    public static double Min(double x, double y)
    {
        return (x>y) ? y : x;
    }
    /// <summary>
    /// 더 큰 값
    /// </summary>
    /// <param name="x"></param>
    /// <param name="y"></param>
    /// <returns></returns>
    public static double Max(double x, double y)
    {
        return (x > y) ? x : y;
    }
   
    /// <summary>
    /// 절댓값 구하기
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Abs(double x)
    {
        return (x < 0) ? -x : x;
    }

    #endregion

    #region 보간
    /// <summary>
    /// Clamp, 사이에 있는 값으로 보정
    /// </summary>
    /// <param name="value"></param>
    /// <param name="min"></param>
    /// <param name="max"></param>
    /// <returns></returns>
    public static double ClampValue(double value, double min, double max)
    {
        if (value < min)
        {
            return min;
        }
        else if (value > max)
        {
            return max;
        }
        return value;
    }
    /// <summary>
    /// 기본 선형 보간 함수
    /// </summary>
    /// <param name="a"></param>
    /// <param name="b"></param>
    /// <param name="t"></param>
    /// <returns></returns>
    public static double Lerp(double a, double b, double t)
    {
        t = ClampValue(t, 0, 1);
        return a + (b - a) * t;
    }
    /// <summary>
    /// 선형 외삽 포함: t 제한 없음. t>1 또는 t<0이면 구간 밖으로 연장.
    /// </summary>
    public static double LerpUnclamped(double a, double b, double t)
    {
        return a * (1 - t) + b * t;   // Clamp 없음
    }
    /// <summary>
    /// 역보간: value가 a~b 구간에서 차지하는 비율 t를 반환. Lerp의 역함수.
    /// </summary>
    public static double InverseLerp(double a, double b, double value)
    {
        if (a == b) return 0;               // 0으로 나누기 방지
        return ClampValue((value - a) / (b - a),0,1);
    }
    /// <summary>
    /// 보간 벡터버전
    /// </summary>
    /// <param name="a"></param>
    /// <param name="b"></param>
    /// <param name="t"></param>
    /// <returns></returns>
    public static Vector3D Lerp(Vector3D a,Vector3D b, double t)
    {
        t = ClampValue(t,0,1);
        return new Vector3D(
            Lerp(a.x, b.x, t),
            Lerp(a.y, b.y, t),
            Lerp(a.z, b.z, t)
        );
    }
    /// <summary>
    /// 각도 보간
    /// </summary>
    /// <param name="a"></param>
    /// <param name="b"></param>
    /// <param name="t"></param>
    /// <returns></returns>
    public static double LerpAngle(double a, double b, double t)
    {
        double delta = (b - a)% 360;      // 차이를 0~360으로 감기
        if (delta > 180) delta -= 360;          // 180 넘으면 반대 방향이 더 짧음
        if (delta < -180) delta += 360;
        return a + delta * ClampValue(t,0,1);
    }
    /// <summary>
    /// 현재값을 목표값으로 임계 감쇠 스프링을 따라 부드럽게 이동시킨다.
    /// currentVelocity는 ref로 상태를 유지한다(호출 간 속도 보존).
    /// </summary>
    /// <param name="current">현재값</param>
    /// <param name="target">목표값</param>
    /// <param name="currentVelocity">현재 속도(ref, 매 호출 갱신됨)</param>
    /// <param name="smoothTime">목표 도달 대략 시간(작을수록 빠름)</param>
    /// <param name="deltaTime">한 스텝 시간(보통 Time.fixedDeltaTime)</param>
    /// <param name="maxSpeed">최대 속도 제한(선택)</param>
    public static double SmoothDamp(
        double current, double target, ref double currentVelocity,
        double smoothTime, double deltaTime,
        double maxSpeed = double.PositiveInfinity)
    {
        // smoothTime이 0이 되지 않게 최소값 보장
        smoothTime = Max(0.0001, smoothTime);
        double omega = 2.0 / smoothTime;              // 자연 진동수 ω = 2/T

        double x = omega * deltaTime;
        // e^(-x) 유리함수 근사 (실시간용). 정밀도 원하면 Exp(-x)로 교체 가능
        double expApprox = 1.0 / (1.0 + x + 0.48 * x * x + 0.235 * x * x * x);

        double change = current - target;             // 목표까지 거리 d₀
        double originalTarget = target;

        // 최대 속도 제한 (한 스텝 이동량 클램프)
        double maxChange = maxSpeed * smoothTime;
        change = ClampValue(change, -maxChange, maxChange);
        target = current - change;

        // 임계 감쇠 해석해
        double temp = (currentVelocity + omega * change) * deltaTime;
        currentVelocity = (currentVelocity - omega * temp) * expApprox;
        double output = target + (change + temp) * expApprox;

        // 오버슈트 방지: 목표를 지나쳤으면 목표에 고정
        if ((originalTarget - current > 0.0) == (output > originalTarget))
        {
            output = originalTarget;
            currentVelocity = (output - originalTarget) / deltaTime;
        }

        return output;
    }
    #endregion

    #region 올림, 내림, 반올림
    /// <summary>
    /// 반올림, 소수 첫번째 자리에서 반올림
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static long RoundToInt(double x)
    {
        // NaN, 무한대, long 범위를 벗어나는 매우 큰 수 처리
        if (double.IsNaN(x) || double.IsInfinity(x) || x >= long.MaxValue || x <= long.MinValue)
            return (long)x;

        double decimalValue = x-(long)x;//소수 값
        long intValue = (long)x;//정수 값

        //딱 떨어짐
        if (decimalValue == 0) return intValue;

        //올림
        if (decimalValue >= 0.5)
            return intValue+1;
        else if(decimalValue<=-0.5)
            return intValue-1;

        //버림
        return intValue;
    }
    /// <summary>
    /// 반올림, 소수 N째자리까지 반올림
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Round(double x,int digit)
    {
        // NaN, 무한대는 그대로 반환
        if (double.IsNaN(x) || double.IsInfinity(x))
            return x;

        double n10 = Pow(10, digit);
        double x10n = x * n10;

        // 스케일 후 long 범위를 벗어나면 안전하게 원본 반환
        if (x10n >= long.MaxValue || x10n <= long.MinValue)
            return x;

        double decimalValue = x10n - (long)x10n;//소수 값
        long intValue = (long)x10n;//정수 값

        //딱 떨어짐
        if (decimalValue == 0) return (double)intValue/n10;

        //올림(숫자 변동)
        if (decimalValue >= 0.5)
            intValue += 1;
        else if (decimalValue <= -0.5)
            intValue -= 1;

        return (double)intValue/n10;
    }

    /// <summary>
    /// 내림 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static long FloorToInt(double x)
    {
        // NaN, 무한대, long 범위를 벗어나는 매우 큰 수 처리
        if (double.IsNaN(x) || double.IsInfinity(x) || x >= long.MaxValue || x <= long.MinValue)
            return (long)x;

        long intX = (long)x;
        if (x < 0 && intX != x)//음수 보정
        {
            intX -= 1;
        }
        return intX;
    }
    /// <summary>
    /// 내림 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Floor(double x)
    {
        // NaN, 무한대, long 범위를 벗어나는 매우 큰 수 처리
        if (double.IsNaN(x) || double.IsInfinity(x) || x >= long.MaxValue || x <= long.MinValue)
            return (long)x;

        long intX = (long)x;
        if (x < 0 && intX != x)//음수 보정
        {
            intX -= 1;
        }
        return (double)intX;
    }

    /// <summary>
    /// 올림 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static long CeilToInt(double x)
    {
        // NaN, 무한대, long 범위를 벗어나는 매우 큰 수 처리
        if (double.IsNaN(x) || double.IsInfinity(x) || x >= long.MaxValue || x <= long.MinValue)
            return (long)x;

        long intX = (long)x;
        //원래부터 정수
        if (intX == x) return intX;

        //음수 보정
        if (x < 0 && intX != x)
        {
            return intX;
        }
        return intX + 1;
    }

    #endregion

    /// <summary>
    /// 2차 적분
    /// </summary>
    /// <param name="vec0"></param>
    /// <param name="dt"></param>
    /// <returns></returns>
    public static Vector3D Integrate(Vector3D vec0, double dt)
    {
        return vec0 * dt;
    }

    #region 경우의 수
    /// <summary>
    /// 팩토리얼
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Fact(long x)
    {
        //음수 방어
        if (x < 0) return double.NaN;
        //지나치게 큰수
        if(x>= long.MaxValue) return double.NaN;

        //0!, 1!
        if (x < 2) return 1;

        double res = 1;
        for(int i = (int)x; i > 1; i--)
        {
            res *= i;
        }
        return res;
    }
    /// <summary>
    /// 순열
    /// </summary>
    /// <param name="n"></param>
    /// <param name="r"></param>
    /// <returns></returns>
    public static double NPR(long n, long r)
    {
        //음수 방어
        if (n < 0 || r<0) return double.NaN;
        //지나치게 큰수
        if (n >= long.MaxValue || r>=long.MaxValue) return double.NaN;
        //정의 위배
        if(n<r) return double.NaN;

        return Fact(n) / Fact(n - r);
    }
    /// <summary>
    /// 조합
    /// </summary>
    /// <param name="n"></param>
    /// <param name="r"></param>
    /// <returns></returns>
    public static double NCR(long n, long r)
    {
        //음수 방어
        if (n < 0 || r <= 0) return double.NaN;
        //지나치게 큰수
        if (n >= long.MaxValue || r >= long.MaxValue) return double.NaN;
        //정의 위배
        if (n < r) return double.NaN;

        return NPR(n,r) / Fact(r);
    }
    #endregion

    #region 지수/로그 함수 
    /// <summary>
    /// 거듭지수 계산
    /// </summary>
    /// <param name="a"></param>
    /// <param name="n"></param>
    /// <returns></returns>
    public static double Pow(double a, long n)
    {
        if (n < 0) return 1 / Pow(a, -n);//음수 지수
        if (n == 0) return 1;
        if (n == 1) return a;

        double half = Pow(a, n / 2);
        if (n % 2 == 0) return half*half;
        else return half * half * a;
    }

    /// <summary>
    /// 거듭지수 계산
    /// 실수일때는 e^xlna로 계산
    /// </summary>
    /// <param name="a"></param>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Pow(double a, double x)
    {
        if (x == 0) return 1;
        if (x == 1) return a;

        //로그 예외
        if (a <= 0) return double.NaN;

        //x를 정수, 소수 분리
        double decimalValue = x - (long)x;//소수 값
        long intValue = (long)x;//정수 값

        //정수 결과
        double axLong = Pow(a,intValue);

        //소수 결과
        //xlna
        double lna = Log(a);
        double xlna = decimalValue * lna;

        //e^xlna, 테일러 급수 활용
        return Exp(xlna)* axLong;
    }

    /// <summary>
    /// e^x 계산
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Exp(double x)
    {
        if (double.IsNaN(x)) return double.NaN;
        if (x > 709.782712893384) return double.PositiveInfinity;
        if (x < -745.133219101941) return 0.0;

        // e^x = 2^n * e^r,  |r| <= ln2/2
        long n = RoundToInt(x * ConstUtility.INV_LN2);
        double r = x - n * ConstUtility.LN2_HI;
        r -= n * ConstUtility.LN2_LO;

        // e^r 테일러, |r| <= 0.347
        double term = 1.0;
        double sum = 1.0;
        for (int i = 1; i <= 14; i++)
        {
            term *= r / i;
            sum += term;
        }

        return sum * Pow2(n);
    }
    /// <summary>2^n. 지수부 직접 조작 — 오차 0.</summary>
    private static double Pow2(long n)
    {
        if (n > 1023) return double.PositiveInfinity;
        if (n < -1074) return 0.0;
        if (n >= -1022)
            return System.BitConverter.Int64BitsToDouble((n + 1023L) << 52);
        // 비정규화 영역: 두 단계로
        return System.BitConverter.Int64BitsToDouble((n + 1074L) << 52) * 4.9406564584124654e-324;
    }

    /// <summary>
    /// 제곱근
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Sqrt(double x)
    {
        if (double.IsNaN(x) || x < 0.0) return double.NaN;
        if (x == 0.0) return 0.0;
        if (double.IsPositiveInfinity(x)) return x;

        // 범위 축소: x = m · 4^k,  m ∈ [1, 4)
        int k = 0;
        double m = x;
        while (m >= 4.0) { m *= 0.25; k++; }
        while (m < 1.0) { m *= 4.0; k--; }

        // 선형 초기 근사 후 Newton 5회 — |오차| < 1e-16 보장
        double y = 0.5 + 0.5 * m;
        y = 0.5 * (y + m / y);
        y = 0.5 * (y + m / y);
        y = 0.5 * (y + m / y);
        y = 0.5 * (y + m / y);
        y = 0.5 * (y + m / y);

        return y * Pow2(k);   // 오차 0
    }
    /// <summary>
    /// 세제곱근 계산
    /// </summary>
    /// <param name="a"></param>
    /// <param name="n"></param>
    /// <returns></returns>
    public static double Cbrt(double x)
    {
        if (x == 0) return 0;
        if (double.IsNaN(x) || double.IsInfinity(x)) return x;//NaN
        if (x < 0) return -Cbrt(-x);//음수 정의역

        // 범위 축소: x = m · 8^k,  m ∈ [1, 8)  →  ∛x = ∛m · 2^k
        int k = 0;
        double m = x;
        while (m >= 8) { m *= 0.125; k++; }
        while (m < 1) { m *= 8; k--; }

        double y = 0.5 + 0.3 * m;
        const int MAX_ITER = 20;
        for (int i = 0; i < MAX_ITER; i++)
        {
            double prev = y;
            y = (2.0 * y + m / (y * y)) / 3.0;
            if (Abs(y - prev) <= ConstUtility.Epcilon12 * y) break;
        }

        //축소한만큼 다시 곱함
        if (k >= 0) for (int i = 0; i < k; i++) y *= 2;
        else for (int i = 0; i < -k; i++) y *= 0.5;
        return y;
    }

    /// <summary>
    /// 자연로그 계산
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Log(double x)
    {
        if (double.IsNaN(x) || x < 0.0) return double.NaN;
        if (x == 0.0) return double.NegativeInfinity;
        if (double.IsPositiveInfinity(x)) return double.PositiveInfinity;

        // --- 지수부 분리: x = m * 2^e,  m ∈ [√2/2, √2) ---
        long bits = System.BitConverter.DoubleToInt64Bits(x);
        int e = (int)((bits >> 52) & 0x7FF) - 1023;

        if (e == -1023)   // 비정규화수: 정규화 후 재시도
        {
            x *= 9007199254740992.0;   // 2^53
            bits = System.BitConverter.DoubleToInt64Bits(x);
            e = (int)((bits >> 52) & 0x7FF) - 1023 - 53;
        }

        // 가수부만 남겨 m ∈ [1, 2)
        double m = System.BitConverter.Int64BitsToDouble(
            (bits & 0x000FFFFFFFFFFFFFL) | 0x3FF0000000000000L);

        // m ∈ [√2/2, √2) 로 재조정 — |s| 최소화
        if (m > 1.4142135623730951) { m *= 0.5; e++; }

        // --- ln m : atanh 급수 ---
        double s = (m - 1.0) / (m + 1.0);      // |s| <= 0.172
        double s2 = s * s;

        double sum = s;
        double term = s;
        for (int i = 3; i <= 21; i += 2)
        {
            term *= s2;
            sum += term / i;
        }
        double lnM = 2.0 * sum;

        return lnM + e * ConstUtility.LN2_HI + e * ConstUtility.LN2_LO;
    }

    /// <summary>
    /// 상용로그 계산
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Log10(double x)
    {
        if (x <= 0) return double.NaN;//범위 예외
        if (x == 1) return 0;//1

        return Log(x) / Log(10);
    }
    /// <summary>
    /// 밑이 k인 로그 계산
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double LogK(double x, double k)
    {
        if (x <= 0) return double.NaN;//범위 예외
        if(k==1) return double.NaN;//정의 위배
        if (x == 1) return 0;//1

        return Log(x) / Log(k);
    }

    #endregion

    #region 삼각함수
    /// <summary>
    /// 도를 라디안으로
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double ToRadianAngle(double x)
    {
        //정의역 조절
        x = x % 360;

        return x * ConstUtility.PI/180;
    }

    /// <summary>
    /// 라디안을 육십분법으로
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double ToDegreeAngle(double x)
    {
        //정의역 조절
        x = x % (2 * ConstUtility.PI);

        return x * 180/ConstUtility.PI;
    }
    /// <summary>
    /// 각도차 구하기
    /// </summary>
    /// <param name="a"></param>
    /// <param name="b"></param>
    /// <returns></returns>
    public static double AngleDiff(double a, double b)
    {
        double d = a - b;
        while (d > ConstUtility.PI) d -= ConstUtility.TWO_PI;
        while (d < -ConstUtility.PI) d += ConstUtility.TWO_PI;
        return MathUtility.Abs(d);
    }

    /// <summary>
    /// Sin 함수
    /// 방식: fdlibm(Sun, 1993) s_sin.c 와 같다.
    ///  1) |x| ≤ π/4 면 바로 다항식.
    ///  2) 그 밖은 x = n·(π/2) + (y0 + y1) 으로 접는다. 나머지를 double 두 개(y0 + y1)로 들고 가서
    ///     π/2 의 자릿수 손실 없이 다항식에 넘긴다.
    /// 정확도: |x| ≤ 2^20·π/2 (약 1.6e6) 에서 1 ulp 이내. 그보다 크면 인자 축소가 점점 부정확해진다.
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Sin(double x)
    {
        if (double.IsNaN(x) || double.IsInfinity(x)) return double.NaN;

        if (Abs(x) <= ConstUtility.PI_4)
        {
            if (Abs(x) < TWO_POW_M27) return x;   // sin x = x (x³/6 이 x 의 반 ulp 보다 작음)
            return KernelSin(x, 0.0);
        }

        int q = ReduceHalfPi(x, out double y0, out double y1);
        switch (q)
        {
            case 0: return KernelSin(y0, y1);
            case 1: return KernelCos(y0, y1);
            case 2: return -KernelSin(y0, y1);
            default: return -KernelCos(y0, y1);
        }
    }
    /// <summary>
    /// Cos 함수
    /// 방식: fdlibm s_cos.c 와 같다. Sin 과 같은 인자 축소를 쓴다.
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Cos(double x)
    {
        if (double.IsNaN(x) || double.IsInfinity(x)) return double.NaN;

        if (Abs(x) <= ConstUtility.PI_4) return KernelCos(x, 0.0);

        int q = ReduceHalfPi(x, out double y0, out double y1);
        switch (q)
        {
            case 0: return KernelCos(y0, y1);
            case 1: return -KernelSin(y0, y1);
            case 2: return -KernelCos(y0, y1);
            default: return KernelSin(y0, y1);
        }
    }

    private const double TWO_POW_M27 = 7.450580596923828125e-9;   // 2^-27

    /// <summary>
    /// double 의 지수부(편향 포함, 0~2047)
    /// </summary>
    private static int ExponentBits(double v)
    {
        return (int)((System.BitConverter.DoubleToInt64Bits(v) >> 52) & 0x7FF);
    }

    /// <summary>
    /// π/2 인자 축소: x = n·(π/2) + (y0 + y1), |y0 + y1| ≲ π/4.
    /// 반환값은 n mod 4 (0~3).
    /// 방식: fdlibm e_rem_pio2.c 의 중간 크기 경로. π/2 를 33비트씩 세 조각(PIO2_1, _2, _3)으로 나눠
    /// n·조각 곱이 정확하도록 하고, 나머지가 0 근처라 앞자리가 상쇄되면 다음 조각까지 뺀다.
    /// </summary>
    private static int ReduceHalfPi(double x, out double y0, out double y1)
    {
        double fn = RoundToInt(x * ConstUtility.TWO_OVER_PI);
        double r = x - fn * ConstUtility.PIO2_1;      // n·PIO2_1 이 정확하므로 이 뺄셈도 정확
        double w = fn * ConstUtility.PIO2_1T;
        y0 = r - w;

        int j = ExponentBits(x);
        if (j - ExponentBits(y0) > 16)                // 2번째 조각이 필요 (앞자리 16비트 넘게 상쇄)
        {
            double t = r;
            w = fn * ConstUtility.PIO2_2;
            r = t - w;
            w = fn * ConstUtility.PIO2_2T - ((t - r) - w);
            y0 = r - w;
            if (j - ExponentBits(y0) > 49)            // 3번째 조각이 필요
            {
                t = r;
                w = fn * ConstUtility.PIO2_3;
                r = t - w;
                w = fn * ConstUtility.PIO2_3T - ((t - r) - w);
                y0 = r - w;
            }
        }
        y1 = (r - y0) - w;                            // y0 에 담기지 못한 꼬리

        int q = (int)((long)fn & 3L);
        if (q < 0) q += 4;
        return q;
    }

    /// <summary>
    /// sin(x + y) 다항식 본체. |x| ≤ π/4, y 는 x 의 꼬리(|y| ≤ ulp(x)/2).
    /// 계수: fdlibm k_sin.c (Remez 최소최대 근사, 오차 2^-58.5).
    /// sin(x+y) ≈ x + S1·x³ + ... 를 꼬리 y 의 1차 보정(cos x ≈ 1 − x²/2)까지 넣어 계산한다.
    /// </summary>
    public static double KernelSin(double x, double y)
    {
        double z = x * x;
        double v = z * x;
        double r = SIN_S2 + z * (SIN_S3 + z * (SIN_S4 + z * (SIN_S5 + z * SIN_S6)));
        return x - ((z * (0.5 * y - v * r) - y) - v * SIN_S1);
    }
    /// <summary>
    /// cos(x + y) 다항식 본체. |x| ≤ π/4.
    /// 계수: fdlibm k_cos.c (오차 2^-58).
    /// 1 − x²/2 에서 생기는 반올림을 (1 − w) − hz 로 되살려 더한다.
    /// </summary>
    public static double KernelCos(double x, double y)
    {
        double z = x * x;
        double r = z * (COS_C1 + z * (COS_C2 + z * (COS_C3 + z * (COS_C4 + z * (COS_C5 + z * COS_C6)))));
        double hz = 0.5 * z;
        double w = 1.0 - hz;
        return w + (((1.0 - w) - hz) + (z * r - x * y));
    }
    /// <summary>
    /// sin 급수 본체. |r| ≤ π/4 전제. (이전 이름 유지용, KernelSin(r, 0) 과 같다)
    /// </summary>
    public static double SinCore(double r)
    {
        return KernelSin(r, 0.0);
    }
    /// <summary>
    /// cos 급수 본체. |r| ≤ π/4 전제. (이전 이름 유지용, KernelCos(r, 0) 과 같다)
    /// </summary>
    public static double CosCore(double r)
    {
        return KernelCos(r, 0.0);
    }

    // ── fdlibm 출처 표시 ──
    // ReduceHalfPi, KernelSin, KernelCos, ArkTan, ArkTan2 의 알고리즘과 계수는 fdlibm 5.3 에서 왔다.
    // 원본 허락 문구:
    //   Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
    //   Developed at SunPro, a Sun Microsystems, Inc. business.
    //   Permission to use, copy, modify, and distribute this software is
    //   freely granted, provided that this notice is preserved.
    // fdlibm k_sin.c 계수
    private const double SIN_S1 = -1.66666666666666324348e-01;
    private const double SIN_S2 = 8.33333333332248946124e-03;
    private const double SIN_S3 = -1.98412698298579493134e-04;
    private const double SIN_S4 = 2.75573137070700676789e-06;
    private const double SIN_S5 = -2.50507602534068634195e-08;
    private const double SIN_S6 = 1.58969099521155010221e-10;
    // fdlibm k_cos.c 계수
    private const double COS_C1 = 4.16666666666666019037e-02;
    private const double COS_C2 = -1.38888888888741095749e-03;
    private const double COS_C3 = 2.48015872894767294178e-05;
    private const double COS_C4 = -2.75573143513906633035e-07;
    private const double COS_C5 = 2.08757232129817482790e-09;
    private const double COS_C6 = -1.13596475577881948265e-11;


    /// <summary>
    /// Tan 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Tan(double x)
    {
        return Sin(x) / Cos(x);
    }
    /// <summary>
    /// 1/Sin 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Cosec(double x)
    {
        return 1 / Sin(x);
    }
    /// <summary>
    /// 1/Cos 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Sec(double x)
    {
        return 1 / Cos(x);
    }
    /// <summary>
    /// 1/Tan 함수
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Cot(double x)
    {
        return 1/Tan(x);
    }
    /// <summary>
    /// Sin^-1 함수
    /// 반환은 호도법으로
    /// 식: asin x = atan2(x, √((1−x)(1+x))).
    /// 1 − x·x 대신 (1−x)(1+x) 를 쓴다. x ≥ 0.5 에서 1−x 는 정확하므로 |x|→1 에서도 자릿수를 잃지 않는다.
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double ArkSin(double x)
    {
        //정의역 설정
        if (double.IsNaN(x) || Abs(x) > 1) return double.NaN;
        if (x == 1) return ConstUtility.PI_2;
        if (x == -1) return -ConstUtility.PI_2;

        return ArkTan2(x, Sqrt((1.0 - x) * (1.0 + x)));
    }
    /// <summary>
    /// Cos^-1 함수
    /// 식: acos x = 2·atan2(√((1−x)(1+x)), 1+x)  (반각 공식, θ/2 = atan(sin θ / (1 + cos θ)))
    /// π/2 − asin x 는 x→1 에서 큰 두 수를 빼므로 앞자리가 상쇄된다(M0 F-02). 이 식은 뺄셈이 없다.
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double ArkCos(double x)
    {
        //정의역 설정
        if (double.IsNaN(x) || Abs(x) > 1) return double.NaN;
        if (x == -1) return ConstUtility.PI;   // 1+x = 0 이라 atan2(0, 0) 이 되므로 따로 처리

        return 2.0 * ArkTan2(Sqrt((1.0 - x) * (1.0 + x)), 1.0 + x);
    }
    /// <summary>
    /// Tan^-1 함수
    /// 방식: fdlibm s_atan.c 와 같다.
    ///  |x| 를 구간 네 개로 나눠 기준점 c (0.5, 1, 1.5, ∞) 둘레로 옮긴다: atan x = atan c + atan((x−c)/(1+cx)).
    ///  atan c 는 앞부분(ATAN_HI)과 꼬리(ATAN_LO) 두 double 로 들고 있어 상수 반올림이 결과에 들어가지 않는다.
    ///  옮긴 뒤 |t| ≤ 7/16 에서 Remez 다항식(오차 2^-56)을 쓴다.
    /// 정확도: 1 ulp 이내.
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double ArkTan(double x)
    {
        if (double.IsNaN(x)) return double.NaN;

        bool negative = x < 0.0;
        double ax = Abs(x);

        if (ax >= TWO_POW_66)   // atan x = π/2 (1/x 가 π/2 의 반 ulp 보다 작음)
        {
            double big = ATAN_HI[3] + ATAN_LO[3];
            return negative ? -big : big;
        }

        int id;
        if (ax < 0.4375)
        {
            if (ax < TWO_POW_M27) return x;   // atan x = x
            id = -1;
        }
        else if (ax < 1.1875)
        {
            if (ax < 0.6875) { id = 0; x = (2.0 * ax - 1.0) / (2.0 + ax); }   // c = 0.5
            else { id = 1; x = (ax - 1.0) / (ax + 1.0); }                      // c = 1
        }
        else if (ax < 2.4375) { id = 2; x = (ax - 1.5) / (1.0 + 1.5 * ax); }    // c = 1.5
        else { id = 3; x = -1.0 / ax; }                                         // c = ∞

        // 홀수·짝수 계수를 나눠 w = x⁴ 로 두 갈래 호너 계산
        double z = x * x;
        double w = z * z;
        double s1 = z * (ATAN_T[0] + w * (ATAN_T[2] + w * (ATAN_T[4] + w * (ATAN_T[6] + w * (ATAN_T[8] + w * ATAN_T[10])))));
        double s2 = w * (ATAN_T[1] + w * (ATAN_T[3] + w * (ATAN_T[5] + w * (ATAN_T[7] + w * ATAN_T[9]))));

        if (id < 0) return x - x * (s1 + s2);

        double result = ATAN_HI[id] - ((x * (s1 + s2) - ATAN_LO[id]) - x);
        return negative ? -result : result;
    }

    private const double TWO_POW_66 = 7.3786976294838206464e19;   // 2^66

    // fdlibm s_atan.c: atan(0.5), atan(1), atan(1.5), atan(∞) 의 앞부분과 꼬리
    private static readonly double[] ATAN_HI =
    {
        4.63647609000806093515e-01,
        7.85398163397448278999e-01,
        9.82793723247329054082e-01,
        1.57079632679489655800e+00,
    };
    private static readonly double[] ATAN_LO =
    {
        2.26987774529616870924e-17,
        3.06161699786838301793e-17,
        1.39033110312309984516e-17,
        6.12323399573676603587e-17,
    };
    // fdlibm s_atan.c: atan t ≈ t − t·(T0·t² + T1·t⁴ + ... + T10·t²²) 의 계수
    private static readonly double[] ATAN_T =
    {
         3.33333333333329318027e-01,
        -1.99999999998764832476e-01,
         1.42857142725034663711e-01,
        -1.11111104054623557880e-01,
         9.09088713343650656196e-02,
        -7.69187620504482999495e-02,
         6.66107313738753120669e-02,
        -5.83357013379057348645e-02,
         4.97687799461593236017e-02,
        -3.65315727442169155270e-02,
         1.62858201153657823623e-02,
    };
    // π 의 꼬리: π = PI_DOUBLE + PI_LO (fdlibm e_atan2.c)
    private const double PI_LO = 1.2246467991473531772e-16;

    /// <summary>
    /// Tan^-1 함수, 인자 2개
    /// x축 양의 방향 기준 (x,y)의 각도, 범위 -π ~ π
    /// 방식: fdlibm e_atan2.c 와 같다. 2·3사분면은 π − atan|y/x| 를 π 의 꼬리(PI_LO)까지 넣어 계산한다.
    /// 부호 있는 0: y = −0, x &lt; 0 이면 이전 구현과 같이 +π 를 돌려준다.
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double ArkTan2(double y, double x)
    {
        if (double.IsNaN(y) || double.IsNaN(x)) return double.NaN;

        // 무한대 조합 — IEEE 754 규약
        if (double.IsInfinity(x) || double.IsInfinity(y))
        {
            if (double.IsInfinity(x) && double.IsInfinity(y))
            {
                double q = (x > 0) ? ConstUtility.PI_4 : 3.0 * ConstUtility.PI_4;
                return (y > 0) ? q : -q;
            }
            if (double.IsInfinity(y)) return (y > 0) ? ConstUtility.PI_2 : -ConstUtility.PI_2;
            return (x > 0) ? 0.0 : ((y >= 0) ? ConstUtility.PI : -ConstUtility.PI);
        }

        if (x == 0.0)
        {
            if (y > 0.0) return ConstUtility.PI_2;
            if (y < 0.0) return -ConstUtility.PI_2;
            return double.IsNegative(x) ? ConstUtility.PI : 0.0;
        }
        if (x == 1.0) return ArkTan(y);

        // 지수 차이로 |y/x| 가 아주 크거나 작은 경우를 먼저 거른다 (y/x 의 오버·언더플로 방지)
        int k = ExponentBits(y) - ExponentBits(x);
        double z;
        if (y != 0.0 && k > 60)
        {
            z = ConstUtility.PI_2 + 0.5 * PI_LO;   // |y/x| > 2^60: atan = π/2
            return (y > 0.0) ? z : -z;
        }
        if (x < 0.0 && k < -60) z = 0.0;          // |y/x| < 2^-60 이고 2·3사분면: 아래에서 ±π 가 된다
        else z = ArkTan(Abs(y / x));

        if (x > 0.0) return (y >= 0.0) ? z : -z;                     // 1, 4사분면
        if (y >= 0.0) return ConstUtility.PI - (z - PI_LO);           // 2사분면
        return (z - PI_LO) - ConstUtility.PI;                         // 3사분면
    }
    /// <summary>
    /// 쌍곡선 함수 -Sinh
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Sinh(double x)
    {
        return (Exp(x) - Exp(-x)) / 2;
    }
    /// <summary>
    /// 쌍곡선 함수 -Cosh
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Cosh(double x)
    {
        return (Exp(x) + Exp(-x)) / 2;
    }
    /// <summary>
    /// 쌍곡선 함수 -Tanh
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static double Tanh(double x)
    {
        return Sinh(x) / Cosh(x);
    }
    #endregion

    #region FFT
    /// <summary>
    /// 짝수항 트위들 팩터 계산
    /// </summary>
    /// <param name="x"></param>
    /// <returns></returns>
    public static Complex Even_TwittleFactor(double[] data, float k)
    {
        int N = data.Length;
        Complex X = new Complex(0,0);
        for (int m = 0; m < N/2; m++)
        {
            double angle = -2 * ConstUtility.PI*m*k / N;
            Complex angleComplex = new Complex(Cos(angle), Sin(angle));
            X += (angleComplex*data[2*m]);
        }
        return X;
    }
    
    public static Complex[] Cal_FFT(double[] data)
    {
        int N = data.Length;
        Complex[] result = new Complex[N];//시계열을 복소수화
        for(int i = 0; i < N; i++)
        {
            result[i] = new Complex(data[i], 0);
        }
        return FFT(result);
    }
    public static Complex[] FFT(Complex[] x)
    {
        int N = x.Length;

        //길이가 1
        if (x.Length == 1) return new Complex[] { x[0] };

        //짝, 홀 분할
        Complex[] even = new Complex[N / 2];
        Complex[] odd = new Complex[N / 2];
        for (int m = 0; m < N / 2; m++)
        {
            even[m] = x[2 * m];
            odd[m] = x[2 * m + 1];
        }

        // 재귀 호출
        Complex[] E = FFT(even);
        Complex[] O = FFT(odd);

        //버터플라이
        Complex[] result = new Complex[N];
        for (int k = 0; k < N / 2; k++)
        {
            double angle = -2 * ConstUtility.PI * k / N;
            Complex wk = new Complex(Cos(angle), Sin(angle));
            Complex t = wk * O[k];

            result[k] = E[k] +t;
            result[k + N / 2] = E[k]-t;
        }
        return result;
    }
    /// <summary>
    /// 반복 FFT
    /// </summary>
    /// <param name="data"></param>
    /// <returns></returns>
    public static Complex[] FFT_Iterative(double[] data)
    {
        int N = data.Length;
        Complex[] result = new Complex[N];

        //비트 반전 순서로 배치
        for(int idx = 0; idx < N; idx++)
        {
            result[BitReverse(idx, N)] = new Complex(data[idx],0);
        }

        //버터플라이
        for (int size = 2; size <= N; size *= 2)//2^n
        {
            for (int start = 0; start < N; start += size)//Size 간격
            {
                for (int k = 0; k < size / 2; k++)
                {
                    double angle = -2 * ConstUtility.PI * k / size;
                    Complex wk = new Complex(Cos(angle), Sin(angle));

                    int iEven = start + k;//앞 절반
                    int iOdd = start + k+size/2;//뒤 절반

                    //옛값 저장
                    Complex t = wk * result[iOdd];//홀수
                    Complex u = result[iEven];//짝수

                    //갱신
                    result[iEven] = u + t;
                    result[iOdd] = u - t;
                }
            }
        }
        return result;
    }
    /// <summary>
    /// 비트 반전
    /// </summary>
    /// <param name="idx"></param>
    /// <param name="N"></param>
    /// <returns></returns>
    public static int BitReverse(int idx, int N)
    {
        int bits = 0;
        int temp = N;

        //비트 개수
        while (temp > 1)
        {
            bits++;
            temp >>= 1;
        }

        //비트 뒤집기
        int result = 0;
        for(int i = 0; i < bits; i++)
        {
            if ((idx & (1 << i)) != 0)
            {
                result |= 1<<(bits-i-1);
            }
        }
        return result;
    }
    #endregion

    #region 뉴턴랩슨 테스트
    public static double WrapToPi(double x)
    {
        double n = Round(x / ConstUtility.TWO_PI, 0);   // half-to-even
        return x - n * ConstUtility.TWO_PI;
    }
    #endregion
}