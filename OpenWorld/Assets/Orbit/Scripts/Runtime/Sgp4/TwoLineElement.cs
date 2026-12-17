using System;
using System.Globalization;

/// <summary>
/// TLE(Two-Line Element, 두 줄 궤도요소) 한 건. 고정 칸 형식을 해석해 SGP4 입력 단위로 바꿔 둔다.
/// 근거: docs/m7-answer-key.md 2.1절. 단위 변환은 Vallado 외(2006) C++ twoline2rv 와 같다.
///  - 각도: 도 → 라디안, 평균운동: rev/day → rad/min
///  - B*: 가정 소수점 지수 표기 (예: "28098-4" = 0.28098 × 10⁻⁴), 단위 1/지구 반지름
///  - 기점: 연도 두 자리(57 미만이면 2000년대) + 연중 일수. 율리우스일은 두 부분으로 나눠 둔다
/// 숫자 문자열 → double 변환만 .NET 의 double.Parse 를 쓴다(수학 함수가 아니라 입력 해석).
/// </summary>
public sealed class TwoLineElement
{
    const double DegToRad = ConstUtility.PI / 180.0;
    const double MinutesPerDay = 1440.0;

    public string Name { get; private set; }
    public int SatelliteNumber { get; private set; }

    /// <summary>1행·2행의 체크섬이 맞는지</summary>
    public bool Line1ChecksumOk { get; private set; }
    public bool Line2ChecksumOk { get; private set; }

    /// <summary>기점 연도(네 자리)와 연중 일수 (1월 1일 0시 = 1.0)</summary>
    public int EpochYear { get; private set; }
    public double EpochDayOfYear { get; private set; }

    /// <summary>기점 율리우스일 = EpochJulianDayBase + EpochDayOfYear. Base 는 그 해 1월 0일 0시(…​.5)</summary>
    public double EpochJulianDayBase { get; private set; }
    public double EpochJulianDay => EpochJulianDayBase + EpochDayOfYear;

    /// <summary>ṅ/2 [rad/min²], n̈/6 [rad/min³]. 저궤도 SGP4 는 쓰지 않는다</summary>
    public double MeanMotionDot { get; private set; }
    public double MeanMotionDdot { get; private set; }

    /// <summary>B* [1/지구 반지름]</summary>
    public double Bstar { get; private set; }

    /// <summary>경사각 i, 승교점 적경 Ω, 근지점 인수 ω, 평균 근점 이각 M [rad]</summary>
    public double Inclination { get; private set; }
    public double RightAscension { get; private set; }
    public double ArgumentOfPerigee { get; private set; }
    public double MeanAnomaly { get; private set; }

    /// <summary>이심률 e</summary>
    public double Eccentricity { get; private set; }

    /// <summary>Kozai 평균운동 n₀ [rad/min]</summary>
    public double MeanMotion { get; private set; }

    /// <summary>TLE 원문의 평균운동 [rev/day]</summary>
    public double MeanMotionRevPerDay { get; private set; }

    /// <summary>
    /// 두 줄(이름 줄은 선택)을 해석한다. 칸 수가 모자라면 ArgumentException.
    /// 체크섬이 틀려도 예외를 내지 않고 Line1ChecksumOk·Line2ChecksumOk 로 알린다.
    /// </summary>
    public static TwoLineElement Parse(string name, string line1, string line2)
    {
        if (line1 == null || line2 == null) throw new ArgumentNullException("line1/line2");
        if (line1.Length < 69 || line2.Length < 69) throw new ArgumentException("TLE 행은 69칸 이상이어야 한다");
        if (line1[0] != '1' || line2[0] != '2') throw new ArgumentException("TLE 행 번호가 1, 2 가 아니다");

        var tle = new TwoLineElement();
        tle.Name = name == null ? "" : name.Trim();
        tle.SatelliteNumber = ParseInt(line1.Substring(2, 5));
        tle.Line1ChecksumOk = ChecksumOk(line1);
        tle.Line2ChecksumOk = ChecksumOk(line2);

        // ── 1행 ──
        int twoDigitYear = ParseInt(line1.Substring(18, 2));
        tle.EpochYear = twoDigitYear < 57 ? twoDigitYear + 2000 : twoDigitYear + 1900;
        tle.EpochDayOfYear = ParseDouble(line1.Substring(20, 12));
        tle.EpochJulianDayBase = JulianDayAtMidnight(tle.EpochYear, 1, 0);

        // twoline2rv 와 같은 환산: ṅ/2 [rev/day²] → rad/min², n̈/6 [rev/day³] → rad/min³
        double xpdotp = MinutesPerDay / (2.0 * ConstUtility.PI);     // rev/day → rad/min 의 분모
        tle.MeanMotionDot = ParseDouble(line1.Substring(33, 10)) / (xpdotp * MinutesPerDay);
        tle.MeanMotionDdot = ParseImpliedExponent(line1.Substring(44, 8)) / (xpdotp * MinutesPerDay * MinutesPerDay);
        tle.Bstar = ParseImpliedExponent(line1.Substring(53, 8));

        // ── 2행 ──
        tle.Inclination = ParseDouble(line2.Substring(8, 8)) * DegToRad;
        tle.RightAscension = ParseDouble(line2.Substring(17, 8)) * DegToRad;
        tle.Eccentricity = ParseDouble("0." + line2.Substring(26, 7).Trim());
        tle.ArgumentOfPerigee = ParseDouble(line2.Substring(34, 8)) * DegToRad;
        tle.MeanAnomaly = ParseDouble(line2.Substring(43, 8)) * DegToRad;
        tle.MeanMotionRevPerDay = ParseDouble(line2.Substring(52, 11));
        tle.MeanMotion = tle.MeanMotionRevPerDay / xpdotp;
        return tle;
    }

    /// <summary>69번째 칸 = (1~68칸의 숫자 합 + '-' 개수) mod 10</summary>
    public static bool ChecksumOk(string line)
    {
        if (line == null || line.Length < 69) return false;
        int sum = 0;
        for (int k = 0; k < 68; k++)
        {
            char c = line[k];
            if (c >= '0' && c <= '9') sum += c - '0';
            else if (c == '-') sum += 1;
        }
        char last = line[68];
        if (last < '0' || last > '9') return false;
        return sum % 10 == last - '0';
    }

    /// <summary>
    /// 가정 소수점 지수 표기: "±ddddd±e" = ±0.ddddd × 10^(±e).
    /// C++ twoline2rv 처럼 가수(0.ddddd)와 10의 거듭제곱을 따로 만든 뒤 곱한다.
    /// </summary>
    public static double ParseImpliedExponent(string field)
    {
        string f = field.Trim();
        if (f.Length == 0) return 0.0;
        double sign = 1.0;
        if (f[0] == '-') { sign = -1.0; f = f.Substring(1); }
        else if (f[0] == '+') { f = f.Substring(1); }
        if (f.Length < 3) throw new ArgumentException("지수 표기 칸이 너무 짧다: " + field);
        string mantissa = f.Substring(0, f.Length - 2);
        int exponent = ParseInt(f.Substring(f.Length - 2));
        double value = ParseDouble("0." + mantissa.Trim());
        return sign * value * MathUtility.Pow(10.0, (long)exponent);
    }

    /// <summary>C++ jday 와 같은 식으로 year-mon-day 0시의 율리우스일 (1900~2100 년)</summary>
    public static double JulianDayAtMidnight(int year, int month, int day)
    {
        // jday: 367y − ⌊7(y + ⌊(m+9)/12⌋)/4⌋ + ⌊275m/9⌋ + d + 1721013.5
        double y = year;
        double m = month;
        return 367.0 * y
             - MathUtility.Floor((7.0 * (y + MathUtility.Floor((m + 9.0) / 12.0))) * 0.25)
             + MathUtility.Floor(275.0 * m / 9.0)
             + day + 1721013.5;
    }

    static int ParseInt(string s)
    {
        string t = s.Trim();
        if (t.Length == 0) return 0;
        return int.Parse(t, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture);
    }

    static double ParseDouble(string s)
    {
        string t = s.Trim();
        if (t.Length == 0) return 0.0;
        return double.Parse(t, NumberStyles.Float, CultureInfo.InvariantCulture);
    }
}
