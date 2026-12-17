// 자동 생성 파일 — 손으로 고치지 말 것.
// 생성: python docs/reference/m7_reference.py --cs <이 파일 경로>
// 근거: docs/m7-answer-key.md 표 1·2 (Python decimal 45자리 계산, 17 유효숫자로 반올림)
// SGP4 전파 결과의 기준(공식 C++ 출력)은 여기 옮기지 않는다. 시험이 docs/reference/m7/vallado2006/*.e 를 직접 읽는다.
public static class M7ReferenceData
{
    /// <summary>표 1 의 한 줄. 각도는 rad, 평균운동은 rad/min, ṅ/2 는 rad/min², n̈/6 은 rad/min³</summary>
    public sealed class TleCase
    {
        public int Number; public string Kind;
        public double EpochJulianDay, Bstar, NdotRadPerMin2, NddotRadPerMin3, Inclination, RightAscension, Eccentricity, ArgumentOfPerigee, MeanAnomaly, MeanMotionKozai;
        public double NoUnkozai, SemiMajorAxisKm, PerigeeAltitudeKm, PeriodMinutes, SFourKm;
        public bool IsSimplified, SFourAdjusted, LowEccentricity;
    }

    public static readonly TleCase[] Cases =
    {
        new TleCase { Number = 5, Kind = "검증", EpochJulianDay = 2.4517232849506200e+6, Bstar = 2.8098000000000000e-5, NdotRadPerMin2 = 6.9691966659495799e-13, NddotRadPerMin3 = 0.0,
            Inclination = 5.9809291873192085e-1, RightAscension = 6.0863854713832099e+0, Eccentricity = 1.8596670000000000e-1, ArgumentOfPerigee = 5.7904160274885154e+0, MeanAnomaly = 3.3730931255743211e-1, MeanMotionKozai = 4.7229445440778570e-2,
            NoUnkozai = 4.7206301559175286e-2, SemiMajorAxisKm = 8.6353558322803294e+3, PerigeeAltitudeKm = 6.5133220482540310e+2, PeriodMinutes = 1.3310056284124107e+2, SFourKm = 7.8000000000000000e+1,
            IsSimplified = false, SFourAdjusted = false, LowEccentricity = false },
        new TleCase { Number = 6251, Kind = "검증", EpochJulianDay = 2.4539123241201400e+6, Bstar = 1.2808000000000000e-4, NdotRadPerMin2 = 2.6922309729113921e-10, NddotRadPerMin3 = 0.0,
            Inclination = 1.0133015117936159e+0, RightAscension = 9.4321956100903556e-1, Eccentricity = 3.0035000000000000e-3, ArgumentOfPerigee = 2.4287443365392452e+0, MeanAnomaly = 3.8604134873406659e+0, MeanMotionKozai = 6.7910206660362774e-2,
            NoUnkozai = 6.7918036993351043e-2, SemiMajorAxisKm = 6.7757411335548092e+3, PerigeeAltitudeKm = 3.7725519506017737e+2, PeriodMinutes = 9.2511291334799474e+1, SFourKm = 7.8000000000000000e+1,
            IsSimplified = false, SFourAdjusted = false, LowEccentricity = false },
        new TleCase { Number = 22312, Kind = "검증", EpochJulianDay = 2.4538299623591200e+6, Bstar = 4.9949000000000000e-4, NdotRadPerMin2 = 3.0300854766337449e-6, NddotRadPerMin3 = 1.7231086249434758e-14,
            Inclination = 1.0846976955049479e+0, RightAscension = 1.3521030808615031e+0, Eccentricity = 3.0872300000000000e-2, ArgumentOfPerigee = 4.6761367464915156e+0, MeanAnomaly = 1.5487912155857521e+0, MeanMotionKozai = 6.9627490216606807e-2,
            NoUnkozai = 6.9645394194260128e-2, SemiMajorAxisKm = 6.6632374250302309e+3, PerigeeAltitudeKm = 7.9392960273470076e+1, PeriodMinutes = 9.0216810169155729e+1, SFourKm = 2.0000000000000000e+1,
            IsSimplified = true, SFourAdjusted = true, LowEccentricity = false },
        new TleCase { Number = 28057, Kind = "검증", EpochJulianDay = 2.4539132861583300e+6, Bstar = 3.5940000000000000e-5, NdotRadPerMin2 = 1.8180513041607600e-12, NddotRadPerMin3 = 0.0,
            Inclination = 1.7178979121407347e+0, RightAscension = 4.3231124893491266e+0, Eccentricity = 8.8400000000000000e-5, ArgumentOfPerigee = 1.5393175684059269e+0, MeanAnomaly = 4.7461122321917243e+0, MeanMotionKozai = 6.2634547090516410e-2,
            NoUnkozai = 6.2672398620914573e-2, SemiMajorAxisKm = 7.1487374082870740e+3, PerigeeAltitudeKm = 7.6997045990018141e+2, PeriodMinutes = 1.0025442532022076e+2, SFourKm = 7.8000000000000000e+1,
            IsSimplified = false, SFourAdjusted = false, LowEccentricity = true },
        new TleCase { Number = 28350, Kind = "검증", EpochJulianDay = 2.4539027178866600e+6, Bstar = 1.8678000000000000e-4, NdotRadPerMin2 = 4.8949492081090940e-7, NddotRadPerMin3 = 1.6048300788707023e-14,
            Inclination = 1.1344238712235184e+0, RightAscension = 6.0320847876951623e+0, Eccentricity = 2.4870000000000000e-3, ArgumentOfPerigee = 4.5510821602568699e+0, MeanAnomaly = 1.7446136670010119e+0, MeanMotionKozai = 7.1901313500052197e-2,
            NoUnkozai = 7.1927219855074196e-2, SemiMajorAxisKm = 6.5215581761661387e+3, PerigeeAltitudeKm = 1.2720406098201347e+2, PeriodMinutes = 8.7354763882707351e+1, SFourKm = 4.9204060982013470e+1,
            IsSimplified = true, SFourAdjusted = true, LowEccentricity = false },
        new TleCase { Number = 28872, Kind = "검증", EpochJulianDay = 2.4537035201266100e+6, Bstar = 2.4476000000000000e-4, NdotRadPerMin2 = 7.8760045984474345e-7, NddotRadPerMin3 = 0.0,
            Inclination = 1.6837819612520015e+0, RightAscension = 2.7575957835415128e+0, Eccentricity = 3.0395500000000000e-2, ArgumentOfPerigee = 4.2594620768581454e+0, MeanAnomaly = 1.9312469599045215e+0, MeanMotionKozai = 7.1820994146007119e-2,
            NoUnkozai = 7.1874628242775599e-2, SemiMajorAxisKm = 6.5247390616801779e+3, PerigeeAltitudeKm = -5.1718644469121906e+1, PeriodMinutes = 8.7418682514175426e+1, SFourKm = 2.0000000000000000e+1,
            IsSimplified = true, SFourAdjusted = true, LowEccentricity = false },
        new TleCase { Number = 29141, Kind = "검증", EpochJulianDay = 2.4539057678384500e+6, Bstar = 1.3519000000000000e-1, NdotRadPerMin2 = 3.0300854766337449e-6, NddotRadPerMin3 = 0.0,
            Inclination = 1.4386539584679019e+0, RightAscension = 4.7732695553527561e+0, Eccentricity = 1.5848000000000000e-3, ArgumentOfPerigee = 4.8382691073555289e+0, MeanAnomaly = 1.4645633712137578e+0, MeanMotionKozai = 6.9522706887869143e-2,
            NoUnkozai = 6.9571632194281064e-2, SemiMajorAxisKm = 6.6679463070340778e+3, PerigeeAltitudeKm = 2.7924394572669020e+2, PeriodMinutes = 9.0312460826469982e+1, SFourKm = 7.8000000000000000e+1,
            IsSimplified = false, SFourAdjusted = false, LowEccentricity = false },
        new TleCase { Number = 29238, Kind = "검증", EpochJulianDay = 2.4539127873201000e+6, Bstar = 1.3334000000000000e-3, NdotRadPerMin2 = 2.3219121027668869e-8, NddotRadPerMin3 = 2.2774038501078594e-14,
            Inclination = 8.9988303568201636e-1, RightAscension = 3.7313446438264332e+0, Eccentricity = 2.0257900000000000e-2, ArgumentOfPerigee = 1.6624313485123549e+0, MeanAnomaly = 4.6757545193853289e+0, MeanMotionKozai = 6.8671019592317855e-2,
            NoUnkozai = 6.8663016022026564e-2, SemiMajorAxisKm = 6.7266418509462281e+3, PerigeeAltitudeKm = 2.1223921299394451e+2, PeriodMinutes = 9.1507563622955177e+1, SFourKm = 7.8000000000000000e+1,
            IsSimplified = true, SFourAdjusted = false, LowEccentricity = false },
        new TleCase { Number = 88888, Kind = "검증", EpochJulianDay = 2.4445144870846500e+6, Bstar = 6.6816000000000000e-5, NdotRadPerMin2 = 2.2148107004387765e-9, NddotRadPerMin3 = 2.9130905387501807e-13,
            Inclination = 1.2713589136764895e+0, RightAscension = 2.0240391349160521e+0, Eccentricity = 8.6731000000000000e-3, ArgumentOfPerigee = 9.1976757184998776e-1, MeanAnomaly = 1.9298349885396581e+0, MeanMotionKozai = 7.0067312620877371e-2,
            NoUnkozai = 7.0106155666528895e-2, SemiMajorAxisKm = 6.6340099775592978e+3, PerigeeAltitudeKm = 1.9833754562292828e+2, PeriodMinutes = 8.9623874643284664e+1, SFourKm = 7.8000000000000000e+1,
            IsSimplified = true, SFourAdjusted = false, LowEccentricity = false },
        new TleCase { Number = 25544, Kind = "ISS", EpochJulianDay = 2.4613918852183200e+6, Bstar = 9.3226000000000000e-5, NdotRadPerMin2 = 1.4701974879646679e-10, NddotRadPerMin3 = 0.0,
            Inclination = 9.0113618208494829e-1, RightAscension = 1.9790270935071183e+0, Eccentricity = 6.9570000000000000e-4, ArgumentOfPerigee = 2.4093868898053761e+0, MeanAnomaly = 3.8764565538249977e+0, MeanMotionKozai = 6.7627463147006767e-2,
            NoUnkozai = 6.7619922304961939e-2, SemiMajorAxisKm = 6.7956412514566244e+3, PerigeeAltitudeKm = 4.1277852383798602e+2, PeriodMinutes = 9.2919144136882975e+1, SFourKm = 7.8000000000000000e+1,
            IsSimplified = false, SFourAdjusted = false, LowEccentricity = false },
    };

    // 표 2. GMST (IAU 1982)
    public const double ErfaGmstJd1 = 2400000.5, ErfaGmstJd2 = 53736.0;
    public const double ErfaGmstExpected = 1.754174981860675096;   // ERFA t_gmst82 기대값 (liberfa/erfa 1a8044c)
    public const double ErfaGmstDecimal = 1.7541749818606751e+0;
    public const double IssGmstDecimal = 3.9216801872688579e+0;   // ISS 기점, UT1 = UTC
}
