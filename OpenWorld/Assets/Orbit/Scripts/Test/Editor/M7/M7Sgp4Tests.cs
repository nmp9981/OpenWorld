using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// M7 TLE/SGP4 저궤도 전파 검증. 기준값·허용오차는 docs/m7-answer-key.md 5장을 따른다.
///  - 입력 쪽(TLE 해석·초기화·GMST): M7ReferenceData (decimal 45자리, 자동 생성)
///  - 전파 결과: Vallado 외(2006) 공식 C++ 출력 docs/reference/m7/vallado2006/*.e 를 직접 읽는다
/// 테스트마다 판정 줄을 보고서에 남기고, 판정 줄이 하나라도 FAIL 이면 그 테스트도 실패한다.
/// 결과 파일: docs/results/M7_<시각>.md, .csv
/// System.Math 는 기준값 쪽 계산(비교용 제곱근·절댓값)에만 쓴다 (Q-02).
/// </summary>
[TestFixture]
public class M7Sgp4Tests
{
    // ── 판정 기준 (정답지 5장, Q-83 확정) ──
    const double TolFieldRel = 1e-15;          // M7-01 ②
    const double TolEpochDay = 1e-8;           // M7-02
    const double TolInitRel = 1e-13;           // M7-03
    const double TolPosKm = 1e-6;              // M7-04 위치
    const double TolVelKmS = 1e-8;             // M7-04 속도
    const double TolGmstRad = 1e-12;           // M7-06
    const double TolRoundTripRel = 1e-12;      // M7-07 ①
    const double TolNormRel = 1e-15;           // M7-07 ②
    const double TolVelocityDiffRel = 1e-6;    // M7-07 ③
    const double DiffStepSec = 1.0;            // M7-07 ③ 중심차분 간격

    /// <summary>저궤도 검증 사례 (정답지 1.3절)</summary>
    static readonly int[] LeoCases = { 5, 6251, 22312, 28057, 28350, 28872, 29141, 29238, 88888 };
    /// <summary>추락 사례와 오류가 나야 하는 시각 [min] (정답지 표 3)</summary>
    static readonly int[] DecayCases = { 22312, 28350, 28872, 29141 };
    static readonly double[] DecayErrorMinutes = { 494.2028672, 1560.0, 55.0, 440.0 };
    const int DeepSpaceCase = 4632;
    const int ExpectedRowCount = 158;

    VerificationReport report;
    string referenceDir;
    readonly Dictionary<int, string[]> tleLines = new Dictionary<int, string[]>();
    readonly Dictionary<int, TwoLineElement> tles = new Dictionary<int, TwoLineElement>();
    readonly Dictionary<int, List<double[]>> official = new Dictionary<int, List<double[]>>();
    const int IssNumber = 25544;

    [OneTimeSetUp]
    public void SetUp()
    {
        report = new VerificationReport("M7", "TLE/SGP4 저궤도 전파와 실제 위성 비교");
        report.AddRunInfo("SGP4 상수", "WGS-72: μ = 398600.8 km³/s², Rₑ = 6378.135 km, J2 = 0.001082616, J3 = −0.00000253881, J4 = −0.00000165597. 운용 모드 a (저궤도에서는 무관)");
        report.AddRunInfo("기준 자료", "Vallado, Crawford, Hujsak, Kelso (2006) AIAA 2006-6753 공식 C++ 출력. docs/reference/m7/vallado2006 (SHA-256 은 같은 폴더의 README)");
        report.AddRunInfo("ISS TLE", "CelesTrak GP, 2026-12-17 17:41:07 UTC 받음, 기점 26351.38521832 (docs/reference/m7/iss_25544.tle)");
        report.AddRunInfo("기준값", "docs/m7-answer-key.md, Assets/Orbit/Scripts/Test/Editor/M7/M7ReferenceData.cs (자동 생성)");

        string projectDir = Directory.GetParent(Application.dataPath).FullName;
        referenceDir = Path.Combine(projectDir, "docs", "reference", "m7");
        LoadTles();
        LoadOfficialOutputs();
    }

    [OneTimeTearDown]
    public void TearDown()
    {
        string path = report.Write();
        Debug.Log("M7 결과 파일: " + path);
    }

    void LoadTles()
    {
        string[] all = File.ReadAllLines(Path.Combine(referenceDir, "vallado2006", "SGP4-VER.TLE"));
        List<string> lines = new List<string>();
        for (int i = 0; i < all.Length; i++)
            if (!all[i].StartsWith("#")) lines.Add(all[i]);
        for (int i = 0; i + 1 < lines.Count; i++)
        {
            if (!lines[i].StartsWith("1 ") || !lines[i + 1].StartsWith("2 ")) continue;
            TwoLineElement t = TwoLineElement.Parse("", lines[i], lines[i + 1]);
            tles[t.SatelliteNumber] = t;
            tleLines[t.SatelliteNumber] = new[] { lines[i], lines[i + 1] };
        }
        string[] iss = File.ReadAllLines(Path.Combine(referenceDir, "iss_25544.tle"));
        tles[IssNumber] = TwoLineElement.Parse(iss[0], iss[1], iss[2]);
        tleLines[IssNumber] = new[] { iss[1], iss[2] };
    }

    /// <summary>.e 파일의 EphemerisTimePosVel 행: 시각[s], x, y, z [km], ẋ, ẏ, ż [km/s]</summary>
    void LoadOfficialOutputs()
    {
        for (int c = 0; c < LeoCases.Length; c++)
        {
            int n = LeoCases[c];
            string path = Path.Combine(referenceDir, "vallado2006", n.ToString("D5") + ".e");
            List<double[]> rows = new List<double[]>();
            bool inTable = false;
            foreach (string line in File.ReadAllLines(path))
            {
                if (line.StartsWith("EphemerisTimePosVel")) { inTable = true; continue; }
                if (!inTable) continue;
                string[] p = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (p.Length != 7) continue;
                double[] row = new double[7];
                for (int k = 0; k < 7; k++) row[k] = double.Parse(p[k], CultureInfo.InvariantCulture);
                rows.Add(row);
            }
            official[n] = rows;
        }
    }

    // ───────────────────────── M7-01 ─────────────────────────
    [Test]
    public void M7_01_TleParsing()
    {
        int start = report.Rows.Count;

        // ① 체크섬: 10개 TLE 의 20행 모두 참, 한 글자 바꾼 행은 거짓
        int ok = 0, total = 0;
        foreach (M7ReferenceData.TleCase rc in M7ReferenceData.Cases)
        {
            TwoLineElement t = tles[rc.Number];
            total += 2;
            if (t.Line1ChecksumOk) ok++;
            if (t.Line2ChecksumOk) ok++;
        }
        report.Add("M7-01", "① 체크섬 (10개 TLE, 20행)", "기준", "모두 참", ok + "/" + total + " 참", "모두 참", ok == total);

        string original = tleLines[88888][0];
        char[] chars = original.ToCharArray();
        chars[20] = chars[20] == '9' ? '8' : (char)(chars[20] + 1);   // 기점 연도 다음 자리 숫자 하나를 바꾼다
        string corrupted = new string(chars);
        bool corruptedOk = TwoLineElement.ChecksumOk(corrupted);
        report.Add("M7-01", "① 한 글자 바꾼 88888 1행의 체크섬", "성질", "거짓", corruptedOk ? "참" : "거짓", "거짓", !corruptedOk);

        // ② 필드: 단위 변환까지 마친 값 (rad, rad/min, 1/Rₑ)
        foreach (M7ReferenceData.TleCase rc in M7ReferenceData.Cases)
        {
            TwoLineElement t = tles[rc.Number];
            double worst = 0.0;
            string worstName = "";
            CheckField("B*", t.Bstar, rc.Bstar, ref worst, ref worstName);
            CheckField("ṅ/2", t.MeanMotionDot, rc.NdotRadPerMin2, ref worst, ref worstName);
            CheckField("n̈/6", t.MeanMotionDdot, rc.NddotRadPerMin3, ref worst, ref worstName);
            CheckField("i", t.Inclination, rc.Inclination, ref worst, ref worstName);
            CheckField("Ω", t.RightAscension, rc.RightAscension, ref worst, ref worstName);
            CheckField("e", t.Eccentricity, rc.Eccentricity, ref worst, ref worstName);
            CheckField("ω", t.ArgumentOfPerigee, rc.ArgumentOfPerigee, ref worst, ref worstName);
            CheckField("M", t.MeanAnomaly, rc.MeanAnomaly, ref worst, ref worstName);
            CheckField("n₀", t.MeanMotion, rc.MeanMotionKozai, ref worst, ref worstName);
            report.Add("M7-01", "② " + Label(rc) + " 필드 9개 최대 상대오차 (" + worstName + ")", "기준", "표 1 (decimal)",
                       Sci(worst), Sci(TolFieldRel), worst <= TolFieldRel);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M7-02 ─────────────────────────
    [Test]
    public void M7_02_EpochJulianDay()
    {
        int start = report.Rows.Count;
        foreach (M7ReferenceData.TleCase rc in M7ReferenceData.Cases)
        {
            TwoLineElement t = tles[rc.Number];
            double diff = Math.Abs(t.EpochJulianDay - rc.EpochJulianDay);
            report.Add("M7-02", Label(rc) + " 기점 JD = " + Fix(t.EpochJulianDay, 8), "기준", "표 1 " + Fix(rc.EpochJulianDay, 8),
                       Sci(diff) + " 일", Sci(TolEpochDay) + " 일", diff <= TolEpochDay);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M7-03 ─────────────────────────
    [Test]
    public void M7_03_Initialization()
    {
        int start = report.Rows.Count;
        foreach (M7ReferenceData.TleCase rc in M7ReferenceData.Cases)
        {
            Sgp4Propagator p = new Sgp4Propagator(tles[rc.Number]);
            double worst = 0.0;
            string worstName = "";
            CheckField("n₀″", p.NoUnkozai, rc.NoUnkozai, ref worst, ref worstName);
            CheckField("a₀″", p.SemiMajorAxisKm, rc.SemiMajorAxisKm, ref worst, ref worstName);
            CheckField("근지점 고도", p.PerigeeAltitudeKm, rc.PerigeeAltitudeKm, ref worst, ref worstName);
            CheckField("주기", p.PeriodMinutes, rc.PeriodMinutes, ref worst, ref worstName);
            report.Add("M7-03", Label(rc) + " n₀″·a₀″·근지점·주기 최대 상대오차 (" + worstName + ")", "기준", "표 1 (decimal)",
                       Sci(worst), Sci(TolInitRel), worst <= TolInitRel);

            bool flagsMatch = p.IsSimplified == rc.IsSimplified && p.SFourAdjusted == rc.SFourAdjusted
                              && p.LowEccentricity == rc.LowEccentricity;
            string measured = "단순 항력 " + YesNo(p.IsSimplified) + ", s 조정 " + YesNo(p.SFourAdjusted)
                              + (p.SFourAdjusted ? " (" + Num(p.SFourKm, 6) + " km)" : "") + ", e ≤ 1e-4 " + YesNo(p.LowEccentricity);
            string expected = "단순 항력 " + YesNo(rc.IsSimplified) + ", s 조정 " + YesNo(rc.SFourAdjusted) + ", e ≤ 1e-4 " + YesNo(rc.LowEccentricity);
            report.Add("M7-03", Label(rc) + " 분기 3종", "기준", expected, measured, "일치", flagsMatch);
        }
        AssertRowsPass(start);
    }

    // ───────────────────────── M7-04 ─────────────────────────
    [Test]
    public void M7_04_Sgp4AgainstOfficialOutput()
    {
        int start = report.Rows.Count;
        int rowsTotal = 0;
        double worstR = 0.0, worstV = 0.0;
        for (int c = 0; c < LeoCases.Length; c++)
        {
            int n = LeoCases[c];
            Sgp4Propagator p = new Sgp4Propagator(tles[n]);
            List<double[]> rows = official[n];
            double maxR = 0.0, maxV = 0.0;
            int errors = 0;
            for (int k = 0; k < rows.Count; k++)
            {
                double[] row = rows[k];
                Sgp4State s = p.Propagate(row[0] / 60.0);
                if (s.Error != Sgp4Error.None) errors++;
                double dr = Distance(s.Position, row[1], row[2], row[3]);
                double dv = Distance(s.Velocity, row[4], row[5], row[6]);
                if (dr > maxR) maxR = dr;
                if (dv > maxV) maxV = dv;
            }
            rowsTotal += rows.Count;
            if (maxR > worstR) worstR = maxR;
            if (maxV > worstV) worstV = maxV;
            string label = n.ToString("D5") + " (" + rows.Count + "행, " + Num(rows[rows.Count - 1][0] / 60.0, 10) + " min 까지)";
            report.Add("M7-04", label + " 위치 max|Δr|" + (errors > 0 ? ", 오류 " + errors + "행" : ""), "기준", "공식 C++ 출력",
                       Sci(maxR) + " km", Sci(TolPosKm) + " km", errors == 0 && maxR <= TolPosKm);
            report.Add("M7-04", label + " 속도 max|Δv|", "기준", "공식 C++ 출력",
                       Sci(maxV) + " km/s", Sci(TolVelKmS) + " km/s", errors == 0 && maxV <= TolVelKmS);
        }
        report.Add("M7-04", "대조한 행 수", "기준", "정답지 1.3절 " + ExpectedRowCount + "행", rowsTotal + "행", "같음", rowsTotal == ExpectedRowCount);
        report.AddObservation("M7-04 전체 최댓값: 위치 " + Sci(worstR) + " km, 속도 " + Sci(worstV)
                              + " km/s. 공식 출력의 인쇄 반올림 상한(벡터 크기)은 위치 8.7e-09 km, 속도 8.7e-10 km/s 다.");
        AssertRowsPass(start);
    }

    // ───────────────────────── M7-05 ─────────────────────────
    [Test]
    public void M7_05_ErrorHandling()
    {
        int start = report.Rows.Count;
        string codes = "";
        for (int c = 0; c < DecayCases.Length; c++)
        {
            int n = DecayCases[c];
            Sgp4Propagator p = new Sgp4Propagator(tles[n]);
            List<double[]> rows = official[n];
            double lastMinutes = rows[rows.Count - 1][0] / 60.0;
            Sgp4Error before = p.Propagate(lastMinutes).Error;
            Sgp4Error at = p.Propagate(DecayErrorMinutes[c]).Error;
            report.Add("M7-05", "① " + n.ToString("D5") + " 마지막 출력 " + Num(lastMinutes, 10) + " min 은 정상, " + Num(DecayErrorMinutes[c], 10) + " min 은 오류",
                       "성질", "표 3", before + " → " + at, "None → 오류", before == Sgp4Error.None && at != Sgp4Error.None);
            codes += (c > 0 ? ", " : "") + n.ToString("D5") + " = " + (int)at + " (" + at + ")";
        }
        report.AddObservation("O-4 추락 사례의 오류 번호: " + codes + ". 1 = 평균 이심률 범위 밖, 6 = 지표 아래(추락). 공식 출력에는 번호가 없어 판정하지 않는다.");

        Sgp4Propagator deep = new Sgp4Propagator(tles[DeepSpaceCase]);
        Sgp4Error deepRun = deep.Propagate(0.0).Error;
        bool deepOk = deep.InitError == Sgp4Error.DeepSpaceNotSupported && deepRun == Sgp4Error.DeepSpaceNotSupported;
        report.Add("M7-05", "② 심우주 04632 (주기 " + Fix(deep.PeriodMinutes, 1) + " min) 거절", "성질", "지원하지 않음",
                   "초기화 " + deep.InitError + ", 전파 " + deepRun, "DeepSpaceNotSupported", deepOk);
        AssertRowsPass(start);
    }

    // ───────────────────────── M7-06 ─────────────────────────
    [Test]
    public void M7_06_Gmst()
    {
        int start = report.Rows.Count;
        double erfa = TemeConversion.Gmst82(M7ReferenceData.ErfaGmstJd1, M7ReferenceData.ErfaGmstJd2);
        double d1 = Math.Abs(erfa - M7ReferenceData.ErfaGmstExpected);
        report.Add("M7-06", "GMST(JD 2400000.5 + 53736.0) = " + Rt(erfa), "기준", "ERFA t_gmst82 1.754174981860675096",
                   Sci(d1) + " rad", Sci(TolGmstRad) + " rad", d1 <= TolGmstRad);
        double d2 = Math.Abs(erfa - M7ReferenceData.ErfaGmstDecimal);
        report.Add("M7-06", "같은 입력, decimal 기준", "기준", "표 2 " + Rt(M7ReferenceData.ErfaGmstDecimal),
                   Sci(d2) + " rad", Sci(TolGmstRad) + " rad", d2 <= TolGmstRad);

        TwoLineElement iss = tles[IssNumber];
        double g = TemeConversion.Gmst82(iss.EpochJulianDayBase, iss.EpochDayOfYear);
        double d3 = Math.Abs(g - M7ReferenceData.IssGmstDecimal);
        report.Add("M7-06", "ISS 기점 GMST = " + Rt(g), "기준", "표 2 " + Rt(M7ReferenceData.IssGmstDecimal),
                   Sci(d3) + " rad", Sci(TolGmstRad) + " rad", d3 <= TolGmstRad);
        AssertRowsPass(start);
    }

    // ───────────────────────── M7-07 ─────────────────────────
    [Test]
    public void M7_07_TemeToEarthFixed()
    {
        int start = report.Rows.Count;
        TwoLineElement iss = tles[IssNumber];
        Sgp4Propagator p = new Sgp4Propagator(iss);
        Sgp4State s = p.Propagate(0.0);
        double gmst = TemeConversion.Gmst82(iss.EpochJulianDayBase, iss.EpochDayOfYear);

        // ① 위치 왕복
        Vector3D rPef = TemeConversion.TemeToPefPosition(s.Position, gmst);
        Vector3D back = TemeConversion.PefToTemePosition(rPef, gmst);
        double roundTrip = Distance(back, s.Position.x, s.Position.y, s.Position.z) / Norm(s.Position);
        report.Add("M7-07", "① ISS 기점 위치 TEME → PEF → TEME", "왕복", "원래 값", Sci(roundTrip), Sci(TolRoundTripRel), roundTrip <= TolRoundTripRel);

        // ② 회전은 크기를 바꾸지 않는다
        double normDiff = Math.Abs(Norm(rPef) - Norm(s.Position)) / Norm(s.Position);
        report.Add("M7-07", "② |r_PEF| = |r_TEME|", "성질", "같음", Sci(normDiff), Sci(TolNormRel), normDiff <= TolNormRel);

        // ③ 속도 변환 = 지구 고정 위치의 시간 미분 (중심차분, h = 1 s), Q-84.
        //    SGP4 속도는 자기 위치의 시간 미분과 상대 1e-6 수준으로 달라서(관찰 O-5), 변환 입력에는
        //    TEME 위치의 중심차분을 넣는다. 그러면 양쪽이 같은 위치열에서 나와 변환만 남는다.
        double h = DiffStepSec;
        Vector3D vTemeNumeric = (p.Propagate(h / 60.0).Position - p.Propagate(-h / 60.0).Position) / (2.0 * h);
        Vector3D vPef = TemeConversion.TemeToPefVelocity(s.Position, vTemeNumeric, gmst);
        double hDay = h / 86400.0;
        Vector3D rPlus = EarthFixedAt(p, iss, h, hDay);
        Vector3D rMinus = EarthFixedAt(p, iss, -h, -hDay);
        Vector3D numeric = (rPlus - rMinus) / (2.0 * h);
        double velDiff = Distance(numeric, vPef.x, vPef.y, vPef.z) / Norm(vPef);
        report.Add("M7-07", "③ v_PEF(입력 = TEME 위치 중심차분) vs 지구 고정 위치 중심차분 (h = 1 s)", "성질", "같음",
                   Sci(velDiff), Sci(TolVelocityDiffRel), velDiff <= TolVelocityDiffRel);
        report.AddObservation("M7-07 ③ 남는 차이는 차분 절단오차와 ωₑ 와 GMST 증가율의 차이(상대 약 6.5e-9)다. ISS 기점 |v_PEF| = "
                              + Num(Norm(vPef), 12) + " km/s.");

        // 관찰 O-5: SGP4 속도와 위치 중심차분(h = 0.5 s)의 차이 (판정 없음)
        string o5 = "";
        for (int c = 0; c < LeoCases.Length; c++)
            o5 += LeoCases[c].ToString("D5") + " " + Sci(Sgp4VelocityInconsistency(new Sgp4Propagator(tles[LeoCases[c]]))) + ", ";
        o5 += "ISS " + Sci(Sgp4VelocityInconsistency(p));
        report.AddObservation("O-5 t = 0 에서 |v_SGP4 − 위치 중심차분(h = 0.5 s)| / |v_SGP4|: " + o5
                              + ". SGP4 의 속도는 위치의 정확한 시간 미분이 아니다(원본과 같은 성질, 정답지 M7-07 ③ 수정 절).");
        AssertRowsPass(start);
    }

    static double Sgp4VelocityInconsistency(Sgp4Propagator p)
    {
        const double h = 0.5;
        Sgp4State s = p.Propagate(0.0);
        Vector3D numeric = (p.Propagate(h / 60.0).Position - p.Propagate(-h / 60.0).Position) / (2.0 * h);
        return Distance(numeric, s.Velocity.x, s.Velocity.y, s.Velocity.z) / Norm(s.Velocity);
    }

    static Vector3D EarthFixedAt(Sgp4Propagator p, TwoLineElement tle, double offsetSec, double offsetDay)
    {
        Sgp4State s = p.Propagate(offsetSec / 60.0);
        double g = TemeConversion.Gmst82(tle.EpochJulianDayBase, tle.EpochDayOfYear + offsetDay);
        return TemeConversion.TemeToPefPosition(s.Position, g);
    }

    // ───────────────────────── M7-08 ─────────────────────────
    [Test]
    public void M7_08_Reproducibility()
    {
        int start = report.Rows.Count;
        int mismatches = 0, compared = 0;
        for (int c = 0; c < LeoCases.Length; c++)
        {
            int n = LeoCases[c];
            Sgp4Propagator a = new Sgp4Propagator(tles[n]);
            Sgp4Propagator b = new Sgp4Propagator(tles[n]);
            List<double[]> rows = official[n];
            for (int k = 0; k < rows.Count; k++)
            {
                double t = rows[k][0] / 60.0;
                Sgp4State sa = a.Propagate(t);
                Sgp4State sb = b.Propagate(t);
                compared++;
                if (!SameBits(sa.Position, sb.Position) || !SameBits(sa.Velocity, sb.Velocity) || sa.Error != sb.Error) mismatches++;
            }
        }
        report.Add("M7-08", "같은 TLE 로 두 번 초기화·전파 (" + compared + "행)", "성질", "비트 단위 일치",
                   mismatches + "행 다름", "0행", mismatches == 0);
        AssertRowsPass(start);
    }

    // ───────────────────────── 관찰 O-1·O-2 (판정 없음) ─────────────────────────
    const double ObservationSpanSec = 86400.0;
    const double ObservationIntervalSec = 60.0;
    static readonly double[] ReportHours = { 1, 3, 6, 12, 18, 24 };

    [Test]
    public void M7_O1_Sgp4VsNumericalPropagator()
    {
        TwoLineElement iss = tles[IssNumber];
        Sgp4Propagator sgp4 = new Sgp4Propagator(iss);
        Sgp4Propagator sgp4NoDrag = new Sgp4Propagator(M7Comparison.WithoutDrag(iss.Name, tleLines[IssNumber][0], tleLines[IssNumber][1]));
        Sgp4State s0 = sgp4.Propagate(0.0);
        StateVector initial = new StateVector(s0.Position, s0.Velocity);

        // O-1: 프로젝트 상수(EGM2008 계열, M2 와 같음). O-2: SGP4 와 같은 WGS-72 상수
        M7Comparison.NumericalTrajectory egm = new M7Comparison.NumericalTrajectory(
            new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2), initial, ObservationSpanSec, ObservationIntervalSec);
        M7Comparison.NumericalTrajectory wgs72 = new M7Comparison.NumericalTrajectory(
            new J2Force(Sgp4Propagator.Mu, Sgp4Propagator.RadiusEarthKm, Sgp4Propagator.J2), initial, ObservationSpanSec, ObservationIntervalSec);

        report.AddObservation("O-1 조건: ISS 기점 SGP4 상태(TEME)를 초기값으로 2체 + J2 수치 전파(RK45, 상대 1e-12, 절대 1e-15). TEME 를 관성계로 본다. "
                              + "위치 차 = 수치 − SGP4 를 SGP4 상태 기준 R(반지름)·S(진행)·W(궤도면 수직)로 나눈다. 60 s 간격, 24 시간.");
        report.AddObservation("O-1 장반경: 기점 접촉 장반경 (EGM 상수) " + Fix(M7Comparison.OsculatingSemiMajorAxis(initial, EarthConstants.Mu), 4)
                              + " km, (WGS-72 상수) " + Fix(M7Comparison.OsculatingSemiMajorAxis(initial, Sgp4Propagator.Mu), 4)
                              + " km, SGP4 Brouwer 평균 장반경 a₀″ " + Fix(sgp4.SemiMajorAxisKm, 4) + " km.");

        CompareAndRecord("O-1", "EGM_vs_SGP4", "수치(EGM 상수) − SGP4", egm, sgp4);
        CompareAndRecord("O-2", "WGS72_vs_SGP4", "수치(WGS-72 상수) − SGP4", wgs72, sgp4);
        CompareAndRecord("O-2", "WGS72_vs_SGP4_noDrag", "수치(WGS-72 상수) − SGP4(B* = 0)", wgs72, sgp4NoDrag);
        Assert.Pass("관찰 항목 — 판정 없음");
    }

    void CompareAndRecord(string id, string caseName, string label, M7Comparison.NumericalTrajectory numerical, Sgp4Propagator sgp4)
    {
        double maxNorm = 0.0, maxAtHour = 0.0;
        string atHours = "";
        int reportIndex = 0;
        IList<PropagationSample> samples = numerical.Samples;
        for (int k = 0; k < samples.Count; k++)
        {
            double t = samples[k].Time;
            Sgp4State s = sgp4.Propagate(t / 60.0);
            Vector3D diff = samples[k].State.Position - s.Position;
            Vector3D rsw = M7Comparison.ToRsw(diff, s.Position, s.Velocity);
            double hours = t / 3600.0;
            report.AddSeriesPoint("O1_R", caseName, hours, rsw.x);
            report.AddSeriesPoint("O1_S", caseName, hours, rsw.y);
            report.AddSeriesPoint("O1_W", caseName, hours, rsw.z);
            double norm = Norm(diff);
            if (norm > maxNorm) { maxNorm = norm; maxAtHour = hours; }
            if (reportIndex < ReportHours.Length && Math.Abs(hours - ReportHours[reportIndex]) < 1e-9)
            {
                atHours += (reportIndex > 0 ? "; " : "") + ReportHours[reportIndex] + " h (R " + Fix(rsw.x, 3) + ", S " + Fix(rsw.y, 3) + ", W " + Fix(rsw.z, 3) + ")";
                reportIndex++;
            }
        }
        report.AddObservation(id + " " + label + " [km]: " + atHours + ". 최대 |Δr| " + Fix(maxNorm, 3) + " km (" + Fix(maxAtHour, 2) + " h).");
    }

    // ───────────────────────── 관찰 O-3 (판정 없음) ─────────────────────────
    const double StationLatDeg = 36.0, StationLonDeg = 127.0, PassMaskDeg = 10.0;
    const double PassScanSec = 10.0, PassTolSec = 1e-3;
    const double Ut1MinusUtcBoundSec = 0.9;            // |UT1 − UTC| < 0.9 s (윤초 규칙)
    const double PolarMotionTestArcsec = 0.3;          // 극운동 크기 시험값 (x_p, y_p 의 전형적 크기)

    [Test]
    public void M7_O3_PassPredictionComparison()
    {
        const double Deg = Math.PI / 180.0;
        TwoLineElement iss = tles[IssNumber];
        Sgp4Propagator sgp4 = new Sgp4Propagator(iss);
        Sgp4State s0 = sgp4.Propagate(0.0);
        M7Comparison.NumericalTrajectory egm = new M7Comparison.NumericalTrajectory(
            new J2Force(EarthConstants.Mu, EarthConstants.Radius, EarthConstants.J2), new StateVector(s0.Position, s0.Velocity),
            ObservationSpanSec, ObservationIntervalSec);

        GroundStation station = new GroundStation(new Geodetic(StationLatDeg * Deg, StationLonDeg * Deg, 0.0));
        double mask = PassMaskDeg * Deg;
        M7Comparison.PassPredictor nominal = new M7Comparison.PassPredictor(station, iss, mask, 0.0, 0.0);
        M7Comparison.PassPredictor ut1 = new M7Comparison.PassPredictor(station, iss, mask, Ut1MinusUtcBoundSec, 0.0);
        M7Comparison.PassPredictor polar = new M7Comparison.PassPredictor(station, iss, mask, 0.0, PolarMotionTestArcsec / 3600.0 * Deg);

        // 델리게이트는 같은 탐색 코드에 SGP4 와 수치 궤적을 번갈아 넣기 위해 쓴다
        M7Comparison.PositionAt bySgp4 = t => sgp4.Propagate(t / 60.0).Position;
        M7Comparison.PositionAt byNumerical = t => egm.Position(t);

        List<M7Comparison.Pass> a = nominal.Find(bySgp4, ObservationSpanSec, PassScanSec, PassTolSec);
        List<M7Comparison.Pass> b = nominal.Find(byNumerical, ObservationSpanSec, PassScanSec, PassTolSec);
        List<M7Comparison.Pass> c = ut1.Find(bySgp4, ObservationSpanSec, PassScanSec, PassTolSec);
        List<M7Comparison.Pass> d = polar.Find(bySgp4, ObservationSpanSec, PassScanSec, PassTolSec);

        report.AddObservation("O-3 조건: 지상국 " + StationLatDeg + "°N, " + StationLonDeg + "°E, 높이 0 (WGS84), 최소 고각 " + PassMaskDeg
                              + "°. 기점부터 24 시간. " + PassScanSec + " s 간격으로 훑고 AOS·LOS 는 이분법, TCA(최대 고각)는 황금분할로 " + PassTolSec
                              + " s 까지. 수치 전파는 O-1 의 EGM 상수 궤적. 통과 수: SGP4 " + a.Count + ", 수치 " + b.Count
                              + ", SGP4 + UT1 " + c.Count + ", SGP4 + 극운동 " + d.Count + ".");

        DateTime epochUtc = new DateTime(iss.EpochYear, 1, 1, 0, 0, 0, DateTimeKind.Utc).AddDays(iss.EpochDayOfYear - 1.0);
        int count = Math.Min(Math.Min(a.Count, b.Count), Math.Min(c.Count, d.Count));
        for (int i = 0; i < count; i++)
        {
            M7Comparison.Pass p = a[i];
            report.AddObservation("O-3 통과 " + (i + 1) + ": SGP4 AOS " + Utc(epochUtc, p.Aos) + ", TCA " + Utc(epochUtc, p.Tca) + ", LOS " + Utc(epochUtc, p.Los)
                                  + " UTC, 최대 고각 " + Fix(p.MaxElevation / Deg, 2) + "°" + (p.StartsInside || p.EndsInside ? " (구간 끝에 걸림)" : "")
                                  + ". 수치 − SGP4: AOS " + Fix(b[i].Aos - p.Aos, 3) + " s, TCA " + Fix(b[i].Tca - p.Tca, 3) + " s, LOS " + Fix(b[i].Los - p.Los, 3)
                                  + " s, 최대 고각 " + Fix((b[i].MaxElevation - p.MaxElevation) / Deg, 4) + "°"
                                  + ". UT1 − UTC = " + Ut1MinusUtcBoundSec + " s 의 영향: " + Fix(c[i].Aos - p.Aos, 3) + ", " + Fix(c[i].Tca - p.Tca, 3) + ", " + Fix(c[i].Los - p.Los, 3)
                                  + " s. 극운동 " + PolarMotionTestArcsec + "″ 의 영향: " + Fix(d[i].Aos - p.Aos, 4) + ", " + Fix(d[i].Tca - p.Tca, 4) + ", " + Fix(d[i].Los - p.Los, 4) + " s.");
            report.AddSeriesPoint("O3_dAOS", "numerical", i + 1, b[i].Aos - p.Aos);
            report.AddSeriesPoint("O3_dTCA", "numerical", i + 1, b[i].Tca - p.Tca);
            report.AddSeriesPoint("O3_dLOS", "numerical", i + 1, b[i].Los - p.Los);
            report.AddSeriesPoint("O3_dAOS", "ut1", i + 1, c[i].Aos - p.Aos);
            report.AddSeriesPoint("O3_dTCA", "ut1", i + 1, c[i].Tca - p.Tca);
            report.AddSeriesPoint("O3_dLOS", "ut1", i + 1, c[i].Los - p.Los);
            report.AddSeriesPoint("O3_dAOS", "polar", i + 1, d[i].Aos - p.Aos);
            report.AddSeriesPoint("O3_dTCA", "polar", i + 1, d[i].Tca - p.Tca);
            report.AddSeriesPoint("O3_dLOS", "polar", i + 1, d[i].Los - p.Los);
        }
        Assert.Pass("관찰 항목 — 판정 없음");
    }

    static string Utc(DateTime epoch, double seconds)
    {
        return epoch.AddSeconds(seconds).ToString("MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture);
    }

    // ───────────────────────── 도우미 ─────────────────────────

    static void CheckField(string name, double measured, double reference, ref double worst, ref string worstName)
    {
        double scale = Math.Abs(reference);
        double err = scale > 0.0 ? Math.Abs(measured - reference) / scale : Math.Abs(measured);
        if (err >= worst) { worst = err; worstName = name; }
    }

    static double Distance(Vector3D a, double x, double y, double z)
    {
        double dx = a.x - x, dy = a.y - y, dz = a.z - z;
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    static double Norm(Vector3D a) { return Math.Sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

    static bool SameBits(Vector3D a, Vector3D b)
    {
        return BitConverter.DoubleToInt64Bits(a.x) == BitConverter.DoubleToInt64Bits(b.x)
            && BitConverter.DoubleToInt64Bits(a.y) == BitConverter.DoubleToInt64Bits(b.y)
            && BitConverter.DoubleToInt64Bits(a.z) == BitConverter.DoubleToInt64Bits(b.z);
    }

    static string Label(M7ReferenceData.TleCase rc)
    {
        return rc.Number.ToString("D5") + (rc.Kind == "ISS" ? " (ISS)" : "");
    }

    static string YesNo(bool b) { return b ? "예" : "아니오"; }

    void AssertRowsPass(int startIndex)
    {
        string failed = "";
        for (int i = startIndex; i < report.Rows.Count; i++)
            if (!report.Rows[i].Pass) failed += "\n  " + report.Rows[i].Id + " " + report.Rows[i].Item + " : " + report.Rows[i].Measured;
        Assert.IsTrue(failed.Length == 0, "FAIL 판정 줄:" + failed);
    }

    static string Sci(double x) { return x.ToString("0.00E+00", CultureInfo.InvariantCulture); }
    static string Rt(double x) { return x.ToString("R", CultureInfo.InvariantCulture); }
    static string Num(double x, int digits) { return x.ToString("G" + digits, CultureInfo.InvariantCulture); }
    static string Fix(double x, int digits) { return x.ToString("F" + digits, CultureInfo.InvariantCulture); }
}
