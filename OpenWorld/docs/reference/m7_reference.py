# M7 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python m7_reference.py            → 정답지 3장 표(마크다운)를 출력
#       python m7_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# 이 파일이 만드는 값은 SGP4 의 「입력 쪽」 기준값이다.
#   1) TLE 해석(체크섬, 각 필드), 기점의 율리우스일
#   2) SGP4 초기화 initl 의 평균운동 변환(Kozai → Brouwer), 장반경, 근지점 고도, 주기, 분기 조건
#   3) GMST (IAU 1982, SGP4 의 gstime 과 같은 식)
# SGP4 전파 결과(위치·속도)의 기준값은 계산하지 않는다. Vallado 외(2006) 공식 C++ 출력(m7/vallado2006/*.e)을 그대로 쓴다.
#
# 식의 출처: Vallado, Crawford, Hujsak, Kelso (2006) AIAA 2006-6753 의 C++ 코드 SGP4.cpp
#   getgravconst(wgs72), twoline2rv, days2mdhms, jday, initl, sgp4init(isimp·sfour 분기), gstime_SGP4
# 삼각함수·π 는 m4_reference.py 와 같은 급수 구현을 쓴다.
import os, sys
from decimal import Decimal as D, getcontext
getcontext().prec = 45


def atan_series(x):
    s, t, n, x2 = D(0), x, 1, x * x
    while True:
        term = t / n
        if abs(term) < D(10) ** -50: break
        s += term; t *= -x2; n += 2
    return s


PI = 16 * atan_series(D(1) / 5) - 4 * atan_series(D(1) / 239)
TWOPI = 2 * PI


def sin(x):
    x = x % TWOPI
    s, t, n = D(0), x, 1
    while abs(t) > D(10) ** -50:
        s += t; t = -t * x * x / ((n + 1) * (n + 2)); n += 2
    return s


def cos(x): return sin(x + PI / 2)
def deg2rad(x): return x * PI / 180


# ── WGS-72 상수 (getgravconst, wgs72) ──
MU = D("398600.8")              # km³/s²
RE = D("6378.135")              # km
XKE = 60 / (RE ** 3 / MU).sqrt()  # (지구 반지름/분)^(3/2) 단위의 √μ
J2 = D("0.001082616")
XPDOTP = 1440 / TWOPI           # rev/day → rad/min 환산 분모


# ── TLE 해석 ──
def checksum_ok(line):
    """69번째 칸 = (숫자 합 + '-' 개수) mod 10"""
    s = 0
    for ch in line[:68]:
        if ch.isdigit(): s += int(ch)
        elif ch == '-': s += 1
    return s % 10 == int(line[68])


def implied_exp(field):
    """'28098-4' 같은 가정 소수점 지수 표기: ±.ddddd × 10^±e"""
    f = field.strip()
    sign = -1 if f.startswith('-') else 1
    f = f.lstrip('+-')
    mant, exp = f[:-2], f[-2:]
    return sign * D("0." + mant) * D(10) ** int(exp)


def parse(l1, l2):
    t = {}
    t["num"] = int(l1[2:7])
    yy = int(l1[18:20])
    t["year"] = yy + 2000 if yy < 57 else yy + 1900
    t["day"] = D(l1[20:32])
    t["ndot"] = D(l1[33:43])                 # rev/day² (TLE 값은 ṅ/2)
    t["nddot"] = implied_exp(l1[44:52])     # rev/day³ (TLE 값은 n̈/6)
    t["bstar"] = implied_exp(l1[53:61])     # 1/지구 반지름
    t["incl"] = D(l2[8:16])
    t["raan"] = D(l2[17:25])
    t["ecc"] = D("0." + l2[26:33])
    t["argp"] = D(l2[34:42])
    t["mo"] = D(l2[43:51])
    t["n"] = D(l2[52:63])                    # rev/day
    t["ck1"], t["ck2"] = checksum_ok(l1), checksum_ok(l2)
    return t


def jday(year, mon, day, hr, minute, sec):
    """C++ jday 와 같은 식 (1900~2100 년에서 유효)"""
    return (367 * year - (7 * (year + (mon + 9) // 12)) // 4 + (275 * mon) // 9 + day + D("1721013.5")
            + ((sec / 60 + minute) / 60 + hr) / 24)


def epoch_jd(t):
    # twoline2rv: days2mdhms 로 월·일·시각을 만든 뒤 jday. 결과는 jday(year,1,0) + 연중 일수와 같다
    return jday(t["year"], 1, 0, 0, 0, D(0)) + t["day"]


def initl(t):
    no_kozai = t["n"] / XPDOTP                               # rad/min
    ecco = t["ecc"]
    inclo = deg2rad(t["incl"])
    eccsq = ecco * ecco
    omeosq = 1 - eccsq
    rteosq = omeosq.sqrt()
    cosio = cos(inclo); cosio2 = cosio * cosio
    ak = (XKE / no_kozai) ** (D(2) / 3)
    d1 = D("0.75") * J2 * (3 * cosio2 - 1) / (rteosq * omeosq)
    dl = d1 / (ak * ak)
    adel = ak * (1 - dl * dl - dl * (D(1) / 3 + 134 * dl * dl / 81))
    dl = d1 / (adel * adel)
    no_unkozai = no_kozai / (1 + dl)
    ao = (XKE / no_unkozai) ** (D(2) / 3)                   # 지구 반지름 단위
    rp = ao * (1 - ecco)
    perige = (rp - 1) * RE                                   # km
    period = TWOPI / no_unkozai                              # min
    isimp = rp < (220 / RE + 1)
    if perige < 156:
        sfour_km = D(20) if perige < 98 else perige - 78
    else:
        sfour_km = D(78)
    return dict(no_kozai=no_kozai, no_unkozai=no_unkozai, ao=ao, a_km=ao * RE, perige=perige,
                apoge=(ao * (1 + ecco) - 1) * RE, period=period, isimp=isimp, sfour_km=sfour_km,
                method='d' if period >= 225 else 'n')


def gmst82(jdut1):
    """gstime_SGP4: IAU 1982 GMST [rad]"""
    tut1 = (jdut1 - D("2451545.0")) / D("36525.0")
    temp = (D("-6.2e-6") * tut1 ** 3 + D("0.093104") * tut1 ** 2
            + (876600 * 3600 + D("8640184.812866")) * tut1 + D("67310.54841"))   # 초
    temp = (temp * (PI / 180) / 240) % TWOPI
    if temp < 0: temp += TWOPI
    return temp


def c17(x):
    """decimal → C# double 리터럴 (17 유효숫자)"""
    if x == 0: return "0.0"
    return format(x, ".16e").replace("e", "e")


def write_cs(path, rows, gm):
    out = []
    W = out.append
    W("// 자동 생성 파일 — 손으로 고치지 말 것.")
    W("// 생성: python docs/reference/m7_reference.py --cs <이 파일 경로>")
    W("// 근거: docs/m7-answer-key.md 표 1·2 (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
    W("// SGP4 전파 결과의 기준(공식 C++ 출력)은 여기 옮기지 않는다. 시험이 docs/reference/m7/vallado2006/*.e 를 직접 읽는다.")
    W("public static class M7ReferenceData")
    W("{")
    W("    /// <summary>표 1 의 한 줄. 각도는 rad, 평균운동은 rad/min, ṅ/2 는 rad/min², n̈/6 은 rad/min³</summary>")
    W("    public sealed class TleCase")
    W("    {")
    W("        public int Number; public string Kind;")
    W("        public double EpochJulianDay, Bstar, NdotRadPerMin2, NddotRadPerMin3, Inclination, RightAscension, Eccentricity, ArgumentOfPerigee, MeanAnomaly, MeanMotionKozai;")
    W("        public double NoUnkozai, SemiMajorAxisKm, PerigeeAltitudeKm, PeriodMinutes, SFourKm;")
    W("        public bool IsSimplified, SFourAdjusted, LowEccentricity;")
    W("    }")
    W("")
    W("    public static readonly TleCase[] Cases =")
    W("    {")
    for r in rows:
        t, i, kind = r
        W("        new TleCase { Number = %d, Kind = \"%s\", EpochJulianDay = %s, Bstar = %s, NdotRadPerMin2 = %s, NddotRadPerMin3 = %s," % (t["num"], kind, c17(epoch_jd(t)), c17(t["bstar"]), c17(t["ndot"] / (XPDOTP * 1440)), c17(t["nddot"] / (XPDOTP * 1440 * 1440))))
        W("            Inclination = %s, RightAscension = %s, Eccentricity = %s, ArgumentOfPerigee = %s, MeanAnomaly = %s, MeanMotionKozai = %s," % (c17(deg2rad(t["incl"])), c17(deg2rad(t["raan"])), c17(t["ecc"]), c17(deg2rad(t["argp"])), c17(deg2rad(t["mo"])), c17(i["no_kozai"])))
        W("            NoUnkozai = %s, SemiMajorAxisKm = %s, PerigeeAltitudeKm = %s, PeriodMinutes = %s, SFourKm = %s," % (c17(i["no_unkozai"]), c17(i["a_km"]), c17(i["perige"]), c17(i["period"]), c17(i["sfour_km"])))
        W("            IsSimplified = %s, SFourAdjusted = %s, LowEccentricity = %s }," % (str(bool(i["isimp"])).lower(), str(bool(i["perige"] < 156)).lower(), str(bool(t["ecc"] <= D("1e-4"))).lower()))
    W("    };")
    W("")
    W("    // 표 2. GMST (IAU 1982)")
    W("    public const double ErfaGmstJd1 = 2400000.5, ErfaGmstJd2 = 53736.0;")
    W("    public const double ErfaGmstExpected = 1.754174981860675096;   // ERFA t_gmst82 기대값 (liberfa/erfa 1a8044c)")
    W("    public const double ErfaGmstDecimal = %s;" % c17(gm[0]))
    W("    public const double IssGmstDecimal = %s;   // ISS 기점, UT1 = UTC" % c17(gm[1]))
    W("}")
    with open(path, "w", encoding="utf-8-sig", newline="\n") as f:
        f.write("\n".join(out) + "\n")


def g(x, n=17): return format(x, f".{n}g")


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    lines = [l.rstrip("\n") for l in open(os.path.join(here, "m7", "vallado2006", "SGP4-VER.TLE"))
             if not l.startswith("#")]
    cases = []
    for i in range(len(lines) - 1):
        if lines[i].startswith("1 ") and lines[i + 1].startswith("2 "):
            cases.append((lines[i], lines[i + 1]))
    iss = [l.rstrip("\n") for l in open(os.path.join(here, "m7", "iss_25544.tle"))]
    cases_all = [(c, "검증") for c in cases] + [((iss[1], iss[2]), "ISS")]

    print("### 표 1. TLE 해석과 초기화 (WGS-72)\n")
    print("| 번호 | 체크섬 1·2 | 기점 JD | B* [1/Rₑ] | n [rev/day] | e | i [°] | n₀″ (Brouwer) [rad/min] | a [km] | 근지점 고도 [km] | 주기 [min] | 분기 |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    leo = 0
    cs_rows = []
    for (l1, l2), kind in cases_all:
        t = parse(l1, l2)
        r = initl(t)
        if r["method"] != "n": continue
        cs_rows.append((t, r, kind))
        if kind == "검증": leo += 1
        branch = []
        if r["isimp"]: branch.append("단순 항력(근지점 < 220 km)")
        if r["perige"] < 156: branch.append("s 조정(%s km)" % g(r["sfour_km"], 6))
        if t["ecc"] <= D("1e-4"): branch.append("e ≤ 1×10⁻⁴")
        print("| %05d%s | %s·%s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            t["num"], " (ISS)" if kind == "ISS" else "", "OK" if t["ck1"] else "틀림", "OK" if t["ck2"] else "틀림",
            g(epoch_jd(t), 17), g(t["bstar"], 6), g(t["n"], 12), g(t["ecc"], 7), g(t["incl"], 8),
            g(r["no_unkozai"], 17), g(r["a_km"], 12), g(r["perige"], 10), g(r["period"], 10),
            ", ".join(branch) if branch else "보통"))
    print("\n저궤도(주기 < 225 min) 검증 사례: %d 개 / 전체 %d 개\n" % (leo, len(cases)))

    print("### 표 2. GMST (IAU 1982)\n")
    print("| 입력 JD(UT1) | GMST [rad] | 출처 |")
    print("|---|---|---|")
    jd = D("2400000.5") + D("53736.0")
    print("| %s | %s | ERFA eraGmst82 기대값 1.754174981860675096 |" % (g(jd, 15), g(gmst82(jd), 20)))
    t = parse(iss[1], iss[2])
    jd = epoch_jd(t)
    print("| %s (ISS 기점, UT1 = UTC 가정) | %s | decimal |" % (g(jd, 17), g(gmst82(jd), 20)))

    if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
        gm = (gmst82(D("2400000.5") + D("53736.0")), gmst82(jd))
        write_cs(sys.argv[2], cs_rows, gm)
        print("\nC# 기준값 파일: " + sys.argv[2])


if __name__ == "__main__":
    main()
