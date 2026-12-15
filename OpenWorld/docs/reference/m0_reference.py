# M0 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python -I -X utf8 m0_reference.py            → 정답지 3장 표(마크다운)를 출력
#       python -I -X utf8 m0_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# M0 의 기준값은 세 종류다.
#   1) 정의로 정해지는 값: J2000 율리우스일, TT − UTC, ERA 정의식 → 여기서 decimal 로 계산
#   2) 독립 달력 계산: 율리우스일 → 그레고리력은 datetime 의 날짜 번호, 율리우스력은 날짜 세기
#   3) 외부 검사값: ERFA t_erfa_c.c 의 값을 그대로 옮겨 적음(ERFA_* 상수). 출처는 아래 주석
import sys, datetime
from decimal import Decimal as D, getcontext, ROUND_FLOOR
getcontext().prec = 45


def atan_series(x):
    s, t, n, x2 = D(0), x, 1, x * x
    while True:
        term = t / n
        if abs(term) < D(10) ** -50: break
        s += term; t *= -x2; n += 2
    return s


PI = 16 * atan_series(D(1) / 5) - 4 * atan_series(D(1) / 239)
AS2R = PI / 648000                    # 1 각초 → rad
J2000 = D("2451545.0")
DJ00_MJD = D("2400000.5")             # MJD 기준


# ── 1. 율리우스일 (M0-05) ──
def jd_gregorian(y, m, d):
    """그레고리력 날짜 → JD. datetime 의 날짜 번호(0001-01-01 = 1)를 쓴다. JD(0001-01-01 0h) = 1721425.5"""
    dd = D(str(d)); day = int(dd); frac = dd - day
    return D(datetime.date(y, m, day).toordinal()) + D("1721424.5") + frac


def jd_julian(y, m, d):
    """율리우스력 날짜 → JD. JD 0 = −4712-01-01 12h. 4로 나누어지는 해가 윤년(천문 연도, 0년 있음)"""
    days = 0
    for yy in range(-4712, y): days += 366 if yy % 4 == 0 else 365
    ml = [31, 29 if y % 4 == 0 else 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31]
    days += sum(ml[:m - 1])
    return D(days) - D("0.5") + D(str(d)) - 1


def jd_independent(y, m, d):
    greg = y > 1582 or (y == 1582 and (m > 10 or (m == 10 and D(str(d)) >= 15)))
    return jd_gregorian(y, m, d) if greg else jd_julian(y, m, d)


# (연, 월, 일(소수), 출처) — 출처가 Meeus 인 줄은 사용자가 책에서 확인한다
JD_CASES = [
    (2000, 1, "1.5", "정의 (J2000.0)"),
    (1957, 10, "4.81", "Meeus 예제 7.a"),
    (333, 1, "27.5", "Meeus 예제 7.b"),
    (1999, 1, "1.0", "Meeus 7장 표"),
    (1987, 1, "27.0", "Meeus 7장 표"),
    (1987, 6, "19.5", "Meeus 7장 표"),
    (1988, 1, "27.0", "Meeus 7장 표"),
    (1988, 6, "19.5", "Meeus 7장 표"),
    (1900, 1, "1.0", "Meeus 7장 표"),
    (1600, 1, "1.0", "Meeus 7장 표"),
    (1600, 12, "31.0", "Meeus 7장 표"),
    (837, 4, "10.3", "Meeus 7장 표"),
    (-123, 12, "31.0", "Meeus 7장 표"),
    (-122, 1, "1.0", "Meeus 7장 표"),
    (-1000, 7, "12.5", "Meeus 7장 표"),
    (-1000, 2, "29.0", "Meeus 7장 표"),
    (-1001, 8, "17.9", "Meeus 7장 표"),
    (-4712, 1, "1.5", "Meeus 7장 표 (JD 0)"),
    (1582, 10, "4.0", "역법 전환 전날 (율리우스력)"),
    (1582, 10, "15.0", "역법 전환 첫날 (그레고리력)"),
]


# ── 2. 시간계 (M0-06·07) ──
def seconds_since_j2000(y, m, d, h, mi, s):
    return (jd_independent(y, m, d) - J2000) * 86400 + h * 3600 + mi * 60 + D(str(s))


TT_TAI = D("32.184")


# ── 3. ERA 정의식 (M0-08) ──
ERA0 = D("0.7790572732640")
ERA_RATE_FRAC = D("0.00273781191135448")


def floor(x): return x.to_integral_value(rounding=ROUND_FLOOR)


def era(tu):
    """ERA = 2π · frac(frac(Tu) + 0.7790572732640 + 0.00273781191135448 · Tu)  (ERFA eraEra00 과 같은 식)"""
    tu = D(float(D(tu)))       # C# 이 받는 double 값 그대로
    rev = (tu - floor(tu)) + ERA0 + ERA_RATE_FRAC * tu
    return 2 * PI * (rev - floor(rev))


ERA_TU = ["2843.5", "0", "9500.25", "-3652.5", "9844.123456"]   # 첫째 = ERFA t_era00 입력(MJD 54388.0)


# ── 4. ERFA 검사값 (M0-08·09) ──
# 출처: github.com/liberfa/erfa, 커밋 1a8044cde5b7763295d472a6443387239127c6c8 (2026-09-03), src/t_erfa_c.c
# 저작권: Copyright (C) 2013-2021, NumFOCUS Foundation (BSD 3조항). IAU SOFA 에서 파생.
# 값은 파일의 숫자를 그대로 옮겼다. 허용오차도 같은 파일의 vvd() 셋째 인자다.
ERFA = {
    "era00": dict(mjd="54388.0", val="0.4022837240028158102", tol="1e-12"),
    "pfw06": dict(mjd="50123.9999",
                  gamb=("-0.2243387670997995690e-5", "1e-16"), phib=("0.4091014602391312808", "1e-12"),
                  psib=("-0.9501954178013031895e-3", "1e-14"), epsa=("0.4091014316587367491", "1e-12")),
    "obl06": dict(mjd="54388.0", val="0.4090749229387258204", tol="1e-14"),
    "nut00b": dict(mjd="53736.0", dpsi=("-0.9632552291148362783e-5", "1e-13"), deps=("0.4063197106621159367e-4", "1e-13")),
    "fw2m": dict(inp=("-0.2243387670997992368e-5", "0.4091014602391312982", "-0.9501954178013015092e-3", "0.4091014316587367472"),
                 r=("0.9999995505176007047", "0.8695404617348192957e-3", "0.3779735201865582571e-3",
                    "-0.8695404723772016038e-3", "0.9999996219496027161", "-0.1361752496887100026e-6",
                    "-0.3779734957034082790e-3", "-0.1924880848087615651e-6", "0.9999999285679971958"), tol="1e-12"),
    "c2ixys": dict(inp=("0.5791308486706011000e-3", "0.4020579816732961219e-4", "-0.1220040848472271978e-7"),
                   r=("0.9999998323037157138", "0.5581984869168499149e-9", "-0.5791308491611282180e-3",
                      "-0.2384261642670440317e-7", "0.9999999991917468964", "-0.4020579110169668931e-4",
                      "0.5791308486706011000e-3", "0.4020579816732961219e-4", "0.9999998314954627590"), tol="1e-12"),
    # pom00: ERFA 는 s′ 를 입력으로 받는다. C# WMatrix 는 시각에서 s′ 를 계산하므로 MJD 53736.0 을 넣는다(s′ 가 같은 값이 됨, 3장 표 6)
    "pom00": dict(mjd="53736.0", xp="2.55060238e-7", yp="1.860359247e-6", sp="-0.1367174580728891460e-10",
                  r=(("0.9999999999999674721", "1e-12"), ("-0.1367174580728846989e-10", "1e-16"), ("0.2550602379999972345e-6", "1e-16"),
                     ("0.1414624947957029801e-10", "1e-16"), ("0.9999999999982695317", "1e-12"), ("-0.1860359246998866389e-5", "1e-16"),
                     ("-0.2550602379741215021e-6", "1e-16"), ("0.1860359247002414021e-5", "1e-16"), ("0.9999999999982370039", "1e-12"))),
    "sp00": dict(mjd="52541.0", val="-0.6216698469981019309e-11", tol="1e-12"),
    "c2tcio": dict(rc2i=("0.9999998323037164738", "0.5581526271714303683e-9", "-0.5791308477073443903e-3",
                         "-0.2384266227524722273e-7", "0.9999999991917404296", "-0.4020594955030704125e-4",
                         "0.5791308472168153320e-3", "0.4020595661593994396e-4", "0.9999998314954572365"),
                   era="1.75283325530307",
                   rpom=("0.9999999999999674705", "-0.1367174580728847031e-10", "0.2550602379999972723e-6",
                         "0.1414624947957029721e-10", "0.9999999999982694954", "-0.1860359246998866338e-5",
                         "-0.2550602379741215275e-6", "0.1860359247002413923e-5", "0.9999999999982369658"),
                   r=("-0.1810332128307110439", "0.9834769806938470149", "0.6555535638685466874e-4",
                      "-0.9834768134135996657", "-0.1810332203649448367", "0.5749801116141106528e-3",
                      "0.5773474014081407076e-3", "0.3961832391772658944e-4", "0.9999998325501691969"), tol="1e-12"),
    # c2t06a: IAU 2006/2000A 전체 모델. TT = UT1 = MJD 53736.0. C# 는 IAU 2000B + s 근사라 1e-8 로 판정(Q-03)
    "c2t06a": dict(mjd="53736.0", xp="2.55060238e-7", yp="1.860359247e-6",
                   r=("-0.1810332128305897282", "0.9834769806938592296", "0.6555550962998436505e-4",
                      "-0.9834768134136214897", "-0.1810332203649130832", "0.5749800844905594110e-3",
                      "0.5773474024748545878e-3", "0.3961816829632690581e-4", "0.9999998325501747785"), tol="1e-12"),
    # s06: C# 는 s 를 따로 내지 않는다. 모델 차이 관찰용(6장)
    "s06": dict(mjd="53736.0", x="0.5791308486706011000e-3", y="0.4020579816732961219e-4", val="-0.1220032213076463117e-7", tol="1e-18"),
}


def mjd_to_tt_seconds(mjd):
    return (D(mjd) + DJ00_MJD - J2000) * 86400


# C# 은 UT1 을 TT 초 → UTC 달력(ms 반올림) → + (UT1 − UTC) 로 만든다.
# c2t06a 는 UT1 = TT 이므로 UT1 − UTC = TT − UTC = ΔAT + 32.184. MJD 53736.0 TT 의 UTC 날짜는 2005-12-31 이고 ΔAT = 32 s
C2T_UT1_MINUS_UTC = D(32) + TT_TAI


def fmt(v, n=20): return format(v, f".{n}g") if isinstance(v, D) else str(v)


def main():
    out = []; P = out.append
    P("### 표 1. 율리우스일 (M0-05)")
    P("| 날짜 (연-월-일.일소수) | 역법 | JD 기준값 | 출처 |")
    P("|---|---|---|---|")
    jd_rows = []
    for y, m, d, src in JD_CASES:
        greg = y > 1582 or (y == 1582 and (m > 10 or (m == 10 and D(d) >= 15)))
        jd = jd_independent(y, m, d); jd_rows.append((y, m, d, jd))
        P(f"| {y}-{m:02d}-{d} | {'그레고리력' if greg else '율리우스력'} | {jd} | {src} |")
    P("")
    P("### 표 2. 시간계 (M0-06·07)")
    s17 = seconds_since_j2000(2017, 1, 1, 0, 0, 0)
    sleap = seconds_since_j2000(2016, 12, 31, 23, 59, D("60.5"))
    P("| 항목 | 값 [s] |")
    P("|---|---|")
    P(f"| SecondsSinceJ2000(2017-01-01 00:00:00) | {s17} |")
    P(f"| TT − UTC (2017-01-01 이후, ΔAT 37) | {37 + TT_TAI} |")
    P(f"| UtcToTTSeconds(2017-01-01 00:00:00) | {s17 + 37 + TT_TAI} |")
    P(f"| UtcToTTSeconds(2016-12-31 23:59:60.5), ΔAT 36 | {sleap + 36 + TT_TAI} |")
    P(f"| 두 값의 차 | {s17 + 37 + TT_TAI - (sleap + 36 + TT_TAI)} |")
    P("")
    P("### 표 3. ERA 정의식 (M0-08)")
    P("| Tu [일] | ERA [rad] (decimal) |")
    P("|---|---|")
    for tu in ERA_TU: P(f"| {tu} | {fmt(era(tu), 22)} |")
    e0 = ERFA["era00"]
    P(f"| ERFA t_era00 (MJD {e0['mjd']}) | {e0['val']} (허용 {e0['tol']}) |")
    P("")
    P("### 표 4. ERA 상수 확인")
    rate_minus_1 = D(1.00273781191135448) - 1              # C# 의 (ERA_UT1_RATE − 1) 이 만드는 값(double 표현 기준)
    rate_frac_dbl = D(0.00273781191135448)
    P(f"| double(1.00273781191135448) − 1 | {rate_minus_1} |")
    P(f"| double(0.00273781191135448) | {rate_frac_dbl} |")
    P(f"| 차 | {rate_minus_1 - rate_frac_dbl:.6e} |")
    P(f"| 차 × 2843.5 × 2π [rad] | {(rate_minus_1 - rate_frac_dbl) * D('2843.5') * 2 * PI:.6e} |")
    P("")
    P("### 표 5. ERFA 검사값 입력의 TT 초 (J2000 기준)")
    P("| 검사 | MJD | ttSecond [s] |")
    P("|---|---|---|")
    for k in ("pfw06", "obl06", "nut00b", "pom00", "sp00", "c2t06a"):
        P(f"| {k} | {ERFA[k]['mjd']} | {mjd_to_tt_seconds(ERFA[k]['mjd'])} |")
    P(f"| c2t06a 의 UT1 − UTC | | {C2T_UT1_MINUS_UTC} |")
    P("")
    P("### 표 6. s′ 확인 (pom00 입력을 시각으로 바꿀 수 있는지)")
    T = mjd_to_tt_seconds(ERFA["pom00"]["mjd"]) / (86400 * 36525)
    sp = D("-47e-6") * T * AS2R
    P(f"| T (율리우스 세기) | {T} |")
    P(f"| s′ = −47e-6″ × T | {sp:.20e} |")
    P(f"| ERFA pom00 입력 sp | {ERFA['pom00']['sp']} |")
    P(f"| 차 | {sp - D(ERFA['pom00']['sp']):.3e} |")
    T2 = mjd_to_tt_seconds(ERFA["sp00"]["mjd"]) / (86400 * 36525)
    P(f"| sp00: −47e-6″ × T (MJD 52541) | {D('-47e-6') * T2 * AS2R:.20e} (ERFA {ERFA['sp00']['val']}) |")
    print("\n".join(out))

    if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
        def c17(v): v = D(v); return format(float(v), ".17e") if abs(v) >= D(10) ** -300 else "0.0"
        def arr(vals): return "{ " + ", ".join(c17(v) for v in vals) + " }"
        L = []; W = L.append
        W("// 자동 생성 파일 — 손으로 고치지 말 것.")
        W("// 생성: python -I -X utf8 docs/reference/m0_reference.py --cs <이 파일 경로>")
        W("// 근거: docs/m0-answer-key.md. ERFA 값은 liberfa/erfa 1a8044c src/t_erfa_c.c 에서 옮김 (BSD 3조항, NumFOCUS)")
        W("public static class M0ReferenceData")
        W("{")
        W("    // 표 1. 율리우스일: 연, 월, 일(소수), JD")
        W("    public static readonly int[] JdYear = { " + ", ".join(str(r[0]) for r in jd_rows) + " };")
        W("    public static readonly int[] JdMonth = { " + ", ".join(str(r[1]) for r in jd_rows) + " };")
        W("    public static readonly double[] JdDay = " + arr([r[2] for r in jd_rows]) + ";")
        W("    public static readonly double[] JdValue = " + arr([r[3] for r in jd_rows]) + ";")
        W("")
        W("    // 표 2. 시간계")
        W(f"    public const double Sec2017 = {c17(s17)};")
        W(f"    public const double TtMinusUtc2017 = {c17(37 + TT_TAI)};")
        W("")
        W("    // 표 3. ERA")
        W("    public static readonly double[] EraTu = " + arr(ERA_TU) + ";")
        W("    public static readonly double[] EraValue = " + arr([era(t) for t in ERA_TU]) + ";")
        W(f"    public const double ErfaEra00Tu = {c17(D(e0['mjd']) + DJ00_MJD - J2000)}, ErfaEra00 = {c17(e0['val'])}, ErfaEra00Tol = {e0['tol']};")
        W("")
        W("    // 표 5. ERFA 검사값 (값, 허용오차)")
        p = ERFA["pfw06"]
        W(f"    public const double Pfw06Tt = {c17(mjd_to_tt_seconds(p['mjd']))};")
        for k in ("gamb", "phib", "psib", "epsa"):
            W(f"    public const double Pfw06{k.capitalize()} = {c17(p[k][0])}, Pfw06{k.capitalize()}Tol = {p[k][1]};")
        o = ERFA["obl06"]
        W(f"    public const double Obl06Tt = {c17(mjd_to_tt_seconds(o['mjd']))}, Obl06 = {c17(o['val'])}, Obl06Tol = {o['tol']};")
        n = ERFA["nut00b"]
        W(f"    public const double Nut00bTt = {c17(mjd_to_tt_seconds(n['mjd']))};")
        W(f"    public const double Nut00bDpsi = {c17(n['dpsi'][0])}, Nut00bDeps = {c17(n['deps'][0])}, Nut00bTol = {n['dpsi'][1]};")
        f = ERFA["fw2m"]
        W("    public static readonly double[] Fw2mInput = " + arr(f["inp"]) + ";")
        W("    public static readonly double[] Fw2m = " + arr(f["r"]) + ";")
        W(f"    public const double Fw2mTol = {f['tol']};")
        c = ERFA["c2ixys"]
        W("    public static readonly double[] C2ixysInput = " + arr(c["inp"]) + ";")
        W("    public static readonly double[] C2ixys = " + arr(c["r"]) + ";")
        W(f"    public const double C2ixysTol = {c['tol']};")
        q = ERFA["pom00"]
        W(f"    public const double Pom00Tt = {c17(mjd_to_tt_seconds(q['mjd']))}, Pom00Xp = {c17(q['xp'])}, Pom00Yp = {c17(q['yp'])};")
        W("    public static readonly double[] Pom00 = " + arr([v for v, _ in q["r"]]) + ";")
        W("    public static readonly double[] Pom00Tol = { " + ", ".join(t for _, t in q["r"]) + " };")
        s = ERFA["sp00"]
        W(f"    public const double Sp00Tt = {c17(mjd_to_tt_seconds(s['mjd']))}, Sp00 = {c17(s['val'])}, Sp00Tol = {s['tol']};")
        t = ERFA["c2tcio"]
        W("    public static readonly double[] C2tcioRc2i = " + arr(t["rc2i"]) + ";")
        W(f"    public const double C2tcioEra = {c17(t['era'])};")
        W("    public static readonly double[] C2tcioRpom = " + arr(t["rpom"]) + ";")
        W("    public static readonly double[] C2tcio = " + arr(t["r"]) + ";")
        W(f"    public const double C2tcioTol = {t['tol']};")
        a = ERFA["c2t06a"]
        W(f"    public const double C2t06aTt = {c17(mjd_to_tt_seconds(a['mjd']))}, C2t06aUt1MinusUtc = {c17(C2T_UT1_MINUS_UTC)};")
        W(f"    public const double C2t06aXp = {c17(a['xp'])}, C2t06aYp = {c17(a['yp'])};")
        W("    public static readonly double[] C2t06a = " + arr(a["r"]) + ";")
        W("}")
        with open(sys.argv[2], "w", encoding="utf-8-sig", newline="\n") as fp:
            fp.write("\n".join(L) + "\n")
        print(f"\n[C# 기준값 파일] {sys.argv[2]}")


if __name__ == "__main__":
    main()
