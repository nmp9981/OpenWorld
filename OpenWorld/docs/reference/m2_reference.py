# M2 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python m2_reference.py            → 정답지 3장 표(마크다운)를 출력
#       python m2_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# 삼각함수·π 는 m1_reference.py 와 같은 급수 구현을 쓴다.
# (m1_reference.py 는 import 하면 표를 출력하므로 함수만 옮겨 왔다)
import sys
from decimal import Decimal as D, getcontext
getcontext().prec = 45


def atan_series(x):
    s, t, n, x2 = D(0), x, 1, x * x
    while True:
        term = t / n
        if abs(term) < D(10) ** -50: break
        s += term; t *= -x2; n += 2
    return s


PI = 16 * atan_series(D(1) / 5) - 4 * atan_series(D(1) / 239)   # Machin 공식


def sin(x):
    x = x % (2 * PI)
    s, t, n = D(0), x, 1
    while abs(t) > D(10) ** -50:
        s += t; t = -t * x * x / ((n + 1) * (n + 2)); n += 2
    return s


def cos(x):
    return sin(x + PI / 2)


def atan(x):
    k = 0
    while abs(x) > D("0.1"):
        x = x / (1 + (1 + x * x).sqrt()); k += 1
    return atan_series(x) * (2 ** k)


def atan2(y, x):
    if x > 0: return atan(y / x)
    if x < 0: return atan(y / x) + (PI if y >= 0 else -PI)
    return PI / 2 if y > 0 else -PI / 2


def acos(x):
    return atan2((1 - x * x).sqrt(), x)


def deg(x): return x * PI / 180
def todeg(x): return x * 180 / PI


# ── 상수 (Q-01, Q-21 결정) ──
MU = D("398600.4418")
RE = D("6378.1363")
J2 = D("1.08262668e-3")
RP = RE + 400                       # 근지점 반지름 (M1 과 같음)
YEAR = D("365.2421897")             # 회귀년 [일] (Q-21)
DAY = D(86400)
SSO_ALT = D(700)                    # 태양동기 기준 고도 [km] (Q-21)
INC, RAAN = deg(D("51.6")), deg(D(30))
ORBITS = [("ORB-A", D(0), D(0)), ("ORB-B", D("0.1"), deg(D(45))), ("ORB-C", D("0.7"), deg(D(45)))]


def rot(raan, inc, argp, v):
    def R3(t, v):
        c, s = cos(t), sin(t); return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])
    def R1(t, v):
        c, s = cos(t), sin(t); return (v[0], c * v[1] - s * v[2], s * v[1] + c * v[2])
    return R3(raan, R1(inc, R3(argp, v)))


def state(a, e, inc, raan, argp, nu):
    p = a * (1 - e * e)
    r = p / (1 + e * cos(nu))
    k = (MU / p).sqrt()
    return (rot(raan, inc, argp, (r * cos(nu), r * sin(nu), D(0))),
            rot(raan, inc, argp, (-k * sin(nu), k * (e + cos(nu)), D(0))))


def norm(v): return (v[0] ** 2 + v[1] ** 2 + v[2] ** 2).sqrt()


def j2_accel(r):
    # a = −(3/2) J2 μ Rₑ² / r⁵ · [ (1 − 5 z²/r²) r + 2 z k ]
    r2 = r[0] ** 2 + r[1] ** 2 + r[2] ** 2
    rm = r2.sqrt()
    coef = -D("1.5") * J2 * MU * RE * RE / (r2 * r2 * rm)
    f = 1 - 5 * r[2] * r[2] / r2
    return (coef * f * r[0], coef * f * r[1], coef * (f * r[2] + 2 * r[2]))


def secular(a, e, inc):
    """1차 영년율. 반환: n, p, K = n J2 (Rₑ/p)², Ω̇, ω̇ [rad/s]"""
    n = (MU / a ** 3).sqrt()
    p = a * (1 - e * e)
    K = n * J2 * (RE / p) ** 2
    c = cos(inc)
    return n, p, K, -D("1.5") * K * c, D("0.75") * K * (5 * c * c - 1)


def per_day(x): return todeg(x) * DAY


def g(x, n=15):
    if abs(x) < D(10) ** -30: return "0"
    return format(float(x), ".%dg" % n) if n <= 16 else format(x, ".%dg" % n)


# ── 계산 ──
POINTS = [("P-EQ", "적도면 위 (r_p, 0, 0)", (RP, D(0), D(0))),
          ("P-POLE", "극 위 (0, 0, r_p)", (D(0), D(0), RP)),
          ("P-GEN", "일반 위치 (3000, −4000, 5000)", (D(3000), D(-4000), D(5000)))]

SEC = {}
for name, e, _ in ORBITS:
    SEC[name] = secular(RP / (1 - e), e, INC)

SUN_RATE = 2 * PI / (YEAR * DAY)                      # rad/s
A_SSO = RE + SSO_ALT
n_s, p_s, K_s, _, _ = secular(A_SSO, D(0), D(0))
COS_SSO = -SUN_RATE / (D("1.5") * K_s)
I_SSO = acos(COS_SSO)

I_CRIT = acos(1 / D(5).sqrt())
A_B = RP / D("0.9")
CRIT_CASES = [("i_c − 1°", I_CRIT - deg(D(1))), ("i_c", I_CRIT), ("i_c + 1°", I_CRIT + deg(D(1)))]

out = []
P = out.append

P("### 표 1. J2 가속도 기준값 (J2 항만, 2체 항 제외)\n")
P("| 점 | 위치 | 성분 | x | y | z | 크기 |"); P("|---|---|---|---|---|---|---|")
for pid, desc, r in POINTS:
    a = j2_accel(r)
    P(f"| {pid} | {desc} | r [km] | " + " | ".join(g(c) for c in r) + f" | {g(norm(r))} |")
    P(f"| {pid} | | a_J2 [km/s²] | " + " | ".join(g(c) for c in a) + f" | {g(norm(a))} |")
C4 = J2 * MU * RE * RE / RP ** 4
P(f"\n닫힌 식 확인: J2 μ Rₑ² / r_p⁴ = {g(C4)} km/s². "
  f"적도 점 a_x = −(3/2) × 이 값 = {g(-D('1.5') * C4)}, 극 점 a_z = +3 × 이 값 = {g(3 * C4)}.")

P("\n### 표 2. 1차 영년율 (초기 접촉요소 a, e, i 를 넣은 값)\n")
P("| 양 | 단위 | ORB-A | ORB-B | ORB-C |"); P("|---|---|---|---|---|")
rows = [("a", "km", lambda s, a, e: a), ("p", "km", lambda s, a, e: s[1]), ("n", "rad/s", lambda s, a, e: s[0]),
        ("(Rₑ/p)²", "-", lambda s, a, e: (RE / s[1]) ** 2), ("K = n J2 (Rₑ/p)²", "rad/s", lambda s, a, e: s[2]),
        ("cos i", "-", lambda s, a, e: cos(INC)),
        ("Ω̇", "rad/s", lambda s, a, e: s[3]), ("Ω̇", "°/일", lambda s, a, e: per_day(s[3])),
        ("ω̇", "rad/s", lambda s, a, e: s[4]), ("ω̇", "°/일", lambda s, a, e: per_day(s[4]))]
for label, unit, fn in rows:
    cells = []
    for name, e, _ in ORBITS:
        cells.append(g(fn(SEC[name], RP / (1 - e), e)))
    P(f"| {label} | {unit} | " + " | ".join(cells) + " |")

P("\n### 표 3. 태양동기 경사각 (Q-21: 회귀년, 고도 700 km 원궤도)\n")
P("| 양 | 단위 | 값 |"); P("|---|---|---|")
for label, unit, val in [("회귀년", "일", YEAR), ("목표 세차율 Ω̇_☉ = 2π / (회귀년 × 86400)", "rad/s", SUN_RATE),
                         ("목표 세차율", "°/일", per_day(SUN_RATE)), ("a = Rₑ + 700", "km", A_SSO),
                         ("n", "rad/s", n_s), ("K = n J2 (Rₑ/a)²", "rad/s", K_s),
                         ("cos i = −Ω̇_☉ / (1.5 K)", "-", COS_SSO), ("i_SSO", "rad", I_SSO), ("i_SSO", "°", todeg(I_SSO))]:
    P(f"| {label} | {unit} | {g(val)} |")

P("\n### 표 4. 임계 경사각과 ORB-B 조건의 해석 ω̇\n")
P(f"i_c = arccos(1/√5) = {g(I_CRIT, 17)} rad = {g(todeg(I_CRIT), 17)}°\n")
P("| 경우 | i [°] | 5cos²i − 1 | ω̇ [°/일] (a, e 는 ORB-B) |"); P("|---|---|---|---|")
for label, inc in CRIT_CASES:
    _, _, K, _, wd = secular(A_B, D("0.1"), inc)
    c = cos(inc)
    P(f"| {label} | {g(todeg(inc))} | {g(5 * c * c - 1)} | {g(per_day(wd))} |")

sys.stdout.reconfigure(encoding="utf-8")
print("\n".join(out))

# ── C# 기준값 파일 ──
if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
    def c(x):
        if abs(x) < D(10) ** -30: return "0.0"
        mant, exp = format(x, ".17e").split("e")
        return mant + "e" + str(int(exp))
    L = []
    A = L.append
    A("// 자동 생성 파일 — 손으로 고치지 말 것.")
    A("// 생성: python docs/reference/m2_reference.py --cs <이 파일 경로>")
    A("// 근거: docs/m2-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
    A("public static class M2ReferenceData")
    A("{")
    A("    public sealed class AccelPoint")
    A("    {")
    A("        public string Name; public double Rx, Ry, Rz, Ax, Ay, Az;")
    A("    }")
    A("")
    A("    public static readonly AccelPoint[] AccelPoints =")
    A("    {")
    for pid, _, r in POINTS:
        a = j2_accel(r)
        A(f'        new AccelPoint {{ Name = "{pid}", Rx = {c(r[0])}, Ry = {c(r[1])}, Rz = {c(r[2])},')
        A(f"            Ax = {c(a[0])}, Ay = {c(a[1])}, Az = {c(a[2])} }},")
    A("    };")
    A("")
    A("    public sealed class SecularCase")
    A("    {")
    A("        public string Name; public double A, E, IncDeg, RaanDot, ArgpDot;   // rad/s")
    A("    }")
    A("")
    A("    public static readonly SecularCase[] Secular =")
    A("    {")
    for name, e, _ in ORBITS:
        s = SEC[name]
        A(f'        new SecularCase {{ Name = "{name}", A = {c(RP / (1 - e))}, E = {c(e) if e > 0 else "0.0"}, IncDeg = 51.6,')
        A(f"            RaanDot = {c(s[3])}, ArgpDot = {c(s[4])} }},")
    A("    };")
    A("")
    A(f"    public const double TropicalYearDays = {c(YEAR)};")
    A(f"    public const double SunRate = {c(SUN_RATE)};          // rad/s")
    A(f"    public const double SsoSemiMajorAxis = {c(A_SSO)};    // km")
    A(f"    public const double SsoInclination = {c(I_SSO)};      // rad")
    A(f"    public const double CriticalInclination = {c(I_CRIT)}; // rad")
    A("}")
    open(sys.argv[2], "w", encoding="utf-8-sig", newline="\r\n").write("\n".join(L) + "\n")
    print("C# 기준값 파일 생성:", sys.argv[2])
