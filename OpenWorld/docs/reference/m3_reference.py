# M3 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python m3_reference.py            → 정답지 3장 표(마크다운)를 출력
#       python m3_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# 삼각함수·π 는 m1_reference.py 와 같은 급수 구현을 쓴다.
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


PI = 16 * atan_series(D(1) / 5) - 4 * atan_series(D(1) / 239)


def sin(x):
    x = x % (2 * PI)
    s, t, n = D(0), x, 1
    while abs(t) > D(10) ** -50:
        s += t; t = -t * x * x / ((n + 1) * (n + 2)); n += 2
    return s


def cos(x): return sin(x + PI / 2)


def atan(x):
    k = 0
    while abs(x) > D("0.1"):
        x = x / (1 + (1 + x * x).sqrt()); k += 1
    return atan_series(x) * (2 ** k)


def atan2(y, x):
    if x > 0: return atan(y / x)
    if x < 0: return atan(y / x) + (PI if y >= 0 else -PI)
    return PI / 2 if y > 0 else (-PI / 2 if y < 0 else D(0))


def deg(x): return x * PI / 180
def todeg(x): return x * 180 / PI
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def norm(v): return dot(v, v).sqrt()
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


# ── 상수 (Q-01: 지상국 WGS84, 궤도 EGM2008) ──
A = D("6378.137")
F = 1 / D("298.257223563")
E2 = F * (2 - F)
B = A * (1 - F)
MU = D("398600.4418")
RE = D("6378.1363")
WE = D("7.292115146706979e-5")

# ── 지상국 (M3-01, Q-30) ──
PHI, LAM, H = deg(D(36)), deg(D(127)), D(0)
USER_HAND = (D("-3108.98"), D("4125.75"), D("3728.19"))

# ── 위성 궤적 (Q-34): ORB-A 해석해 + 단순 지구 회전 R3(ωₑ t), θ₀ = 0 ──
A_ORB = RE + 400
INC, RAAN = deg(D("51.6")), deg(D(30))
T_CASE = D(13150)                     # M3-07 기준 시각 [s]
PASS = (D(12890), D(13520))           # M3-09 탐색 구간 [s] (고각 > 0 인 통과)


def geodetic_to_ecef(phi, lam, h):
    n = A / (1 - E2 * sin(phi) ** 2).sqrt()
    return ((n + h) * cos(phi) * cos(lam), (n + h) * cos(phi) * sin(lam), (n * (1 - E2) + h) * sin(phi)), n


def enu_basis(phi, lam):
    e = (-sin(lam), cos(lam), D(0))
    n = (-sin(phi) * cos(lam), -sin(phi) * sin(lam), cos(phi))
    u = (cos(phi) * cos(lam), cos(phi) * sin(lam), sin(phi))
    return e, n, u


def inertial(t):
    """ORB-A (원궤도, ω = 0, ν₀ = 0) 의 관성계 상태. R = R3(Ω) R1(i)"""
    nn = (MU / A_ORB ** 3).sqrt()
    u = nn * t
    vc = (MU / A_ORB).sqrt()
    rp = (A_ORB * cos(u), A_ORB * sin(u), D(0))
    vp = (-vc * sin(u), vc * cos(u), D(0))
    def rot(p):
        x, y, z = p
        c, s = cos(INC), sin(INC); y, z = c * y - s * z, s * y + c * z
        c, s = cos(RAAN), sin(RAAN); return (c * x - s * y, s * x + c * y, z)
    return rot(rp), rot(vp)


def to_ecef(r, v, t):
    """r_E = R3(θ) r_I (좌표축 회전), v_E = R3(θ) v_I − ω × r_E, θ = ωₑ t"""
    th = WE * t
    c, s = cos(th), sin(th)
    re = (c * r[0] + s * r[1], -s * r[0] + c * r[1], r[2])
    vr = (c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2])
    return re, (vr[0] + WE * re[1], vr[1] - WE * re[0], vr[2]), th


STATION, N_ST = geodetic_to_ecef(PHI, LAM, H)
EB, NB, UB = enu_basis(PHI, LAM)


def observe(t):
    ri, vi = inertial(t)
    re, ve, th = to_ecef(ri, vi, t)
    d = sub(re, STATION)
    rho = norm(d)
    e, n, u = dot(d, EB), dot(d, NB), dot(d, UB)
    az = atan2(e, n)
    if az < 0: az += 2 * PI
    el = atan2(u, (e * e + n * n).sqrt())
    rr = dot(d, ve) / rho
    return dict(ri=ri, vi=vi, th=th, re=re, ve=ve, d=d, enu=(e, n, u), rho=rho, az=az, el=el, rr=rr)


def tca():
    """ρ̇ = 0 근을 이분법으로 찾는다 (통과 구간 안에서 ρ̇ 가 − → + 로 바뀜)"""
    lo, hi = D(13150), D(13250)
    for _ in range(200):
        mid = (lo + hi) / 2
        if observe(mid)["rr"] < 0: lo = mid
        else: hi = mid
        if hi - lo < D(10) ** -15: break
    return (lo + hi) / 2


def g(x, n=15):
    if abs(x) < D(10) ** -30: return "0"
    return format(float(x), ".%dg" % n) if n <= 16 else format(x, ".%dg" % n)


OBS = observe(T_CASE)
T_TCA = tca()
OBS_TCA = observe(T_TCA)

out = []
P = out.append
P("### 표 1. 지상국 (M3-01, φ = 36°, λ = 127°, h = 0, WGS84)\n")
P("| 양 | 단위 | 값 |"); P("|---|---|---|")
for label, unit, val in [("e² = f(2 − f)", "-", E2), ("b = a(1 − f)", "km", B), ("sin φ", "-", sin(PHI)),
                         ("N = a / √(1 − e² sin²φ)", "km", N_ST),
                         ("x = (N + h) cos φ cos λ", "km", STATION[0]), ("y = (N + h) cos φ sin λ", "km", STATION[1]),
                         ("z = (N(1 − e²) + h) sin φ", "km", STATION[2]), ("‖r‖", "km", norm(STATION))]:
    P(f"| {label} | {unit} | {g(val)} |")
P("\n사용자 손계산 (−3108.98, 4125.75, 3728.19) km와의 차이: "
  + ", ".join(g(USER_HAND[i] - STATION[i], 4) for i in range(3)) + " km")

P("\n### 표 2. 지상국 지평 기저 (ECEF 성분)\n")
P("| 기저 | x | y | z |"); P("|---|---|---|---|")
for name, v in [("Ê (동)", EB), ("N̂ (북)", NB), ("Û (천정)", UB)]:
    P(f"| {name} | " + " | ".join(g(c) for c in v) + " |")

P(f"\n### 표 3. 관측 기준 사례 (M3-07, ORB-A, t = {T_CASE} s)\n")
P("| 양 | 단위 | x | y | z |"); P("|---|---|---|---|---|")
P("| r 관성계 | km | " + " | ".join(g(c) for c in OBS["ri"]) + " |")
P("| v 관성계 | km/s | " + " | ".join(g(c) for c in OBS["vi"]) + " |")
P("| r ECEF | km | " + " | ".join(g(c) for c in OBS["re"]) + " |")
P("| v ECEF | km/s | " + " | ".join(g(c) for c in OBS["ve"]) + " |")
P("| ρ = r − r_st (ECEF) | km | " + " | ".join(g(c) for c in OBS["d"]) + " |")
P("| ρ (E, N, U) | km | " + " | ".join(g(c) for c in OBS["enu"]) + " |")
P("\n| 양 | 단위 | 값 |"); P("|---|---|---|")
for label, unit, val in [("θ = ωₑ t", "rad", OBS["th"]), ("θ", "°", todeg(OBS["th"])),
                         ("거리 ρ", "km", OBS["rho"]), ("방위각 Az", "°", todeg(OBS["az"])),
                         ("고각 El", "°", todeg(OBS["el"])), ("거리변화율 ρ̇", "km/s", OBS["rr"])]:
    P(f"| {label} | {unit} | {g(val)} |")

P("\n### 표 4. 최근접 시각 (M3-09, 참고값)\n")
P("| 양 | 단위 | 값 |"); P("|---|---|---|")
for label, unit, val in [("TCA (ρ̇ = 0 근)", "s", T_TCA), ("최단 거리", "km", OBS_TCA["rho"]),
                         ("TCA 고각", "°", todeg(OBS_TCA["el"])), ("TCA 방위각", "°", todeg(OBS_TCA["az"]))]:
    P(f"| {label} | {unit} | {g(val)} |")

sys.stdout.reconfigure(encoding="utf-8")
print("\n".join(out))

if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
    def c(x):
        if abs(x) < D(10) ** -30: return "0.0"
        mant, exp = format(x, ".17e").split("e")
        return mant + "e" + str(int(exp))
    L = []
    W = L.append
    W("// 자동 생성 파일 — 손으로 고치지 말 것.")
    W("// 생성: python docs/reference/m3_reference.py --cs <이 파일 경로>")
    W("// 근거: docs/m3-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
    W("public static class M3ReferenceData")
    W("{")
    W("    public const double StationLatDeg = 36.0, StationLonDeg = 127.0, StationHeight = 0.0;")
    W(f"    public const double StationX = {c(STATION[0])}, StationY = {c(STATION[1])}, StationZ = {c(STATION[2])};")
    W("    public const double HandX = -3108.98, HandY = 4125.75, HandZ = 3728.19;   // 사용자 손계산")
    W(f"    public const double PolarRadius = {c(B)};")
    W("")
    W(f"    public const double CaseTime = {c(T_CASE)};")
    W(f"    public const double CaseRx = {c(OBS['re'][0])}, CaseRy = {c(OBS['re'][1])}, CaseRz = {c(OBS['re'][2])};")
    W(f"    public const double CaseVx = {c(OBS['ve'][0])}, CaseVy = {c(OBS['ve'][1])}, CaseVz = {c(OBS['ve'][2])};")
    W(f"    public const double CaseRange = {c(OBS['rho'])};")
    W(f"    public const double CaseAzimuth = {c(OBS['az'])};     // rad")
    W(f"    public const double CaseElevation = {c(OBS['el'])};   // rad")
    W(f"    public const double CaseRangeRate = {c(OBS['rr'])};   // km/s")
    W("")
    W(f"    public const double TcaTime = {c(T_TCA)};")
    W(f"    public const double TcaRange = {c(OBS_TCA['rho'])};")
    W("}")
    open(sys.argv[2], "w", encoding="utf-8-sig", newline="\r\n").write("\n".join(L) + "\n")
    print("C# 기준값 파일 생성:", sys.argv[2])
