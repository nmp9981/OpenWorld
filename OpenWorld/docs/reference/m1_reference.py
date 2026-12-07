# M1 정답지 기준값 계산: decimal 40자리 + double 비교
import math
from decimal import Decimal as D, getcontext
getcontext().prec = 45

def pi():
    # Machin: pi = 16 atan(1/5) - 4 atan(1/239)
    return 16 * atan_series(D(1) / 5) - 4 * atan_series(D(1) / 239)

def atan_series(x):
    s, t, n, x2 = D(0), x, 1, x * x
    while True:
        term = t / n
        if abs(term) < D(10) ** -50: break
        s += term; t *= -x2; n += 2
    return s

PI = pi()

def sin(x):
    x = x % (2 * PI)
    s, t, n = D(0), x, 1
    while abs(t) > D(10) ** -50:
        s += t; t = -t * x * x / ((n + 1) * (n + 2)); n += 2
    return s

def cos(x):
    return sin(x + PI / 2)

def atan(x):
    # 범위 축소: atan(x) = 2 atan(x / (1 + sqrt(1+x^2))) 를 |x| < 0.1 될 때까지
    k = 0
    while abs(x) > D("0.1"):
        x = x / (1 + (1 + x * x).sqrt()); k += 1
    return atan_series(x) * (2 ** k)

def atan2(y, x):
    if x > 0: return atan(y / x)
    if x < 0: return atan(y / x) + (PI if y >= 0 else -PI)
    return PI / 2 if y > 0 else -PI / 2

def deg(x): return x * PI / 180
def todeg(x): return x * 180 / PI

MU = D("398600.4418")
RE = D("6378.1363")
RP = RE + 400
TEND = D(86400)

def rot(raan, inc, argp, vec):
    # R = R3(raan) R1(inc) R3(argp)  (OrbitConverter.ToState 와 같은 능동 회전)
    def R3(t, v):
        c, s = cos(t), sin(t); return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])
    def R1(t, v):
        c, s = cos(t), sin(t); return (v[0], c * v[1] - s * v[2], s * v[1] + c * v[2])
    return R3(raan, R1(inc, R3(argp, vec)))

def state(a, e, inc, raan, argp, nu):
    p = a * (1 - e * e)
    r = p / (1 + e * cos(nu))
    k = (MU / p).sqrt()
    rp = (r * cos(nu), r * sin(nu), D(0))
    vp = (-k * sin(nu), k * (e + cos(nu)), D(0))
    return rot(raan, inc, argp, rp), rot(raan, inc, argp, vp)

def kepler(M, e, log):
    # 기존 KeplerEquation 과 같은 초기값 규칙: e<0.8 이면 M + e sin M
    m = M % (2 * PI)
    if m > PI: m -= 2 * PI
    sign = -1 if m < 0 else 1; m = abs(m)
    x = m + e * sin(m) if e < D("0.8") else PI
    for i in range(1, 60):
        f = x - e * sin(x) - m
        fp = 1 - e * cos(x)
        dx = f / fp
        log.append((i, x, f, dx))
        x -= dx
        if abs(dx) < D(10) ** -40: break
    return sign * x

def nu_from_E(E, e):
    return 2 * atan2((1 + e).sqrt() * sin(E / 2), (1 - e).sqrt() * cos(E / 2))

def norm(v): return (v[0] ** 2 + v[1] ** 2 + v[2] ** 2).sqrt()
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def dot(a, b): return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]

INC, RAAN = deg(D("51.6")), deg(D(30))
ORBITS = [
    ("ORB-A", D(0),     D(0)),            # 원궤도: ω 정의 안 됨 → 0 으로 둠
    ("ORB-B", D("0.1"), deg(D(45))),
    ("ORB-C", D("0.7"), deg(D(45))),
]

def g(x, n=15):
    """유효숫자 n 자리. 0 근처(1e-30 미만)는 0 으로 표기."""
    if abs(x) < D(10) ** -30: return "0"
    return format(float(x), ".%dg" % n) if n <= 16 else format(x, ".%dg" % n)

def wrap360(x):
    # Decimal 의 % 는 피제수 부호를 따르므로 음수면 360 을 더한다
    x = todeg(x) % 360
    if x < 0: x += 360
    return x

out = []
P = out.append
P("### 표 1. 궤도 상수\n")
P("| 양 | 단위 | ORB-A | ORB-B | ORB-C |"); P("|---|---|---|---|---|")
rows = {}
for name, e, argp in ORBITS:
    a = RP / (1 - e); p = a * (1 - e * e); n = (MU / a ** 3).sqrt()
    ra = a * (1 + e)
    rows[name] = [a, p, n, 2 * PI / n, -MU / (2 * a), (MU * p).sqrt(), RP, ra,
                  (MU * (2 / RP - 1 / a)).sqrt(), (MU * (2 / ra - 1 / a)).sqrt(), TEND * n / (2 * PI)]
labels = [("a", "km"), ("p", "km"), ("n", "rad/s"), ("T", "s"), ("ε", "km²/s²"), ("‖h‖", "km²/s"),
          ("r_p", "km"), ("r_a", "km"), ("v_p", "km/s"), ("v_a", "km/s"), ("1일 주기 수", "-")]
for i, (l, u) in enumerate(labels):
    P(f"| {l} | {u} | " + " | ".join(g(rows[k][i]) for k, _, _ in ORBITS) + " |")

P("\n### 표 2. 초기 상태 (t = 0, ν₀ = 0) — GCRS\n")
P("| 궤도 | 성분 | x | y | z |"); P("|---|---|---|---|---|")
for name, e, argp in ORBITS:
    a = RP / (1 - e); p = a * (1 - e * e)
    r0, v0 = state(a, e, INC, RAAN, argp, D(0))
    hv = cross(r0, v0)
    P(f"| {name} | r₀ [km] | " + " | ".join(g(c) for c in r0) + " |")
    P(f"| {name} | v₀ [km/s] | " + " | ".join(g(c) for c in v0) + " |")
    P(f"| {name} | h [km²/s] | " + " | ".join(g(c) for c in hv) + " |")

P("\n### 표 3. 검사점 해석해 — GCRS\n")
P("| 궤도 | 검사점 | t [s] | M [°] | E [°] | ν [°] | ‖r‖ [km] |"); P("|---|---|---|---|---|---|---|")
vec_rows = []
newton = {}
for name, e, argp in ORBITS:
    a = RP / (1 - e); n = (MU / a ** 3).sqrt()
    for label, M, t in [("M = 90°", PI / 2, None), ("M = 180°", PI, None), ("t = 1일", None, TEND)]:
        if t is None: t = M / n
        else: M = n * t
        log = []
        E = kepler(M, e, log) if e > 0 else M
        nu = nu_from_E(E, e) if e > 0 else E
        r, v = state(a, e, INC, RAAN, argp, nu)
        P(f"| {name} | {label} | {g(t)} | {g(wrap360(M))} | {g(wrap360(E))} | {g(wrap360(nu))} | {g(norm(r))} |")
        vec_rows.append((name, label, r, v))
        if label == "t = 1일" and e > 0:
            m = M % (2 * PI); mm = m - 2 * PI if m > PI else m
            newton[name] = (mm, log)

P("\n### 표 4. 검사점 상태벡터 — GCRS\n")
P("| 궤도 | 검사점 | 성분 | x | y | z |"); P("|---|---|---|---|---|---|")
for name, label, r, v in vec_rows:
    P(f"| {name} | {label} | r [km] | " + " | ".join(g(c) for c in r) + " |")
    P(f"| {name} | {label} | v [km/s] | " + " | ".join(g(c) for c in v) + " |")

P("\n### 표 5. t = 1일 케플러 방정식 뉴턴 반복\n")
for name, (mm, log) in newton.items():
    P(f"**{name}** — 감싼 평균이각 m = {g(todeg(mm))}° → 부호 {'−' if mm < 0 else '+'}, abs(m) = {g(abs(mm))} rad 로 풀이\n")
    P("| 반복 | x [rad] | f = x − e·sin x − abs(m) | dx = f / f′ |"); P("|---|---|---|---|")
    for i, x, ff, dx in log:
        if abs(dx) < D(10) ** -30: break
        P(f"| {i} | {g(x, 17)} | {g(ff, 6)} | {g(dx, 6)} |")
    Econv = log[-1][1] - log[-1][3]
    sign_txt = "−" if mm < 0 else ""
    E_deg = wrap360(-Econv if mm < 0 else Econv)
    P(f"\n수렴값 x = {g(Econv, 17)} rad → E = {sign_txt}x = {g(E_deg)}° (0~360° 표기)\n")

import sys
sys.stdout.reconfigure(encoding="utf-8")
print("\n".join(out))

# ── C# 기준값 파일 생성: python m1_reference.py --cs <출력경로> ──
if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
    def c(x):
        # 17 유효숫자 = double 왕복에 충분한 자릿수
        if abs(x) < D(10) ** -30: return "0.0"
        mant, exp = format(x, ".17e").split("e")
        return mant + "e" + str(int(exp))
    L = []
    A = L.append
    A("// 자동 생성 파일 — 손으로 고치지 말 것.")
    A("// 생성: python docs/reference/m1_reference.py --cs <이 파일 경로>")
    A("// 근거: docs/m1-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
    A("public static class M1ReferenceData")
    A("{")
    A("    public const double Mu = 398600.4418;")
    A("    public const double PerigeeRadius = 6778.1363;")
    A("    public const double InclinationDeg = 51.6;")
    A("    public const double RaanDeg = 30.0;")
    A("    public const double OneDay = 86400.0;")
    A("")
    A("    public sealed class Checkpoint")
    A("    {")
    A("        public string Label; public double Time;")
    A("        public double Rx, Ry, Rz, Vx, Vy, Vz;")
    A("    }")
    A("")
    A("    public sealed class OrbitCase")
    A("    {")
    A("        public string Name; public double E; public double ArgpDeg;")
    A("        public double A, P, N, Period, Energy, AngMom;")
    A("        public double R0x, R0y, R0z, V0x, V0y, V0z;")
    A("        public double Hx, Hy, Hz;")
    A("        public Checkpoint[] Checkpoints;")
    A("    }")
    A("")
    A("    public static readonly OrbitCase[] Cases =")
    A("    {")
    for name, e, argp in ORBITS:
        a = RP / (1 - e); p = a * (1 - e * e); n = (MU / a ** 3).sqrt()
        r0, v0 = state(a, e, INC, RAAN, argp, D(0)); hv = cross(r0, v0)
        A("        new OrbitCase")
        A("        {")
        A(f'            Name = "{name}", E = {c(e) if e > 0 else "0.0"}, ArgpDeg = {"45.0" if e > 0 else "0.0"},')
        A(f"            A = {c(a)}, P = {c(p)}, N = {c(n)},")
        A(f"            Period = {c(2 * PI / n)}, Energy = {c(-MU / (2 * a))}, AngMom = {c((MU * p).sqrt())},")
        A(f"            R0x = {c(r0[0])}, R0y = {c(r0[1])}, R0z = {c(r0[2])},")
        A(f"            V0x = {c(v0[0])}, V0y = {c(v0[1])}, V0z = {c(v0[2])},")
        A(f"            Hx = {c(hv[0])}, Hy = {c(hv[1])}, Hz = {c(hv[2])},")
        A("            Checkpoints = new Checkpoint[]")
        A("            {")
        for label, M, t in [("M=90deg", PI / 2, None), ("M=180deg", PI, None), ("t=1day", None, TEND)]:
            if t is None: t = M / n
            else: M = n * t
            log = []
            E = kepler(M, e, log) if e > 0 else M
            nu = nu_from_E(E, e) if e > 0 else E
            r, v = state(a, e, INC, RAAN, argp, nu)
            A(f'                new Checkpoint {{ Label = "{label}", Time = {c(t)},')
            A(f"                    Rx = {c(r[0])}, Ry = {c(r[1])}, Rz = {c(r[2])},")
            A(f"                    Vx = {c(v[0])}, Vy = {c(v[1])}, Vz = {c(v[2])} }},")
        A("            }")
        A("        },")
    A("    };")
    A("}")
    open(sys.argv[2], "w", encoding="utf-8-sig", newline="\r\n").write("\n".join(L) + "\n")
    print("C# 기준값 파일 생성:", sys.argv[2])
