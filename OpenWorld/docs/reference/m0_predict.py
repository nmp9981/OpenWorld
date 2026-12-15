# M0 예상값 재현: MathUtility·CoordinateSystemUtility·TimeUtility·KeplerEquation 을 double 연산 그대로 Python 으로 옮긴 복제본
# 실행: python -I -X utf8 m0_predict.py        (표본 10⁵개 시험이 있어 몇 분 걸린다)
# 목적: 정답지 5장의 「예상」 열을 만든다. 기준값이 아니다. 기준값은 m0_reference.py 와 ERFA 검사값이다.
# 주의: 복제본은 C# 과 같은 연산 순서를 따르게 썼지만, 받아쓰기 결과와 다르면 C# 쪽이 실제 값이다.
#       System.Math 대신 Python math 를 기준으로 쓴다(둘 다 C 런타임 libm 기반이라 같다고 가정, 미확인).
import math, os, random, re, struct
from decimal import Decimal as D, getcontext
getcontext().prec = 45

# ── MathUtility 복제 ──
PIO2_HI = 1.57079632673412561417e+00; PIO2_MID = 6.07710050650619224932e-11; PIO2_LO = 2.02226624879595063154e-21
TWO_OVER_PI = 0.63661977236758134308; PI = 3.14159265358979323846; PI_2 = 1.57079632679489661923
PI_4 = 0.78539816339744830962; PI_6 = 0.52359877559829887308; TanPi12 = 0.2679491924311227; InvSqrt3 = 0.57735026918962576451
F = {n: 1.0 / math.factorial(n) for n in range(2, 17)}
def trunc(x): return float(int(x))
def RoundToInt(x):
    i = int(x); d = x - i
    if d == 0: return i
    if d >= 0.5: return i + 1
    if d <= -0.5: return i - 1
    return i
def SinCore(r):
    r2 = r*r; r4 = r2*r2; r8 = r4*r4
    t3 = (r2*r)*F[3]; t5 = (r4*r)*F[5]; t7 = (r4*r2*r)*F[7]; t9 = (r8*r)*F[9]
    t11 = (r8*r2*r)*F[11]; t13 = (r8*r4*r)*F[13]; t15 = (r8*r4*r2*r)*F[15]
    return r - t3 + t5 - t7 + t9 - t11 + t13 - t15
def CosCore(r):
    r2 = r*r; r4 = r2*r2; r8 = r4*r4
    t2 = r2*F[2]; t4 = r4*F[4]; t6 = (r4*r2)*F[6]; t8 = r8*F[8]; t10 = (r8*r2)*F[10]
    t12 = (r8*r4)*F[12]; t14 = (r8*r4*r2)*F[14]; t16 = (r8*r8)*F[16]
    return 1.0 - t2 + t4 - t6 + t8 - t10 + t12 - t14 + t16
def _red(x):
    k = float(RoundToInt(x * TWO_OVER_PI))
    r = x - k*PIO2_HI; r -= k*PIO2_MID; r -= k*PIO2_LO
    return r, int(k) & 3
def Sin(x):
    r, q = _red(x)
    return (SinCore(r), CosCore(r), -SinCore(r), -CosCore(r))[q]
def Cos(x):
    r, q = _red(x)
    return (CosCore(r), -SinCore(r), -CosCore(r), SinCore(r))[q]
def Pow2(n): return struct.unpack('<d', struct.pack('<q', (n + 1023) << 52))[0]
def Sqrt(x):
    if x == 0: return 0.0
    k = 0; m = x
    while m >= 4.0: m *= 0.25; k += 1
    while m < 1.0: m *= 4.0; k -= 1
    y = 0.5 + 0.5*m
    for _ in range(5): y = 0.5*(y + m/y)
    return y * Pow2(k)
def ArkTan(x):
    sign = 1.0
    if x < 0: sign = -1.0; x = -x
    inv = False
    if x > 1.0: x = 1.0/x; inv = True
    sh = False
    if x > TanPi12: x = (x - InvSqrt3)/(1.0 + x*InvSqrt3); sh = True
    neg = -x*x; term = x; res = x
    for n in range(1, 14): term *= neg; res += term/(2*n+1)
    if sh: res += PI_6
    if inv: res = PI_2 - res
    return sign*res
def ArkTan2(y, x):
    if x == 0.0:
        return PI_2 if y > 0 else (-PI_2 if y < 0 else 0.0)
    a = ArkTan(y/x)
    if x > 0: return a
    if y >= 0: return a + PI
    return a - PI
def ArkSin(x):
    if x == 1: return PI_2
    if x == -1: return -PI_2
    return ArkTan(x / Sqrt(1 - x*x))
def ArkCos(x): return PI_2 - ArkSin(x)

# ── CoordinateSystemUtility 복제 ──
AS2R = 4.848136811095359935899141e-6; DMAS2R = 4.848136811095359935899141e-9; TWO_PI = 6.28318530717958647693
ERA_UT1 = 0.7790572732640; ERA_RATE = 1.00273781191135448
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Assets", "Common", "Utility", "CoorninarySystem", "CoordinateSystemUtility.cs"), encoding="utf-8-sig").read()
COEF = [tuple(float(v) for v in m.split(",")) for m in re.findall(r"new eraNut00b\(([^)]*)\)", src)]
assert len(COEF) == 77, len(COEF)
def matmul(a, b): return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def mat3(a, b):  # C# 연산 순서와 같게: a00*b00 + a01*b10 + a02*b20 (왼쪽부터 더함)
    return [[a[i][0]*b[0][j] + a[i][1]*b[1][j] + a[i][2]*b[2][j] for j in range(3)] for i in range(3)]
def R1(t): c, s = Cos(t), Sin(t); return [[1,0,0],[0,c,s],[0,-s,c]]
def R2(t): c, s = Cos(t), Sin(t); return [[c,0,-s],[0,1,0],[s,0,c]]
def R3(t): c, s = Cos(t), Sin(t); return [[c,s,0],[-s,c,0],[0,0,1]]
def ERA(tu):
    f = tu - math.floor(tu); rev = f + ERA_UT1 + (ERA_RATE - 1)*tu; rev -= math.floor(rev); return TWO_PI*rev
def FW(tt):
    T = tt/(86400.0*36525.0)
    g = -0.052928 + (10.556378 + (0.4932044 + (-0.00031238 + (-0.000002788 + 0.0000000260*T)*T)*T)*T)*T
    p = 84381.412819 + (-46.811016 + (0.0511268 + (0.00053289 + (-0.000000440 + -0.0000000176*T)*T)*T)*T)*T
    s = -0.041775 + (5038.481484 + (1.5584175 + (-0.00018522 + (-0.000026452 + -0.0000000148*T)*T)*T)*T)*T
    e = 84381.406 + (-46.836769 + (-0.0001831 + (0.00200340 + (-0.000000576 + -0.0000000434*T)*T)*T)*T)*T
    return g*AS2R, p*AS2R, s*AS2R, e*AS2R
def NUT(tt):
    T = tt/(86400.0*36525.0)
    l = math.fmod(485868.249036 + 1717915923.2178*T, 1296000.0)*AS2R
    lp = math.fmod(1287104.79305 + 129596581.0481*T, 1296000.0)*AS2R
    F = math.fmod(335779.526232 + 1739527262.8478*T, 1296000.0)*AS2R
    D = math.fmod(1072260.70369 + 1602961601.2090*T, 1296000.0)*AS2R
    Om = math.fmod(450160.398036 - 6962890.5431*T, 1296000.0)*AS2R
    dp = de = 0.0
    for c in reversed(COEF):
        nl, nlp, nf, nd, nom, ps, pst, pc, ec, ect, es = c
        arg = math.fmod(nl*l + nlp*lp + nf*F + nd*D + nom*Om, TWO_PI)
        sa, ca = Sin(arg), Cos(arg)
        dp += (ps + pst*T)*sa + pc*ca; de += (ec + ect*T)*ca + es*sa
    return dp*(AS2R/1e7) - 0.135*DMAS2R, de*(AS2R/1e7) + 0.388*DMAS2R
def FW2M(g, p, s, e): return mat3(mat3(mat3(R1(-e), R3(-s)), R1(p)), R3(g))
def NPB(tt):
    g, p, s, e = FW(tt); dp, de = NUT(tt); return FW2M(g, p, s + dp, e + de)
def C2IXYS(X, Y, s):
    E = ArkTan2(Y, X); d = ArkTan(Sqrt((X*X + Y*Y)/(1 - X*X - Y*Y)))
    return mat3(mat3(R3(-(E + s)), R2(d)), R3(E))
def S_APPROX(tt, X, Y):
    T = tt/(86400.0*36525.0); Om = math.fmod(450160.398036 - 6962890.5431*T, 1296000.0)*AS2R
    poly = 94.00 + (3808.65 + (-122.68 + (-72574.11 + (27.98 + 15.62*T)*T)*T)*T)*T
    per = -2640.73*Sin(Om) - 63.53*Sin(2.0*Om)
    return -X*Y/2.0 + (poly + per)*AS2R*1e-6
def CMAT(tt):
    n = NPB(tt); X, Y = n[2][0], n[2][1]; return C2IXYS(X, Y, S_APPROX(tt, X, Y)), X, Y
def W(xp, yp, tt):
    T = tt/(86400.0*36525.0); sp = -47e-6*T*AS2R
    return mat3(mat3(R1(-yp), R2(-xp)), R3(sp))
def C2T(tt, tu, xp, yp):
    C, _, _ = CMAT(tt); return mat3(W(xp, yp, tt), mat3(R3(ERA(tu)), C))
def secs(mjd): return (mjd + 2400000.5 - 2451545.0)*86400.0

# ── TimeUtility 복제 ──
def jd_cs(Y, M, Dd):   # TimeUtility.JulianDate 복제
    greg = Y > 1582 or (Y == 1582 and (M > 10 or (M == 10 and Dd >= 15)))
    Y = float(Y); M = float(M)
    if M <= 2: Y -= 1; M += 12
    A = math.floor(Y/100); B = 2 - A + math.floor(A/4) if greg else 0
    return math.floor(365.25*(Y + 4716)) + math.floor(30.6001*(M + 1)) + Dd + B - 1524.5
LEAP = [(1972,1,10),(1972,7,11),(1973,1,12),(1974,1,13),(1975,1,14),(1976,1,15),(1977,1,16),(1978,1,17),(1979,1,18),(1980,1,19),
        (1981,7,20),(1982,7,21),(1983,7,22),(1985,7,23),(1988,1,24),(1990,1,25),(1991,1,26),(1992,7,27),(1993,7,28),(1994,7,29),
        (1996,1,30),(1997,7,31),(1999,1,32),(2006,1,33),(2009,1,34),(2012,7,35),(2015,7,36),(2017,1,37)]
def dat(Y, M, D):
    key = Y*12 + M - 1
    for y, m, d in reversed(LEAP):
        if key >= y*12 + m - 1: return d
    raise ValueError
def s2000(Y, M, D, H, Mi, S): return (jd_cs(Y, M, D) - 2451545.0)*86400.0 + H*3600.0 + Mi*60.0 + S
def rnd(x, n):   # MathUtility.Round: (long) 버림 후 소수부 ≥ 0.5 면 올림(0에서 먼 쪽)
    n10 = 10.0**n; x10 = x*n10; i = int(x10); d = x10 - i
    if d == 0: return i/n10
    if d >= 0.5: i += 1
    elif d <= -0.5: i -= 1
    return i/n10
def jd2cal(jd, dec=3):
    jd5 = jd + 0.5; Z = math.floor(jd5); sod = rnd((jd5 - Z)*86400.0, dec)
    if sod >= 86400.0: Z += 1; sod -= 86400.0
    if Z < 2299161.0: A = Z
    else:
        al = math.floor((Z - 1867216.25)/36524.25); A = Z + 1 + al - math.floor(al/4)
    B = A + 1524; C = math.floor((B - 122.1)/365.25); Dp = math.floor(365.25*C); E = math.floor((B - Dp)/30.6001)
    day = int(B - Dp - math.floor(30.6001*E)); mon = int(E) - 1 if E < 14 else int(E) - 13; yr = int(C) - 4716 if mon > 2 else int(C) - 4715
    h = int(sod/3600); mi = int((sod - h*3600)/60); s = sod - h*3600 - mi*60
    return yr, mon, day, h, mi, s
def add(Y, M, D, n): c = jd2cal(jd_cs(Y, M, D) + n); return c[0], c[1], c[2]
def utc2tt(Y, M, D, H, Mi, S): return s2000(Y, M, D, H, Mi, S) + dat(Y, M, D) + 32.184
def tt2utc(tt):
    tai = tt - 32.184
    date = jd2cal((tai - 10)/86400.0 + 2451545.0); d = date[:3]
    while True:
        nx = add(*d, 1); start = s2000(*d, 0, 0, 0) + dat(*d); ln = 86400.0 + dat(*nx) - dat(*d); sod = tai - start
        if sod < 0: d = add(*d, -1)
        elif sod >= ln: d = nx
        else: break
    sec = rnd(sod, 3)
    if sec >= ln: n = add(*d, 1); return (*n, 0, 0, 0.0)
    if sec >= 86400.0: return (*d, 23, 59, 60.0 + (sec - 86400.0))
    h = int(sec/3600); mi = int((sec - h*3600)/60); return (*d, h, mi, sec - h*3600 - mi*60)
def diffsec(a, b): return s2000(*a) - s2000(*b)

# ── KeplerEquation·Anomaly 복제 ──
DBL_EPS = 2.220446049250313e-16
def WrapToPi(x):
    n = round(x / (2*PI))          # MathUtility.WrapToPi: 짝수 쪽 반올림(Python round 와 같음)
    return x - n*2*PI
def kepler(M, e, tol=1e-12, maxit=60):
    m = WrapToPi(M)
    if e == 0: return m, 0
    sign = -1.0 if m < 0 else 1.0; m = abs(m)
    x = m + e*Sin(m) if e < 0.8 else PI
    for i in range(maxit):
        f = x - e*Sin(x) - m; fp = 1 - e*Cos(x); dx = max(-1, min(1, f/fp)); x -= dx
        if abs(dx) < tol: return sign*x, i+1
        if abs(f) <= 4*DBL_EPS*(x+m): return sign*x, i+1
    return sign*x, -1
def e2nu(E, e): return 2*ArkTan2(Sqrt(1+e)*Sin(0.5*E), Sqrt(1-e)*Cos(0.5*E))
def nu2e(nu, e): return 2*ArkTan2(Sqrt(1-e)*Sin(0.5*nu), Sqrt(1+e)*Cos(0.5*nu))


# ── 판정용 도구 ──
def ordinal(v):
    b = struct.unpack('<q', struct.pack('<d', v))[0]
    return b if b >= 0 else -(b & 0x7fffffffffffffff)
def ulp_distance(a, b): return abs(ordinal(a) - ordinal(b))    # 두 double 사이에 있는 표현 가능한 수의 개수
def mx(a, b): return max(abs(a[i][j] - b[i][j]) for i in range(3) for j in range(3))
def as3(v): v = [float(x) for x in v]; return [v[0:3], v[3:6], v[6:9]]
def T3(a): return [[a[j][i] for j in range(3)] for i in range(3)]
def mv(a, v): return [a[i][0]*v[0] + a[i][1]*v[1] + a[i][2]*v[2] for i in range(3)]
def cross(a, b): return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
def atan_d(x):   # decimal atan: 반각 공식으로 |x| < 0.1 까지 줄인 뒤 급수
    k = 0
    while abs(x) > D("0.1"): x = x/(1 + (1 + x*x).sqrt()); k += 1
    s, t, n, x2 = D(0), x, 1, x*x
    while abs(t/n) > D(10)**-50: s += t/n; t *= -x2; n += 2
    return s * 2**k
PI_D = 4*atan_d(D(1))
def asin_d(x): x = D(x); return PI_D/2 if x == 1 else atan_d(x/(1 - x*x).sqrt())


def main():
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import m0_reference as R
    N = 100000
    print("## M0-01 (System.Math 대신 Python math 기준, 정수 ulp 거리, 표본 10⁵개, 시드 3개)")
    for seed in (1, 2, 3):
        g = random.Random(seed); row = []
        for name, f, ref, gen in (
                ("Sin[−2π,2π]", Sin, math.sin, lambda: g.uniform(-2*PI, 2*PI)),
                ("Cos[−2π,2π]", Cos, math.cos, lambda: g.uniform(-2*PI, 2*PI)),
                ("Sin[−1e4,1e4]", Sin, math.sin, lambda: g.uniform(-1e4, 1e4)),
                ("Cos[−1e4,1e4]", Cos, math.cos, lambda: g.uniform(-1e4, 1e4)),
                ("Sqrt[1e−10,1e10]", Sqrt, math.sqrt, lambda: 10**g.uniform(-10, 10))):
            w = wa = 0
            for _ in range(N):
                x = gen(); a, b = f(x), ref(x); w = max(w, ulp_distance(a, b)); wa = max(wa, abs(a - b))
            row.append(f"{name} {w} ulp (절대 {wa:.1e})")
        w = wa = 0
        for _ in range(N):
            th = g.uniform(-PI, PI); r = 10**g.uniform(-3, 5); y, x = r*math.sin(th), r*math.cos(th)
            a, b = ArkTan2(y, x), math.atan2(y, x); w = max(w, ulp_distance(a, b)); wa = max(wa, abs(a - b))
        row.append(f"ArkTan2 {w} ulp (절대 {wa:.1e})")
        print(f"  시드 {seed}: " + " | ".join(row))

    print("## M0-02 (decimal asin 기준, 상대오차, 표본 2×10⁴개)")
    g = random.Random(7); ws = wc = (0, 0)
    for _ in range(20000):
        th = math.radians(g.uniform(80, 90)); x = math.sin(th); ex = asin_d(x)
        rel = float(abs(D(ArkSin(x)) - ex)/ex); ws = max(ws, (rel, math.degrees(th)))
        th = math.radians(g.uniform(0, 10)); x = math.cos(th)
        if x < 1:
            ex = PI_D/2 - asin_d(x); rel = float(abs(D(ArkCos(x)) - ex)/ex); wc = max(wc, (rel, math.degrees(th)))
    print(f"  ArkSin θ∈[80°,90°] 최대 상대 {ws[0]:.2e} (θ={ws[1]:.5f}°)")
    print(f"  ArkCos θ∈[0°,10°]  최대 상대 {wc[0]:.2e} (θ={wc[1]:.5f}°)")

    print("## M0-03·04 (M 격자 1°, ν 격자 0.1°)")
    for e in (0.0, 0.1, 0.5, 0.9, 0.99):
        wr = wi = wn = 0
        for k in range(-180, 181):
            M = math.radians(k); E, it = kepler(M, e); wr = max(wr, abs(E - e*Sin(E) - WrapToPi(M))); wi = max(wi, it)
        for k in range(-1799, 1800):
            nu = math.radians(k/10); E = nu2e(nu, e); E2, _ = kepler(E - e*Sin(E), e); wn = max(wn, abs(e2nu(E2, e) - nu))
        print(f"  e={e}: 잔차 {wr:.1e} rad, 반복 최대 {wi}, ν 왕복 {wn:.1e} rad")

    print("## M0-05")
    w = 0
    for y, m, d, _ in R.JD_CASES:
        w = max(w, abs(float(D(jd_cs(y, m, float(d))) - R.jd_independent(y, m, d))))
    print(f"  최대 차 {w:.1e} 일")

    print("## M0-06·07")
    print(f"  TT − UTC (2017-01-01): 오차 {utc2tt(2017, 1, 1, 0, 0, 0) - s2000(2017, 1, 1, 0, 0, 0) - 69.184:.2e} s")
    cases = []
    for y, m, _ in LEAP[1:]:
        py, pm = (y, m - 1) if m > 1 else (y - 1, 12)
        last = 30 if pm == 6 else 31
        for S in (59.5, 60.0, 60.5, 60.999): cases.append((py, pm, last, 23, 59, S))
        for S in (0.0, 0.5): cases.append((y, m, 1, 0, 0, S))
    g = random.Random(11)
    for _ in range(1000):
        c = jd2cal(g.uniform(jd_cs(1972, 1, 1), jd_cs(2027, 6, 28))); cases.append((c[0], c[1], c[2], c[3], c[4], min(round(c[5], 3), 59.999)))
    w = 0
    for c in cases:
        b = tt2utc(utc2tt(*c))
        d = (abs(b[5] - c[5]) if b[:5] == c[:5] else 99.0) if c[5] >= 60 else abs(diffsec(b, c))
        w = max(w, d)
    print(f"  왕복 {len(cases)}건 최대 {w:.1e} s")

    print("## M0-08")
    for tu in R.ERA_TU: print(f"  Tu {tu}: 차 {float(D(ERA(float(tu))) - R.era(tu)):.2e} rad")
    print(f"  ERFA era00: 차 {ERA(2843.5) - float(R.ERFA['era00']['val']):.2e} rad")

    print("## M0-09 (ERFA 검사값 대비)")
    E = R.ERFA
    g4 = FW(float(R.mjd_to_tt_seconds(E['pfw06']['mjd'])))
    print("  pfw06: " + ", ".join(f"{k} {abs(v - float(E['pfw06'][k][0])):.1e}/{E['pfw06'][k][1]}" for k, v in zip(("gamb", "phib", "psib", "epsa"), g4)))
    print(f"  obl06: {abs(FW(float(R.mjd_to_tt_seconds(E['obl06']['mjd'])))[3] - float(E['obl06']['val'])):.1e}/{E['obl06']['tol']}")
    dp, de = NUT(float(R.mjd_to_tt_seconds(E['nut00b']['mjd'])))
    print(f"  nut00b: {abs(dp - float(E['nut00b']['dpsi'][0])):.1e}, {abs(de - float(E['nut00b']['deps'][0])):.1e}/1e-13")
    print(f"  fw2m: {mx(FW2M(*[float(v) for v in E['fw2m']['inp']]), as3(E['fw2m']['r'])):.1e}/1e-12")
    print(f"  c2ixys: {mx(C2IXYS(*[float(v) for v in E['c2ixys']['inp']]), as3(E['c2ixys']['r'])):.1e}/1e-12")
    q = E['pom00']; Wm = W(float(q['xp']), float(q['yp']), float(R.mjd_to_tt_seconds(q['mjd'])))
    print("  pom00(WMatrix): " + ", ".join(f"{abs(Wm[i//3][i%3] - float(q['r'][i][0])):.0e}/{q['r'][i][1]}" for i in range(9)))
    print(f"  sp00(WMatrix m01): {abs(W(0.0, 0.0, float(R.mjd_to_tt_seconds(E['sp00']['mjd'])))[0][1] - float(E['sp00']['val'])):.1e}/1e-12")
    t = E['c2tcio']; Mc = mat3(mat3(as3(t['rpom']), R3(float(t['era']))), as3(t['rc2i']))
    print(f"  c2tcio(W·R3·C 곱): {mx(Mc, as3(t['r'])):.1e}/1e-12")
    a = E['c2t06a']; ttsec = float(R.mjd_to_tt_seconds(a['mjd'])); u = tt2utc(ttsec)
    tu = (s2000(*u) + float(R.C2T_UT1_MINUS_UTC))/86400.0
    C, X, Y = CMAT(ttsec); Mf = mat3(W(float(a['xp']), float(a['yp']), ttsec), mat3(R3(ERA(tu)), C))
    print(f"  c2t06a(전체 경로, UTC {u[:5]} {u[5]:.3f}): {mx(Mf, as3(a['r'])):.1e}/1e-8")
    s = E['s06']; print(f"  s 근사식 − s06: {S_APPROX(ttsec, float(s['x']), float(s['y'])) - float(s['val']):.2e} rad (관찰)")

    print("## M0-10·11 (무작위 시각 10년·상태 10³개)")
    g = random.Random(5); wr = wv = wo = wd = 0
    WE = 7.292115146706979e-5
    for _ in range(1000):
        t = g.uniform(0, 10*365.25*86400); xp, yp, dut = g.uniform(-1e-6, 1e-6), g.uniform(-1e-6, 1e-6), g.uniform(-0.9, 0.9)
        u = tt2utc(t); Rm = R3(ERA((s2000(*u) + dut)/86400.0)); C, _, _ = CMAT(t); Wm = W(xp, yp, t)
        r = [g.uniform(-8000, 8000) for _ in range(3)]; v = [g.uniform(-8, 8) for _ in range(3)]
        rT = mv(Rm, mv(C, r)); vT = [p - q for p, q in zip(mv(Rm, mv(C, v)), cross([0, 0, WE], rT))]
        rI, vI = mv(Wm, rT), mv(Wm, vT)
        rT2, vT2 = mv(T3(Wm), rI), mv(T3(Wm), vI)
        rG = mv(T3(C), mv(T3(Rm), rT2)); vG = mv(T3(C), mv(T3(Rm), [p + q for p, q in zip(vT2, cross([0, 0, WE], rT2))]))
        wr = max(wr, math.dist(rG, r)/math.hypot(*r)); wv = max(wv, math.dist(vG, v)/math.hypot(*v))
        M = mat3(Wm, mat3(Rm, C)); I = mat3(T3(M), M)
        wo = max(wo, max(abs(I[i][j] - (i == j)) for i in range(3) for j in range(3)))
        det = (M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1]) - M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0]) + M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]))
        wd = max(wd, abs(det - 1))
    print(f"  왕복 위치 상대 {wr:.1e}, 속도 상대 {wv:.1e}, RᵀR − I {wo:.1e}, |det − 1| {wd:.1e}")


if __name__ == "__main__":
    main()
