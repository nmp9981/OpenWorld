# M4 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python m4_reference.py            → 정답지 3장 표(마크다운)를 출력
#       python m4_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# 삼각함수·π 는 m1·m3_reference.py 와 같은 급수 구현을 쓴다.
# 통계 구간(카이제곱 분위수)만 float 로 계산한다. 판정 경계라서 6자리면 충분하다.
import sys, math, time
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
def deg(x): return x * PI / 180


# ── 상수 (M2·M3 와 같음) ──
A84 = D("6378.137")
F84 = 1 / D("298.257223563")
E2 = F84 * (2 - F84)
MU = D("398600.4418")
RE = D("6378.1363")
J2 = D("1.08262668e-3")
WE = D("7.292115146706979e-5")

# ── 쌍둥이 실험 조건 (Q-45, 12-13) ──
A_ORB = RE + 400
INC, RAAN = deg(D("51.6")), deg(D(30))
STEP = D(10)                  # 적분 스텝 = 관측 간격 [s] (Q-42)
SPAN = D(86400)               # 호 길이 [s]
MASK_DEG = D(10)              # 고각 문턱 [°]
SIG_RHO = D("0.010")          # 거리 잡음 σ [km]
SIG_ANG = deg(D("0.01"))      # 방위각·고각 잡음 σ [rad]
GUESS_DR = (D(1), D(-1), D(1))                       # 초기값 위치 오차 [km]
GUESS_DV = (D("1e-3"), D("-1e-3"), D("1e-3"))        # 초기값 속도 오차 [km/s]
GRAD_POINT = (D(3000), D(-4000), D(5000))            # J2 기울기 기준점 [km]


# ── 참값 초기 상태: ORB-A 승교점 (M1 과 같음) ──
def initial_state():
    vc = (MU / A_ORB).sqrt()
    cO, sO, ci, si = cos(RAAN), sin(RAAN), cos(INC), sin(INC)
    return [A_ORB * cO, A_ORB * sO, D(0), -vc * sO * ci, vc * cO * ci, vc * si]


# ── 운동 방정식과 기울기 ──
def accel(r, j2):
    x, y, z = r
    r2 = x * x + y * y + z * z
    rn = r2.sqrt()
    c0 = -MU / (r2 * rn)
    k = -D("1.5") * j2 * MU * RE * RE / (r2 * r2 * rn)
    q = 1 - 5 * z * z / r2
    return [c0 * x + k * q * x, c0 * y + k * q * y, c0 * z + k * (q * z + 2 * z)]


def gradient(r, j2):
    """∂a/∂r (3×3, 행 i = 가속도 성분, 열 j = 위치 성분). 2장 식 (2.4)·(2.5)"""
    x, y, z = r
    r2 = x * x + y * y + z * z
    rn = r2.sqrt()
    m3 = MU / (r2 * rn)
    s = z * z / r2
    kp = -D("1.5") * j2 * MU * RE * RE / (r2 * r2 * rn)     # k / r⁵
    p = (x, y, z)
    G = [[D(0)] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(3):
            g2 = m3 * (3 * p[i] * p[j] / r2 - (1 if i == j else 0))
            if i < 2 and j < 2:
                gj = kp * ((1 - 5 * s) * (1 if i == j else 0) + (35 * s - 5) * p[i] * p[j] / r2)
            elif i == 2 and j == 2:
                gj = kp * (3 - 30 * s + 35 * s * s)
            else:
                gj = kp * (35 * s - 15) * p[i] * p[j] / r2
            G[i][j] = g2 + gj
    return G


def deriv(s, j2):
    r, v = s[0:3], s[3:6]
    a = accel(r, j2)
    G = gradient(r, j2)
    out = v + a
    # Φ̇ = AΦ, A = [[0, I], [G, 0]] → 위 3행 = Φ 아래 3행, 아래 3행 = G · Φ 위 3행
    phi = s[6:]
    for row in range(3):
        out += phi[(row + 3) * 6:(row + 4) * 6]
    for row in range(3):
        for col in range(6):
            out.append(G[row][0] * phi[col] + G[row][1] * phi[6 + col] + G[row][2] * phi[12 + col])
    return out


def rk4(s, h, j2):
    k1 = deriv(s, j2)
    k2 = deriv([s[i] + h / 2 * k1[i] for i in range(42)], j2)
    k3 = deriv([s[i] + h / 2 * k2[i] for i in range(42)], j2)
    k4 = deriv([s[i] + h * k3[i] for i in range(42)], j2)
    return [s[i] + h / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) for i in range(42)]


def identity6():
    return [D(1) if i == j else D(0) for i in range(6) for j in range(6)]


def det(M):
    """가우스 소거 (부분 피벗) 로 행렬식"""
    n = len(M); A = [row[:] for row in M]; d = D(1)
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(A[r][c]))   # 피벗 행: 열 c 에서 절댓값 최대
        if p != c: A[c], A[p] = A[p], A[c]; d = -d
        d *= A[c][c]
        for r in range(c + 1, n):
            f = A[r][c] / A[c][c]
            for k in range(c, n): A[r][k] -= f * A[c][k]
    return d


def cholesky_inverse(M):
    n = len(M); L = [[D(0)] * n for _ in range(n)]
    for i in range(n):
        for j in range(i + 1):
            s = M[i][j] - sum(L[i][k] * L[j][k] for k in range(j))
            L[i][j] = s.sqrt() if i == j else s / L[j][j]
    # L⁻¹ (아래삼각) → P = L⁻ᵀ L⁻¹
    Li = [[D(0)] * n for _ in range(n)]
    for i in range(n):
        Li[i][i] = 1 / L[i][i]
        for j in range(i):
            Li[i][j] = -sum(L[i][k] * Li[k][j] for k in range(j, i)) / L[i][i]
    return [[sum(Li[k][i] * Li[k][j] for k in range(max(i, j), n)) for j in range(n)] for i in range(n)]


# ── 지상국과 관측 (M3 와 같음) ──
PHI, LAM = deg(D(36)), deg(D(127))
N_ST = A84 / (1 - E2 * sin(PHI) ** 2).sqrt()
STATION = (N_ST * cos(PHI) * cos(LAM), N_ST * cos(PHI) * sin(LAM), N_ST * (1 - E2) * sin(PHI))
EB = (-sin(LAM), cos(LAM), D(0))
NB = (-sin(PHI) * cos(LAM), -sin(PHI) * sin(LAM), cos(PHI))
UB = (cos(PHI) * cos(LAM), cos(PHI) * sin(LAM), sin(PHI))
TAN_MASK = sin(deg(MASK_DEG)) / cos(deg(MASK_DEG))


def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def enu_of(r_inertial, c, s):
    """r_E = R3(θ) r_I, d = r_E − r_st, (e, n, u) = 지평 성분. c = cos θ, s = sin θ"""
    x, y, z = r_inertial
    re = (c * x + s * y, -s * x + c * y, z)
    d = (re[0] - STATION[0], re[1] - STATION[1], re[2] - STATION[2])
    return dot(d, EB), dot(d, NB), dot(d, UB), re


def partials_enu(e, n, u):
    """∂(ρ, Az, El)/∂(e, n, u), 2장 식 (2.8)"""
    hz2 = e * e + n * n
    hz = hz2.sqrt()
    rho2 = hz2 + u * u
    rho = rho2.sqrt()
    return [[e / rho, n / rho, u / rho],
            [n / hz2, -e / hz2, D(0)],
            [-e * u / (rho2 * hz), -n * u / (rho2 * hz), hz / rho2]]


def partials_inertial(e, n, u, c, s):
    """∂(ρ, Az, El)/∂r_I = ∂/∂(e,n,u) · [Ê; N̂; Û] · R3(θ)"""
    Pe = partials_enu(e, n, u)
    B = [[sum(Pe[i][k] * (EB, NB, UB)[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    R = [[c, s, D(0)], [-s, c, D(0)], [D(0), D(0), D(1)]]
    return [[sum(B[i][k] * R[k][j] for k in range(3)) for j in range(3)] for i in range(3)], B


# ── 계산 ──
def run_truth(j2, collect):
    """RK4 STEP 로 SPAN 까지 상태 + Φ 적분. collect=True 면 관측 시각마다 정보를 모은다."""
    s = initial_state() + identity6()
    th1 = WE * STEP
    c1, s1 = cos(th1), sin(th1)
    c, sn = D(1), D(0)            # θ_k = k ωₑ STEP 의 cos, sin (회전 점화식)
    nsteps = int(SPAN / STEP)
    epochs, min_margin = [], None
    for k in range(nsteps + 1):
        if collect:
            e, n, u, _ = enu_of(s[0:3], c, sn)
            hz = (e * e + n * n).sqrt()
            # 고각 > 10° ⟺ u > hz tan 10°. 문턱 여유는 각도로 바꿔 기록 (float 충분)
            el = math.degrees(math.atan2(float(u), float(hz)))
            margin = abs(el - float(MASK_DEG))
            if min_margin is None or margin < min_margin: min_margin = margin
            if u > hz * TAN_MASK:
                epochs.append((k, e, n, u, c, sn, s[6:]))
        if k < nsteps:
            s = rk4(s, STEP, j2)
            c, sn = c * c1 - sn * s1, sn * c1 + c * s1
    return s, epochs, min_margin


def normal_matrix(epochs):
    w = (1 / SIG_RHO ** 2, 1 / SIG_ANG ** 2, 1 / SIG_ANG ** 2)
    N = [[D(0)] * 6 for _ in range(6)]
    for (k, e, n, u, c, sn, phi) in epochs:
        Hr, _ = partials_inertial(e, n, u, c, sn)
        # H_x = [H_r, 0] Φ  (1×6 행 3개)
        Hx = [[sum(Hr[i][m] * phi[m * 6 + j] for m in range(3)) for j in range(6)] for i in range(3)]
        for i in range(3):
            for a in range(6):
                for b in range(6):
                    N[a][b] += w[i] * Hx[i][a] * Hx[i][b]
    return N


def chi2_cdf(x, k):
    """정칙화 하부 불완전 감마 P(k/2, x/2). 급수 또는 연분수 (float)"""
    a, x = k / 2.0, x / 2.0
    if x <= 0: return 0.0
    if x < a + 1:
        s = 1 / a; t = s; n = 0
        while True:
            n += 1; t *= x / (a + n); s += t
            if abs(t) < abs(s) * 1e-17: break
        return s * math.exp(-x + a * math.log(x) - math.lgamma(a))
    b = x + 1 - a; c = 1 / 1e-300; d = 1 / b; h = d; i = 0
    while True:
        i += 1; an = -i * (i - a); b += 2; d = an * d + b; d = 1 / d; c = b + an / c; de = d * c; h *= de
        if abs(de - 1) < 1e-17: break
    return 1 - math.exp(-x + a * math.log(x) - math.lgamma(a)) * h


def chi2_quantile(p, k):
    lo, hi = 0.0, 10.0 * k + 100
    for _ in range(200):
        mid = (lo + hi) / 2
        if chi2_cdf(mid, k) < p: lo = mid
        else: hi = mid
    return (lo + hi) / 2


TAIL = 0.0013498980316301    # 정규분포 3σ 바깥 한쪽 꼬리 확률 (양쪽 합 0.27%)


def line_fit(xs, ys, ws):
    """가중 직선 맞춤 y = a + b x. 정규방정식 2×2 를 그대로 푼다 (분수 계산과 같음)"""
    S = sum(ws); Sx = sum(w * x for w, x in zip(ws, xs)); Sxx = sum(w * x * x for w, x in zip(ws, xs))
    Sy = sum(w * y for w, y in zip(ws, ys)); Sxy = sum(w * x * y for w, x, y in zip(ws, xs, ys))
    dt = S * Sxx - Sx * Sx
    a = (Sxx * Sy - Sx * Sxy) / dt
    b = (S * Sxy - Sx * Sy) / dt
    J = sum(w * (y - a - b * x) ** 2 for w, x, y in zip(ws, xs, ys))
    P = [[Sxx / dt, -Sx / dt], [-Sx / dt, S / dt]]
    return a, b, J, P


def g(x, n=10):
    if abs(x) < D(10) ** -40: return "0"
    return format(float(x), ".%dg" % n)


def main():
    t0 = time.time()
    X0 = initial_state()
    guess = [X0[i] + (GUESS_DR + GUESS_DV)[i] for i in range(6)]

    # 표 1: 직선 맞춤
    LX, LY = [D(0), D(1), D(2)], [D(1), D(3), D(4)]
    fit1 = line_fit(LX, LY, [D(1), D(1), D(1)])
    fit2 = line_fit(LX, LY, [D(1), D(1), D(4)])

    # 표 3: J2 기울기
    G_j2 = gradient(GRAD_POINT, J2)
    G_2b = gradient(GRAD_POINT, D(0))
    a_pt = accel(GRAD_POINT, J2)
    # 손계산용: 적도점 (A_ORB, 0, 0)
    G_eq = gradient((A_ORB, D(0), D(0)), J2)
    G_eq2b = gradient((A_ORB, D(0), D(0)), D(0))

    # 표 4: 관측 편미분 (M3 CASE-1 의 ECEF 위치, t = 13150 s)
    rE = (D("-2834.82594192428980"), D("4746.33524752508406"), D("3921.63171377320338"))
    # M3 표 3 값을 그대로 쓰지 않고 다시 계산 (17자리 반올림을 피함)
    nn = (MU / A_ORB ** 3).sqrt(); uarg = nn * 13150
    rp = (A_ORB * cos(uarg), A_ORB * sin(uarg), D(0))
    x, y, z = rp
    ci, si = cos(INC), sin(INC); y, z = ci * y - si * z, si * y + ci * z
    cO, sO = cos(RAAN), sin(RAAN); rI = (cO * x - sO * y, sO * x + cO * y, z)
    th = WE * 13150; cth, sth = cos(th), sin(th)
    e, n, u, rE = enu_of(rI, cth, sth)
    H_enu = partials_enu(e, n, u)
    H_in, H_ecef = partials_inertial(e, n, u, cth, sth)

    # 표 5~7: 참값 궤적 (J2) 과 2체
    s_end, epochs, margin = run_truth(J2, True)
    t1 = time.time()
    s_end2, _, _ = run_truth(D(0), False)
    t2 = time.time()
    Phi = [s_end[6 + i * 6:6 + i * 6 + 6] for i in range(6)]
    Phi2 = [s_end2[6 + i * 6:6 + i * 6 + 6] for i in range(6)]
    det1, det2 = det(Phi), det(Phi2)
    Nm = normal_matrix(epochs)
    P = cholesky_inverse(Nm)

    # 관측 통과 구간
    passes = []
    for ep in epochs:
        tk = ep[0] * int(STEP)
        if passes and tk - passes[-1][1] == int(STEP): passes[-1][1] = tk; passes[-1][2] += 1
        else: passes.append([tk, tk, 1])

    m = 3 * len(epochs); dof = m - 6
    Jlo, Jhi = chi2_quantile(TAIL, dof), chi2_quantile(1 - TAIL, dof)
    Nmc = 100
    NEESlo, NEEShi = chi2_quantile(TAIL, 6 * Nmc) / Nmc, chi2_quantile(1 - TAIL, 6 * Nmc) / Nmc

    out = []; O = out.append
    O("## 표 1. 직선 맞춤 (M4-01), 점 (0,1), (1,3), (2,4)")
    O("| 경우 | a | b | J | P₁₁ | P₁₂ | P₂₂ |"); O("|---|---|---|---|---|---|---|")
    for name, f in (("① 가중치 (1,1,1)", fit1), ("② 가중치 (1,1,4)", fit2)):
        a, b, J, Pf = f
        O(f"| {name} | {g(a, 17)} | {g(b, 17)} | {g(J, 17)} | {g(Pf[0][0], 17)} | {g(Pf[0][1], 17)} | {g(Pf[1][1], 17)} |")
    O("")
    O("## 표 2. 참값 초기 상태와 초기값")
    for i, nm in enumerate(("x", "y", "z", "vx", "vy", "vz")):
        O(f"| {nm} | {g(X0[i], 18)} | {g(guess[i], 18)} |")
    O("")
    O("## 표 3. 기울기 ∂a/∂r, 점 (3000, −4000, 5000) km [1/s²]")
    for name, G in (("2체+J2", G_j2), ("2체만", G_2b)):
        O(f"### {name}")
        for row in G: O("| " + " | ".join(g(v, 17) for v in row) + " |")
        O(f"trace = {g(G[0][0] + G[1][1] + G[2][2], 5)}")
    O("가속도 2체+J2: " + ", ".join(g(v, 17) for v in a_pt))
    O("적도점 (A_ORB,0,0) 2체+J2 대각: " + ", ".join(g(G_eq[i][i], 12) for i in range(3)))
    O("적도점 2체만 대각: " + ", ".join(g(G_eq2b[i][i], 12) for i in range(3)))
    O("적도점 J2 몫 대각: " + ", ".join(g(G_eq[i][i] - G_eq2b[i][i], 12) for i in range(3)))
    O("")
    O("## 표 4. 관측 편미분, M3 CASE-1 (t = 13150 s)")
    O("ENU: " + ", ".join(g(v, 17) for v in (e, n, u)))
    O("r ECEF: " + ", ".join(g(v, 17) for v in rE))
    for name, Hm in (("∂/∂(e,n,u)", H_enu), ("∂/∂r_ECEF", H_ecef), ("∂/∂r_관성", H_in)):
        O(f"### {name}")
        for row in Hm: O("| " + " | ".join(g(v, 17) for v in row) + " |")
    O("")
    O("## 표 5. 관측 시각")
    O(f"관측 시각 {len(epochs)}개, m = {m}, m − n = {dof}, 고각 문턱과의 최소 차이 {margin:.6f}°")
    for p_ in passes: O(f"| {p_[0]} | {p_[1]} | {p_[2]} |")
    O("")
    O("## 표 6. t = 86400 s 상태와 Φ (RK4 dt = 10 s, 2체+J2)")
    O("상태: " + ", ".join(g(v, 17) for v in s_end[0:6]))
    for row in Phi: O("| " + " | ".join(g(v, 17) for v in row) + " |")
    O(f"det Φ − 1 (2체+J2) = {g(det1 - 1, 6)}")
    O(f"det Φ − 1 (2체만)  = {g(det2 - 1, 6)}")
    O("")
    O("## 표 7. 참값에서의 공분산 P")
    O("√Pᵢᵢ: " + ", ".join(g(P[i][i].sqrt(), 10) for i in range(6)))
    O("상관계수:")
    for i in range(6): O("| " + " | ".join(f"{float(P[i][j] / (P[i][i] * P[j][j]).sqrt()):+.4f}" for j in range(6)) + " |")
    O("")
    O("## 표 8. 통계 경계")
    O(f"J: 정규 근사 [{dof - 3 * math.sqrt(2 * dof):.4f}, {dof + 3 * math.sqrt(2 * dof):.4f}], 카이제곱 정확 [{Jlo:.4f}, {Jhi:.4f}]")
    O(f"평균 NEES (N = {Nmc}): 정규 근사 [{6 - 3 * math.sqrt(12 / Nmc):.4f}, {6 + 3 * math.sqrt(12 / Nmc):.4f}], 카이제곱 정확 [{NEESlo:.4f}, {NEEShi:.4f}]")
    O(f"6성분 모두 3σ 안일 확률 (독립 가정) {(1 - 2 * TAIL) ** 6:.4f}")
    O(f"계산 시간: 참값 {t1 - t0:.1f} s, 2체 {t2 - t1:.1f} s")
    print("\n".join(out))

    if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
        def c17(v): return format(float(v), ".17e") if abs(v) >= D(10) ** -300 else "0.0"
        def arr(vals): return "{ " + ", ".join(c17(v) for v in vals) + " }"
        L = []; W = L.append
        W("// 자동 생성 파일 — 손으로 고치지 말 것.")
        W("// 생성: python docs/reference/m4_reference.py --cs <이 파일 경로>")
        W("// 근거: docs/m4-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
        W("public static class M4ReferenceData")
        W("{")
        W("    // 표 1. 직선 맞춤 (점 (0,1), (1,3), (2,4))")
        for tag, f in (("Fit1", fit1), ("Fit2", fit2)):
            a, b, J, Pf = f
            W(f"    public const double {tag}A = {c17(a)}, {tag}B = {c17(b)}, {tag}J = {c17(J)};")
            W(f"    public const double {tag}P11 = {c17(Pf[0][0])}, {tag}P12 = {c17(Pf[0][1])}, {tag}P22 = {c17(Pf[1][1])};")
        W("")
        W("    // 표 2. 참값 초기 상태 [km, km/s]")
        W(f"    public static readonly double[] TrueState = {arr(X0)};")
        W(f"    public static readonly double[] GuessState = {arr(guess)};")
        W("")
        W("    // 표 3. 기울기 ∂a/∂r 기준점과 값 (행 우선) [1/s²]")
        W(f"    public static readonly double[] GradPoint = {arr(GRAD_POINT)};")
        W(f"    public static readonly double[] GradJ2 = {arr([v for row in G_j2 for v in row])};")
        W(f"    public static readonly double[] GradTwoBody = {arr([v for row in G_2b for v in row])};")
        W(f"    public static readonly double[] AccelAtGradPoint = {arr(a_pt)};")
        W("")
        W("    // 표 4. 관측 편미분 (M3 CASE-1, t = 13150 s), 행 = ρ, Az, El")
        W(f"    public const double CaseTime = 1.31500000000000000e4;")
        W(f"    public static readonly double[] CaseInertialPosition = {arr(rI)};")
        W(f"    public static readonly double[] CaseEcefPosition = {arr(rE)};")
        W(f"    public static readonly double[] PartialEcef = {arr([v for row in H_ecef for v in row])};")
        W(f"    public static readonly double[] PartialInertial = {arr([v for row in H_in for v in row])};")
        W("")
        W("    // 표 5. 관측 시각")
        W(f"    public const int EpochCount = {len(epochs)};")
        W(f"    public const int MeasurementCount = {m};")
        W(f"    public static readonly int[] PassStart = {{ {', '.join(str(p_[0]) for p_ in passes)} }};")
        W(f"    public static readonly int[] PassEnd = {{ {', '.join(str(p_[1]) for p_ in passes)} }};")
        W("")
        W("    // 표 6. t = 86400 s 의 RK4 (dt = 10 s) 상태와 Φ (행 우선)")
        W(f"    public static readonly double[] FinalState = {arr(s_end[0:6])};")
        W(f"    public static readonly double[] FinalPhi = {arr(s_end[6:])};")
        W(f"    public const double DetPhiMinusOneJ2 = {c17(det1 - 1)};")
        W(f"    public const double DetPhiMinusOneTwoBody = {c17(det2 - 1)};")
        W("")
        W("    // 표 7. 참값에서의 공분산 P (행 우선) [km², km²/s, km²/s²]")
        W(f"    public static readonly double[] TruthCovariance = {arr([v for row in P for v in row])};")
        W("")
        W("    // 표 8. 통계 경계 (카이제곱 정확 분위수, 양쪽 0.27%)")
        W(f"    public const double CostLower = {Jlo:.6f}, CostUpper = {Jhi:.6f};")
        W(f"    public const int MonteCarloRuns = {Nmc};")
        W(f"    public const double NeesMeanLower = {NEESlo:.6f}, NeesMeanUpper = {NEEShi:.6f};")
        W("}")
        open(sys.argv[2], "w", encoding="utf-8-sig", newline="\r\n").write("\n".join(L) + "\n")


if __name__ == "__main__":
    main()
