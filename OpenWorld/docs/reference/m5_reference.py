# M5 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python m5_reference.py            → 정답지 3장 표(마크다운)를 출력
#       python m5_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# 궤도·관측·RK4·Φ·콜레스키는 m4_reference.py 를 그대로 가져다 쓴다(같은 디렉터리).
# 통계 구간(카이제곱 분위수)만 float 로 계산한다.
import os, sys, math, time
from fractions import Fraction as F
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m4_reference as m4
from m4_reference import D

# ── M5 조건 (정답지 1장) ──
SCALE = D("0.03")                                    # 초기 불확도 배율 (위치 km, 속도 km/s 의 1e-3 배)
OFFSET = (D(1), D(-1), D(1), D("1e-3"), D("-1e-3"), D("1e-3"))   # M4 초기값 오차 방향
NMC = 100                                            # 몬테카를로 횟수
SIG = (m4.SIG_RHO, m4.SIG_ANG, m4.SIG_ANG)
RDIAG = tuple(s * s for s in SIG)


def atan(x):
    """|x| 를 1/2 이하로 줄여(반각 두 번) 급수를 쓴다: atan x = 2 atan(x / (1 + √(1 + x²)))"""
    if abs(x) > 1: return (m4.PI / 2 if x > 0 else -m4.PI / 2) - atan(1 / x)
    y = x / (1 + (1 + x * x).sqrt())
    y = y / (1 + (1 + y * y).sqrt())
    return 4 * m4.atan_series(y)


def atan2(y, x):
    if x > 0: return atan(y / x)
    if x < 0: return atan(y / x) + (m4.PI if y >= 0 else -m4.PI)
    return m4.PI / 2 if y > 0 else -m4.PI / 2


def wrap(a):
    while a > m4.PI: a -= 2 * m4.PI
    while a <= -m4.PI: a += 2 * m4.PI
    return a


def observe(e, n, u):
    hz = (e * e + n * n).sqrt()
    return [(e * e + n * n + u * u).sqrt(), atan2(e, n), atan2(u, hz)]


# ── 작은 행렬 도구 (리스트의 리스트) ──
def mat(r, c): return [[D(0)] * c for _ in range(r)]
def mul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))] for i in range(len(A))]
def tr(A): return [list(r) for r in zip(*A)]
def sym(P): return [[(P[i][j] + P[j][i]) / 2 for j in range(len(P))] for i in range(len(P))]
def eye(n): return [[D(1) if i == j else D(0) for j in range(n)] for i in range(n)]


def kalman_update(x, P, H, y):
    """식 (2.4)~(2.7): S = HPHᵀ + R, K = PHᵀS⁻¹, x⁺ = x + Ky, P⁺ = (I−KH)P(I−KH)ᵀ + KRKᵀ (대칭화)"""
    PHt = mul(P, tr(H))
    S = mul(H, PHt)
    for i in range(3): S[i][i] += RDIAG[i]
    Si = m4.cholesky_inverse(S)
    K = mul(PHt, Si)
    xn = [x[i] + sum(K[i][j] * y[j] for j in range(3)) for i in range(6)]
    IKH = eye(6)
    KH = mul(K, H)
    for i in range(6):
        for j in range(6): IKH[i][j] -= KH[i][j]
    Pn = mul(mul(IKH, P), tr(IKH))
    KR = [[K[i][j] * RDIAG[j] for j in range(3)] for i in range(6)]
    KRKt = mul(KR, tr(K))
    Pn = sym([[Pn[i][j] + KRKt[i][j] for j in range(6)] for i in range(6)])
    nis = sum(y[i] * sum(Si[i][j] * y[j] for j in range(3)) for i in range(3))
    return xn, Pn, S, K, nis


def rotation_step():
    th1 = m4.WE * m4.STEP
    return m4.cos(th1), m4.sin(th1)


def truth_measurements():
    """참값 궤적의 관측 시각(고각 > 10°)과 잡음 0 관측값, 마지막 상태"""
    s_end, epochs, _ = m4.run_truth(m4.J2, True)
    Z = {}
    for (k, e, n, u, c, sn, phi) in epochs:
        Z[k] = observe(e, n, u)
    return Z, s_end[0:6]


def h_and_H(x, c, sn):
    e, n, u, _ = m4.enu_of(x[0:3], c, sn)
    Hr, _ = m4.partials_inertial(e, n, u, c, sn)
    H = [Hr[i] + [D(0)] * 3 for i in range(3)]
    return observe(e, n, u), H


def run_ekf(xbar, P0, Z):
    """EKF (정답지 2.2절). 관측 시각이면 갱신한 뒤 한 스텝 전파. 첫 갱신의 중간값을 기록한다."""
    c1, s1 = rotation_step()
    c, sn = D(1), D(0)
    x, P = list(xbar), [row[:] for row in P0]
    nsteps = int(m4.SPAN / m4.STEP)
    first, nis_list = None, []
    for k in range(nsteps + 1):
        if k in Z:
            h, H = h_and_H(x, c, sn)
            y = [Z[k][i] - h[i] for i in range(3)]
            y[1] = wrap(y[1])
            xprior, Pprior = x, P
            x, P, S, K, nis = kalman_update(x, P, H, y)
            nis_list.append(nis)
            if first is None:
                first = dict(k=k, xprior=xprior, Pprior=Pprior, h=h, z=Z[k], y=y, H=H, S=S, K=K, x=x, P=P, nis=nis)
        if k < nsteps:
            s = m4.rk4(list(x) + m4.identity6(), m4.STEP, m4.J2)
            x = s[0:6]
            Phi = [s[6 + i * 6:12 + i * 6] for i in range(6)]
            P = sym(mul(mul(Phi, P), tr(Phi)))
            c, sn = c * c1 - sn * s1, sn * c1 + c * s1
    return x, P, first, nis_list


def batch_iteration(x, xbar, P0inv, Z):
    """사전정보 포함 배치 한 번 (정답지 식 (2.10)). x 로 적분하며 N, b 를 쌓는다."""
    c1, s1 = rotation_step()
    c, sn = D(1), D(0)
    s = list(x) + m4.identity6()
    nsteps = int(m4.SPAN / m4.STEP)
    N = [row[:] for row in P0inv]
    dxb = [xbar[i] - x[i] for i in range(6)]
    b = [sum(P0inv[i][j] * dxb[j] for j in range(6)) for i in range(6)]
    J = sum(dxb[i] * b[i] for i in range(6))
    w = [1 / r for r in RDIAG]
    for k in range(nsteps + 1):
        if k in Z:
            h, Hp = h_and_H(s[0:6], c, sn)
            Hx = [[sum(Hp[i][m] * s[6 + m * 6 + j] for m in range(3)) for j in range(6)] for i in range(3)]
            y = [Z[k][i] - h[i] for i in range(3)]
            y[1] = wrap(y[1])
            for i in range(3):
                J += w[i] * y[i] * y[i]
                for a in range(6):
                    b[a] += w[i] * Hx[i][a] * y[i]
                    for bb in range(6): N[a][bb] += w[i] * Hx[i][a] * Hx[i][bb]
        if k < nsteps:
            s = m4.rk4(s, m4.STEP, m4.J2)
            c, sn = c * c1 - sn * s1, sn * c1 + c * s1
    P = m4.cholesky_inverse(N)
    dx = [sum(P[i][j] * b[j] for j in range(6)) for i in range(6)]
    Phi = [s[6 + i * 6:12 + i * 6] for i in range(6)]
    return dx, P, J, s[0:6], Phi


def linear_kf_example():
    """정답지 표 1: 1차원 등속, 관측 위치 (t, z) = (0, 1), (1, 3), (2, 4), σ = 1, x̄₀ = 0, P₀ = I (분수 정확 계산)"""
    x = [F(0), F(0)]; P = [[F(1), F(0)], [F(0), F(1)]]
    steps = []
    zs = [F(1), F(3), F(4)]
    for t, z in enumerate(zs):
        if t > 0:   # 전파 Δt = 1: x ← Φx, P ← ΦPΦᵀ, Φ = [[1, 1], [0, 1]]
            x = [x[0] + x[1], x[1]]
            P = [[P[0][0] + 2 * P[0][1] + P[1][1], P[0][1] + P[1][1]], [P[0][1] + P[1][1], P[1][1]]]
        y = z - x[0]
        S = P[0][0] + 1
        K = [P[0][0] / S, P[1][0] / S]
        xprior = list(x); Pprior = [r[:] for r in P]
        x = [x[0] + K[0] * y, x[1] + K[1] * y]
        P = [[P[0][0] - K[0] * S * K[0], P[0][1] - K[0] * S * K[1]],
             [P[1][0] - K[1] * S * K[0], P[1][1] - K[1] * S * K[1]]]
        steps.append(dict(t=t, xprior=xprior, Pprior=Pprior, y=y, S=S, K=K, x=list(x), P=[r[:] for r in P]))
    # 사전정보 포함 배치 (같은 문제): N = I + Σ HᵀH, H = [1, t]
    N = [[F(1) + 3, F(0) + 3], [F(0) + 3, F(1) + 5]]
    b = [F(1 + 3 + 4), F(0 * 1 + 1 * 3 + 2 * 4)]
    det = N[0][0] * N[1][1] - N[0][1] * N[1][0]
    Pb = [[N[1][1] / det, -N[0][1] / det], [-N[1][0] / det, N[0][0] / det]]
    xb = [Pb[0][0] * b[0] + Pb[0][1] * b[1], Pb[1][0] * b[0] + Pb[1][1] * b[1]]
    return steps, xb, Pb


def fr(q):
    """분수를 '7/6 = 1.1666…' 꼴로"""
    s = f"{q.numerator}" if q.denominator == 1 else f"{q.numerator}/{q.denominator}"
    return f"{s} = {float(q):.15g}" if q.denominator != 1 else s


def g(x, n=10):
    if abs(x) < D(10) ** -40: return "0"
    return format(float(x), ".%dg" % n)


def main():
    t0 = time.time()
    X0 = m4.initial_state()
    xbar = [X0[i] + SCALE * OFFSET[i] for i in range(6)]
    P0 = mat(6, 6)
    for i in range(3): P0[i][i] = SCALE * SCALE
    for i in range(3, 6): P0[i][i] = (SCALE * D("1e-3")) ** 2
    P0inv = mat(6, 6)
    for i in range(6): P0inv[i][i] = 1 / P0[i][i]

    steps, xb_lin, Pb_lin = linear_kf_example()

    Z, XF = truth_measurements()
    t1 = time.time()
    xe, Pe, first, nis_list = run_ekf(xbar, P0, Z)
    t2 = time.time()
    # 사전정보 포함 배치: 1회 반복(LKF 등가 기준)과 수렴 해
    dx1, Pb1, J1, xr_end, Phi_ref = batch_iteration(xbar, xbar, P0inv, Z)
    x = [xbar[i] + dx1[i] for i in range(6)]
    hist = [(J1, max(abs(dx1[i]) / Pb1[i][i].sqrt() for i in range(6)))]
    it = 1
    Pb = Pb1
    while hist[-1][1] >= D("1e-5") and it < 20:
        dx, Pb, J, xend, PhiE = batch_iteration(x, xbar, P0inv, Z)
        x = [x[i] + dx[i] for i in range(6)]
        hist.append((J, max(abs(dx[i]) / Pb[i][i].sqrt() for i in range(6))))
        it += 1
    xb_conv, Pb_conv = x, Pb
    # 수렴 해를 t_f 로 전파 (Φ 도 함께)
    s = list(xb_conv) + m4.identity6()
    for k in range(int(m4.SPAN / m4.STEP)): s = m4.rk4(s, m4.STEP, m4.J2)
    xb_tf = s[0:6]
    PhiB = [s[6 + i * 6:12 + i * 6] for i in range(6)]
    Pb_tf = mul(mul(PhiB, Pb_conv), tr(PhiB))
    t3 = time.time()

    sdE = [Pe[i][i].sqrt() for i in range(6)]
    m = 3 * len(Z)
    NISlo, NIShi = m4.chi2_quantile(m4.TAIL, m), m4.chi2_quantile(1 - m4.TAIL, m)
    NEESlo, NEEShi = m4.chi2_quantile(m4.TAIL, 6 * NMC) / NMC, m4.chi2_quantile(1 - m4.TAIL, 6 * NMC) / NMC
    NMClo = m4.chi2_quantile(m4.TAIL, m * NMC) / (len(Z) * NMC)
    NMChi = m4.chi2_quantile(1 - m4.TAIL, m * NMC) / (len(Z) * NMC)

    out = []; O = out.append
    O("## 표 1. 선형 칼만 필터 손계산 (1차원 등속, P₀ = I, σ = 1)")
    for st in steps:
        O(f"t = {st['t']}: x⁻ = ({fr(st['xprior'][0])}, {fr(st['xprior'][1])}), "
          f"P⁻ = [[{fr(st['Pprior'][0][0])}, {fr(st['Pprior'][0][1])}], [·, {fr(st['Pprior'][1][1])}]], "
          f"y = {fr(st['y'])}, S = {fr(st['S'])}, K = ({fr(st['K'][0])}, {fr(st['K'][1])}), "
          f"x⁺ = ({fr(st['x'][0])}, {fr(st['x'][1])}), P⁺ = [[{fr(st['P'][0][0])}, {fr(st['P'][0][1])}], [·, {fr(st['P'][1][1])}]]")
    O(f"배치(사전정보 포함) x̂₀ = ({fr(xb_lin[0])}, {fr(xb_lin[1])}), P₀ = [[{fr(Pb_lin[0][0])}, {fr(Pb_lin[0][1])}], [·, {fr(Pb_lin[1][1])}]]")
    O("")
    O("## 표 2. 사전 상태 x̄₀ 와 P₀")
    for i, nm in enumerate(("x", "y", "z", "vx", "vy", "vz")):
        O(f"| {nm} | {g(X0[i], 18)} | {g(xbar[i], 18)} | {g(P0[i][i].sqrt(), 6)} |")
    O("")
    f_ = first
    O(f"## 표 3. 첫 갱신 (k = {f_['k']}, t = {f_['k'] * 10} s, 잡음 0)")
    O("x⁻: " + ", ".join(g(v, 15) for v in f_['xprior']))
    O("√P⁻ᵢᵢ: " + ", ".join(g(f_['Pprior'][i][i].sqrt(), 10) for i in range(6)))
    O("z: " + ", ".join(g(v, 15) for v in f_['z']))
    O("h(x⁻): " + ", ".join(g(v, 15) for v in f_['h']))
    O("y: " + ", ".join(g(v, 10) for v in f_['y']))
    O("S 대각: " + ", ".join(g(f_['S'][i][i], 10) for i in range(3)) + " | √S: " + ", ".join(g(f_['S'][i][i].sqrt(), 10) for i in range(3)))
    O("K (6×3):")
    for row in f_['K']: O("| " + " | ".join(g(v, 10) for v in row) + " |")
    O("x⁺: " + ", ".join(g(v, 15) for v in f_['x']))
    O("√P⁺ᵢᵢ: " + ", ".join(g(f_['P'][i][i].sqrt(), 10) for i in range(6)))
    O(f"NIS: {g(f_['nis'], 10)}")
    O("")
    O("## 표 4. 잡음 0 EKF, t = 86400 s")
    O("참값: " + ", ".join(g(v, 17) for v in XF))
    O("EKF x̂: " + ", ".join(g(v, 17) for v in xe))
    O("x̂ − 참값: " + ", ".join(g(xe[i] - XF[i], 6) for i in range(6)))
    O("√Pᵢᵢ: " + ", ".join(g(v, 10) for v in sdE))
    O("(x̂ − 참값)/√Pᵢᵢ: " + ", ".join(g((xe[i] - XF[i]) / sdE[i], 4) for i in range(6)))
    O(f"NIS 합 {g(sum(nis_list), 6)} (갱신 {len(nis_list)}회)")
    O("")
    O("## 표 5. 사전정보 포함 배치 (잡음 0)")
    O("1회 반복 Δx (t₀): " + ", ".join(g(v, 15) for v in dx1))
    O("1회 반복 √P (t₀): " + ", ".join(g(Pb1[i][i].sqrt(), 10) for i in range(6)))
    O("반복 기록 (J, max|Δx|/√P): " + "; ".join(f"{g(a, 6)}, {g(b_, 3)}" for a, b_ in hist))
    O("수렴 x̂₀: " + ", ".join(g(v, 17) for v in xb_conv))
    O("수렴 x̂₀ − 참값: " + ", ".join(g(xb_conv[i] - X0[i], 6) for i in range(6)))
    O("수렴 해 t_f 전파: " + ", ".join(g(v, 17) for v in xb_tf))
    O("(EKF − 배치)/√P_EKF at t_f: " + ", ".join(g((xe[i] - xb_tf[i]) / sdE[i], 4) for i in range(6)))
    O("P_EKF vs ΦP_bΦᵀ 최대 |차|/√(PᵢᵢPⱼⱼ): " + g(max(abs(Pe[i][j] - Pb_tf[i][j]) / (sdE[i] * sdE[j]) for i in range(6) for j in range(6)), 4))
    O("")
    O("## 표 6. 통계 경계")
    O(f"단일 실행 NIS 합 (자유도 {m}): [{NISlo:.4f}, {NIShi:.4f}], 평균으로는 [{NISlo / len(Z):.6f}, {NIShi / len(Z):.6f}]")
    O(f"평균 NEES (N = {NMC}, 자유도 {6 * NMC}): [{NEESlo:.4f}, {NEEShi:.4f}]")
    O(f"평균 NIS (N = {NMC}, 갱신 {len(Z) * NMC}회, 자유도 {m * NMC}): [{NMClo:.6f}, {NMChi:.6f}]")
    O(f"계산 시간: 참값 {t1 - t0:.1f} s, EKF {t2 - t1:.1f} s, 배치 {t3 - t2:.1f} s")
    print("\n".join(out))

    if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
        def c17(v): return format(float(v), ".17e") if abs(v) >= D(10) ** -300 else "0.0"
        def arr(vals): return "{ " + ", ".join(c17(v) for v in vals) + " }"
        def flat(M): return [v for row in M for v in row]
        L = []; W = L.append
        W("// 자동 생성 파일 — 손으로 고치지 말 것.")
        W("// 생성: python docs/reference/m5_reference.py --cs <이 파일 경로>")
        W("// 근거: docs/m5-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
        W("public static class M5ReferenceData")
        W("{")
        W("    // 표 1. 선형 칼만 필터 손계산 (t = 2 의 x⁺, P⁺) 과 사전정보 포함 배치 (t = 0)")
        last = steps[-1]
        W(f"    public static readonly double[] LinearFinalState = {{ {float(last['x'][0])!r}, {float(last['x'][1])!r} }};")
        W(f"    public static readonly double[] LinearFinalCov = {{ {float(last['P'][0][0])!r}, {float(last['P'][0][1])!r}, {float(last['P'][1][1])!r} }};")
        W(f"    public static readonly double[] LinearBatchState = {{ {float(xb_lin[0])!r}, {float(xb_lin[1])!r} }};")
        W(f"    public static readonly double[] LinearBatchCov = {{ {float(Pb_lin[0][0])!r}, {float(Pb_lin[0][1])!r}, {float(Pb_lin[1][1])!r} }};")
        W("")
        W("    // 표 2. 사전 상태와 P₀ 대각 [km, km/s]")
        W(f"    public static readonly double[] PriorState = {arr(xbar)};")
        W(f"    public static readonly double[] PriorSigma = {arr([P0[i][i].sqrt() for i in range(6)])};")
        W(f"    public const double OffsetScale = {c17(SCALE)};")
        W("")
        W("    // 표 3. 첫 갱신 (잡음 0)")
        W(f"    public const int FirstUpdateStep = {f_['k']};")
        W(f"    public static readonly double[] FirstPriorState = {arr(f_['xprior'])};")
        W(f"    public static readonly double[] FirstPriorCov = {arr(flat(f_['Pprior']))};")
        W(f"    public static readonly double[] FirstInnovation = {arr(f_['y'])};")
        W(f"    public static readonly double[] FirstInnovationCov = {arr(flat(f_['S']))};")
        W(f"    public static readonly double[] FirstGain = {arr(flat(f_['K']))};")
        W(f"    public static readonly double[] FirstPosteriorState = {arr(f_['x'])};")
        W(f"    public static readonly double[] FirstPosteriorCov = {arr(flat(f_['P']))};")
        W(f"    public const double FirstNis = {c17(f_['nis'])};")
        W("")
        W("    // 표 4. 잡음 0 EKF, t = 86400 s")
        W(f"    public static readonly double[] TrueFinalState = {arr(XF)};")
        W(f"    public static readonly double[] EkfFinalState = {arr(xe)};")
        W(f"    public static readonly double[] EkfFinalCov = {arr(flat(Pe))};")
        W("")
        W("    // 표 5. 사전정보 포함 배치 (잡음 0): 1회 반복과 수렴 해")
        W(f"    public static readonly double[] BatchFirstStep = {arr(dx1)};")
        W(f"    public static readonly double[] BatchFirstCov = {arr(flat(Pb1))};")
        W(f"    public static readonly double[] BatchConverged = {arr(xb_conv)};")
        W(f"    public static readonly double[] BatchConvergedCov = {arr(flat(Pb_conv))};")
        W(f"    public const int BatchIterations = {len(hist)};")
        W("")
        W("    // 표 6. 통계 경계 (카이제곱 정확 분위수, 양쪽 0.27%)")
        W(f"    public const int UpdateCount = {len(Z)};")
        W(f"    public const double NisSumLower = {NISlo:.6f}, NisSumUpper = {NIShi:.6f};")
        W(f"    public const int MonteCarloRuns = {NMC};")
        W(f"    public const double NeesMeanLower = {NEESlo:.6f}, NeesMeanUpper = {NEEShi:.6f};")
        W(f"    public const double NisMeanLower = {NMClo:.8f}, NisMeanUpper = {NMChi:.8f};")
        W("}")
        open(sys.argv[2], "w", encoding="utf-8-sig", newline="\r\n").write("\n".join(L) + "\n")


if __name__ == "__main__":
    main()
