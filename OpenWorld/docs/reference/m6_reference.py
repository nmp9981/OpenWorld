# M6 정답지 기준값 계산: Python 표준 decimal 45자리, 외부 라이브러리 없음
# 실행: python m6_reference.py            → 정답지 3장 표를 출력
#       python m6_reference.py --cs <경로> → C# 기준값 파일도 만든다
#
# 궤도·관측·RK4(항력 없는 6상태)·콜레스키는 m4_reference.py, 관측값·각도 감싸기는 m5_reference.py 를 가져다 쓴다.
# 지수 함수는 decimal 표준 Decimal.exp() 를 쓴다(현재 정밀도로 정확히 반올림).
# 통계 구간(카이제곱 분위수)만 float 로 계산한다.
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m4_reference as m4
import m5_reference as m5
from m4_reference import D

# ── M6 조건 (정답지 1장) ──
RHO0 = D("3.725e-12")      # 대기 밀도 [kg/m³] at h0 (Vallado 표 8-4, 400 km)
H0 = D(400)                # 기준 고도 [km]
HS = D("58.515")           # 척도 높이 [km]
B_TRUE = D("0.011")        # 참값 탄도계수 B = C_D A/m [m²/kg] (C_D 2.2, A/m 0.005)
SCALE = D("0.03")          # 위치·속도 사전 불확도 배율 (M5 와 같음)
B_FRAC = D("0.02")         # B 사전 불확도 = 2% (Q-61)
Q_SNC = D("2e-14")         # 공정 잡음 스펙트럼 밀도 [km²/s³] (Q-62)
OFFSET = (D(1), D(-1), D(1), D(1), D(-1), D(1), D(1))   # 결정적 시험 사전 오차 방향 (σ 단위)
NMC = 100
RDIAG = m5.RDIAG
STEP = m4.STEP
NSTEPS = int(m4.SPAN / m4.STEP)


def eye(n): return [[D(1) if i == j else D(0) for j in range(n)] for i in range(n)]
def mul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))] for i in range(len(A))]
def tr(A): return [list(r) for r in zip(*A)]
def sym(P): return [[(P[i][j] + P[j][i]) / 2 for j in range(len(P))] for i in range(len(P))]


# ── 항력 (정답지 식 (2.1)~(2.4)) ──
def density(h):
    return RHO0 * (-(h - H0) / HS).exp()


def drag(r, v, B, partials=True):
    """a_d = −½ ρ B |v_rel| v_rel × 1000 [km/s²], v_rel = v − ω×r. partials 면 ∂a/∂r, ∂a/∂v, ∂a/∂B 도"""
    rn = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt()
    rho = density(rn - m4.RE)
    rel = [v[0] + m4.WE * r[1], v[1] - m4.WE * r[0], v[2]]
    vr = (rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2]).sqrt()
    k = D(500) * rho * B
    a = [-k * vr * rel[i] for i in range(3)]
    if not partials: return a, rho, rel, vr
    M = [[(vr if i == j else D(0)) + rel[i] * rel[j] / vr for j in range(3)] for i in range(3)]
    Dv = [[-k * M[i][j] for j in range(3)] for i in range(3)]
    Wm = [[D(0), -m4.WE, D(0)], [m4.WE, D(0), D(0)], [D(0), D(0), D(0)]]
    MW = mul(M, Wm)
    Dr = [[(k / HS) * vr * rel[i] * r[j] / rn + k * MW[i][j] for j in range(3)] for i in range(3)]
    dB = [a[i] / B for i in range(3)]
    return a, Dr, Dv, dB


# ── 7상태 운동 방정식 (위치, 속도, B) 와 Φ 7×7 ──
def deriv7(s, with_phi):
    r, v, B = s[0:3], s[3:6], s[6]
    a = m4.accel(r, m4.J2)
    if not with_phi:
        ad = drag(r, v, B, False)[0]
        return v + [a[i] + ad[i] for i in range(3)] + [D(0)]
    ad, Dr, Dv, dB = drag(r, v, B)
    G = m4.gradient(r, m4.J2)
    out = v + [a[i] + ad[i] for i in range(3)] + [D(0)]
    phi = s[7:]
    row = lambda i: phi[7 * i:7 * i + 7]   # Φ 의 i 행 (가독성을 위해 람다)
    for i in range(3): out += row(i + 3)                                  # ṙ 행: Φ̇ = Φ 의 속도 행
    for i in range(3):                                                    # v̇ 행: (G + D_r) Φ_r + D_v Φ_v + ∂a/∂B Φ_B
        out += [sum((G[i][m] + Dr[i][m]) * phi[7 * m + j] for m in range(3))
                + sum(Dv[i][m] * phi[7 * (m + 3) + j] for m in range(3))
                + dB[i] * phi[42 + j] for j in range(7)]
    out += [D(0)] * 7                                                     # Ḃ = 0
    return out


def rk4_7(s, with_phi):
    n = len(s); h = STEP
    k1 = deriv7(s, with_phi)
    k2 = deriv7([s[i] + h / 2 * k1[i] for i in range(n)], with_phi)
    k3 = deriv7([s[i] + h / 2 * k2[i] for i in range(n)], with_phi)
    k4 = deriv7([s[i] + h * k3[i] for i in range(n)], with_phi)
    return [s[i] + h / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) for i in range(n)]


def flat_eye(n): return [D(1) if i == j else D(0) for i in range(n) for j in range(n)]


# ── 참값 (항력 있음) ──
def truth_drag():
    """참값 궤적을 적분해 관측 시각(고각 > 10°)과 잡음 0 관측값, t_f 상태를 만든다"""
    c1, s1 = m5.rotation_step(); c, sn = D(1), D(0)
    s = m4.initial_state() + [B_TRUE]
    Z, steps = {}, []
    for k in range(NSTEPS + 1):
        e, n, u, _ = m4.enu_of(s[0:3], c, sn)
        hz = (e * e + n * n).sqrt()
        if u > hz * m4.TAN_MASK:
            Z[k] = m5.observe(e, n, u); steps.append(k)
        if k < NSTEPS:
            s = rk4_7(s, False)
            c, sn = c * c1 - sn * s1, sn * c1 + c * s1
    return Z, steps, s[0:6]


def snc_q():
    """식 (2.6) 백색 가속도 잡음의 이산 Q (6×6)"""
    h = STEP; q = Q_SNC
    Q = [[D(0)] * 6 for _ in range(6)]
    for i in range(3):
        Q[i][i] = q * h ** 3 / 3; Q[i][i + 3] = Q[i + 3][i] = q * h ** 2 / 2; Q[i + 3][i + 3] = q * h
    return Q


def kalman_update(x, P, H, y):
    """조셉 형식 갱신 (상태 크기 n 일반). 대칭화, NIS"""
    n = len(x)
    PHt = mul(P, tr(H)); S = mul(H, PHt)
    for i in range(3): S[i][i] += RDIAG[i]
    Si = m4.cholesky_inverse(S); K = mul(PHt, Si)
    xn = [x[i] + sum(K[i][j] * y[j] for j in range(3)) for i in range(n)]
    KH = mul(K, H); IKH = [[(D(1) if i == j else D(0)) - KH[i][j] for j in range(n)] for i in range(n)]
    Pn = mul(mul(IKH, P), tr(IKH))
    KRKt = mul([[K[i][j] * RDIAG[j] for j in range(3)] for i in range(n)], tr(K))
    Pn = sym([[Pn[i][j] + KRKt[i][j] for j in range(n)] for i in range(n)])
    nis = sum(y[i] * sum(Si[i][j] * y[j] for j in range(3)) for i in range(3))
    return xn, Pn, S, K, nis


def run_ekf(xbar, P0, Z, mode):
    """mode '6': 항력 없음 Q = 0, 'snc': 항력 없음 + SNC, '7': 항력 + B 추정. 관측 시각이면 갱신 뒤 한 스텝 전파"""
    n = 7 if mode == "7" else 6
    c1, s1 = m5.rotation_step(); c, sn = D(1), D(0)
    x, P = list(xbar), [row[:] for row in P0]
    Q = snc_q() if mode == "snc" else None
    first, nis_list = None, []
    for k in range(NSTEPS + 1):
        if k in Z:
            e, nn, u, _ = m4.enu_of(x[0:3], c, sn)
            Hr, _ = m4.partials_inertial(e, nn, u, c, sn)
            H = [Hr[i] + [D(0)] * (n - 3) for i in range(3)]
            h = m5.observe(e, nn, u)
            y = [Z[k][i] - h[i] for i in range(3)]; y[1] = m5.wrap(y[1])
            xprior, Pprior = x, P
            x, P, S, K, nis = kalman_update(x, P, H, y)
            nis_list.append(nis)
            if first is None:
                first = dict(k=k, xprior=xprior, Pprior=Pprior, y=y, S=S, K=K, x=x, P=P, nis=nis)
        if k < NSTEPS:
            if n == 7:
                s = rk4_7(list(x) + flat_eye(7), True)
                x = s[0:7]; Phi = [s[7 + 7 * i:14 + 7 * i] for i in range(7)]
            else:
                s = m4.rk4(list(x) + m4.identity6(), STEP, m4.J2)
                x = s[0:6]; Phi = [s[6 + 6 * i:12 + 6 * i] for i in range(6)]
            P = mul(mul(Phi, P), tr(Phi))
            if Q is not None: P = [[P[i][j] + Q[i][j] for j in range(6)] for i in range(6)]
            P = sym(P)
            c, sn = c * c1 - sn * s1, sn * c1 + c * s1
    return x, P, first, nis_list


def batch7(xbar, P0inv, Z):
    """사전정보 포함 배치 (7상태, 반복). 멈춤 |Δxᵢ| < 1e-5 √Pᵢᵢ"""
    x = list(xbar); hist = []
    for it in range(20):
        c1, s1 = m5.rotation_step(); c, sn = D(1), D(0)
        s = list(x) + flat_eye(7)
        N = [row[:] for row in P0inv]
        dxb = [xbar[i] - x[i] for i in range(7)]
        b = [sum(P0inv[i][j] * dxb[j] for j in range(7)) for i in range(7)]
        J = sum(dxb[i] * b[i] for i in range(7))
        w = [1 / r for r in RDIAG]
        for k in range(NSTEPS + 1):
            if k in Z:
                e, nn, u, _ = m4.enu_of(s[0:3], c, sn)
                Hp, _ = m4.partials_inertial(e, nn, u, c, sn)
                Hx = [[sum(Hp[i][m] * s[7 + 7 * m + j] for m in range(3)) for j in range(7)] for i in range(3)]
                h = m5.observe(e, nn, u)
                y = [Z[k][i] - h[i] for i in range(3)]; y[1] = m5.wrap(y[1])
                for i in range(3):
                    J += w[i] * y[i] * y[i]
                    for a in range(7):
                        b[a] += w[i] * Hx[i][a] * y[i]
                        for bb in range(7): N[a][bb] += w[i] * Hx[i][a] * Hx[i][bb]
            if k < NSTEPS:
                s = rk4_7(s, True)
                c, sn = c * c1 - sn * s1, sn * c1 + c * s1
        P = m4.cholesky_inverse(N)
        dx = [sum(P[i][j] * b[j] for j in range(7)) for i in range(7)]
        x = [x[i] + dx[i] for i in range(7)]
        ratio = max(abs(dx[i]) / P[i][i].sqrt() for i in range(7))
        hist.append((J, ratio))
        if ratio < D("1e-5"): break
    return x, P, hist


def g(x, n=10):
    if abs(x) < D(10) ** -40: return "0"
    return format(float(x), ".%dg" % n)


def main():
    t0 = time.time()
    X0 = m4.initial_state()
    sig6 = [SCALE] * 3 + [SCALE * D("1e-3")] * 3
    sig7 = sig6 + [B_FRAC * B_TRUE]
    xbar6 = [X0[i] + sig6[i] * OFFSET[i] for i in range(6)]
    xbar7 = [X0[i] + sig7[i] * OFFSET[i] for i in range(6)] + [B_TRUE + sig7[6] * OFFSET[6]]
    P06 = [[sig6[i] ** 2 if i == j else D(0) for j in range(6)] for i in range(6)]
    P07 = [[sig7[i] ** 2 if i == j else D(0) for j in range(7)] for i in range(7)]
    P07inv = [[1 / sig7[i] ** 2 if i == j else D(0) for j in range(7)] for i in range(7)]

    # 손계산 대조값: 초기 상태의 항력
    a0, rho0, rel0, vr0 = drag(X0[0:3], X0[3:6], B_TRUE, False)
    a0n = (sum(v * v for v in a0)).sqrt()
    _, Dr0, Dv0, dB0 = drag(X0[0:3], X0[3:6], B_TRUE)
    adot_est = -RHO0 * B_TRUE * 1000 * (m4.MU * m4.A_ORB).sqrt()           # km/s (자전 무시)

    Z, steps, XF = truth_drag()
    t1 = time.time()
    # 항력 없는 참값 t_f (M4 표 6) 와의 차이
    s_nd = m4.initial_state() + m4.identity6()
    for k in range(NSTEPS): s_nd = m4.rk4(s_nd, STEP, m4.J2)
    dpos = [XF[i] - s_nd[i] for i in range(3)]
    vnd = (sum(s_nd[3 + i] ** 2 for i in range(3))).sqrt()
    along = sum(dpos[i] * s_nd[3 + i] for i in range(3)) / vnd
    rdiff = (sum(XF[i] ** 2 for i in range(3))).sqrt() - (sum(s_nd[i] ** 2 for i in range(3))).sqrt()
    t2 = time.time()

    x6, P6, f6, nis6 = run_ekf(xbar6, P06, Z, "6")
    xs, Ps, fs, niss = run_ekf(xbar6, P06, Z, "snc")
    x7, P7, f7, nis7 = run_ekf(xbar7, P07, Z, "7")
    t3 = time.time()
    xb, Pb, hist = batch7(xbar7, P07inv, Z)
    s = list(xb) + flat_eye(7)
    for k in range(NSTEPS): s = rk4_7(s, True)
    xb_tf = s[0:7]; PhiB = [s[7 + 7 * i:14 + 7 * i] for i in range(7)]
    Pb_tf = mul(mul(PhiB, Pb), tr(PhiB))
    t4 = time.time()

    m = 3 * len(Z)
    NISlo, NIShi = m4.chi2_quantile(m4.TAIL, m), m4.chi2_quantile(1 - m4.TAIL, m)
    N7lo, N7hi = m4.chi2_quantile(m4.TAIL, 7 * NMC) / NMC, m4.chi2_quantile(1 - m4.TAIL, 7 * NMC) / NMC
    N6hi = m4.chi2_quantile(1 - m4.TAIL, 6 * NMC) / NMC
    NMClo = m4.chi2_quantile(m4.TAIL, m * NMC) / (len(Z) * NMC)
    NMChi = m4.chi2_quantile(1 - m4.TAIL, m * NMC) / (len(Z) * NMC)

    names = ("x", "y", "z", "vx", "vy", "vz", "B")
    out = []; O = out.append
    O("## 손계산 대조값 (초기 상태, 참값 B)")
    O(f"ρ(400 km) = {g(rho0, 12)} kg/m³, v_rel = ({', '.join(g(v, 15) for v in rel0)}) km/s, |v_rel| = {g(vr0, 15)}")
    O(f"a_d = ({', '.join(g(v, 12) for v in a0)}) km/s², |a_d| = {g(a0n, 12)}")
    O("∂a/∂r: " + "; ".join(", ".join(g(v, 10) for v in row) for row in Dr0))
    O("∂a/∂v: " + "; ".join(", ".join(g(v, 10) for v in row) for row in Dv0))
    O("∂a/∂B: " + ", ".join(g(v, 12) for v in dB0))
    O(f"원궤도 감쇠율 어림 da/dt = −ρ B √(μa) = {g(adot_est, 10)} km/s = {g(adot_est * 86400, 6)} km/일 (자전 무시)")
    O("")
    O(f"## 참값 궤도 (항력 있음): 관측 시각 {len(Z)}개, 첫 스텝 {steps[0]}, 마지막 {steps[-1]}")
    O(f"M4 관측 스텝과 다른 것: {sorted(set(steps) ^ set(m5_steps()))}")
    O("t_f 상태: " + ", ".join(g(v, 17) for v in XF))
    O(f"항력 없는 참값과의 차이: 위치 {g(sum(v * v for v in dpos).sqrt(), 8)} km, 진행 방향 {g(along, 8)} km, 반지름 {g(rdiff, 8)} km")
    O("")
    O("## 결정적 실행 (잡음 0)")
    for label, xx, PP, nl in (("6상태 Q = 0", x6, P6, nis6), ("6상태 SNC", xs, Ps, niss), ("7상태", x7, P7, nis7)):
        n = len(xx); sd = [PP[i][i].sqrt() for i in range(n)]
        e = [xx[i] - (XF[i] if i < 6 else B_TRUE) for i in range(n)]
        O(f"[{label}] t_f x̂: " + ", ".join(g(v, 17) for v in xx))
        O(f"[{label}] √Pᵢᵢ: " + ", ".join(g(v, 10) for v in sd))
        O(f"[{label}] (x̂ − 참값)/√Pᵢᵢ: " + ", ".join(g(e[i] / sd[i], 5) for i in range(n)) + f" | NIS 합 {g(sum(nl), 8)}, 최대 {g(max(nl), 6)}")
    O(f"[7상태 첫 갱신 k = {f7['k']}] x̂⁺: " + ", ".join(g(v, 15) for v in f7['x']) + f" | NIS {g(f7['nis'], 10)}")
    O(f"[7상태 첫 갱신] √P⁺: " + ", ".join(g(f7['P'][i][i].sqrt(), 10) for i in range(7)))
    O("[배치7] 반복 (J, 비율): " + "; ".join(f"{g(a, 6)}, {g(b_, 3)}" for a, b_ in hist))
    O("[배치7] 수렴 x̂₀: " + ", ".join(g(v, 17) for v in xb))
    O("[배치7] √Pᵢᵢ: " + ", ".join(g(Pb[i][i].sqrt(), 10) for i in range(7)))
    sd7 = [P7[i][i].sqrt() for i in range(7)]
    O("(EKF7 − 배치7 전파)/√P_EKF at t_f: " + ", ".join(g((x7[i] - xb_tf[i]) / sd7[i], 4) for i in range(7)))
    O("P_EKF7 vs ΦP_bΦᵀ 최대 |차|/√(PᵢᵢPⱼⱼ): " + g(max(abs(P7[i][j] - Pb_tf[i][j]) / (sd7[i] * sd7[j]) for i in range(7) for j in range(7)), 4))
    O("")
    O("## 통계 경계")
    O(f"단일 실행 NIS 합 (자유도 {m}): [{NISlo:.4f}, {NIShi:.4f}]")
    O(f"평균 NEES 7상태 (N = {NMC}, 자유도 {7 * NMC}): [{N7lo:.4f}, {N7hi:.4f}], 6상태 상한 {N6hi:.4f}")
    O(f"평균 NIS (N = {NMC}, 자유도 {m * NMC}): [{NMClo:.6f}, {NMChi:.6f}]")
    O(f"계산 시간: 참값 {t1 - t0:.1f} s, 항력 없는 참값 {t2 - t1:.1f} s, EKF 3종 {t3 - t2:.1f} s, 배치7 {t4 - t3:.1f} s")
    print("\n".join(out))

    if len(sys.argv) >= 3 and sys.argv[1] == "--cs":
        def c17(v): return format(float(v), ".17e") if abs(v) >= D(10) ** -300 else "0.0"
        def arr(vals): return "{ " + ", ".join(c17(v) for v in vals) + " }"
        def flat(M): return [v for row in M for v in row]
        L = []; W = L.append
        W("// 자동 생성 파일 — 손으로 고치지 말 것.")
        W("// 생성: python docs/reference/m6_reference.py --cs <이 파일 경로>")
        W("// 근거: docs/m6-answer-key.md (Python decimal 45자리 계산, 17 유효숫자로 반올림)")
        W("public static class M6ReferenceData")
        W("{")
        W("    // 1장 조건")
        W(f"    public const double Rho0 = {c17(RHO0)}, H0 = {c17(H0)}, ScaleHeight = {c17(HS)}, BTrue = {c17(B_TRUE)};")
        W(f"    public const double ProcessNoise = {c17(Q_SNC)}, BPriorFraction = {c17(B_FRAC)};")
        W("")
        W("    // 손계산 대조: 초기 상태의 항력과 편미분 (행 우선)")
        W(f"    public static readonly double[] DragAccelAtStart = {arr(a0)};")
        W(f"    public static readonly double[] DragDrAtStart = {arr(flat(Dr0))};")
        W(f"    public static readonly double[] DragDvAtStart = {arr(flat(Dv0))};")
        W("")
        W("    // 참값 궤도 (항력 있음)")
        W(f"    public const int UpdateCount = {len(Z)};")
        W(f"    public static readonly double[] TrueFinalState = {arr(XF)};")
        W(f"    public const double AlongTrackShift = {c17(along)};")
        W("")
        W("    // 결정적 실행 (잡음 0): 사전 상태 = 참값 + σ ⊙ (1, −1, 1, 1, −1, 1, 1)")
        W(f"    public static readonly double[] PriorSigma = {arr(sig7)};")
        W(f"    public const double NoDragNisSum = {c17(sum(nis6))};")
        W(f"    public static readonly double[] NoDragFinalState = {arr(x6)};")
        W(f"    public static readonly double[] SncFinalState = {arr(xs)};")
        W(f"    public static readonly double[] SncFinalCov = {arr(flat(Ps))};")
        W(f"    public const double SncNisSum = {c17(sum(niss))};")
        W(f"    public const int FirstUpdateStep = {f7['k']};")
        W(f"    public static readonly double[] Ekf7FirstPosteriorState = {arr(f7['x'])};")
        W(f"    public static readonly double[] Ekf7FirstPosteriorCov = {arr(flat(f7['P']))};")
        W(f"    public static readonly double[] Ekf7FinalState = {arr(x7)};")
        W(f"    public static readonly double[] Ekf7FinalCov = {arr(flat(P7))};")
        W(f"    public const double Ekf7NisSum = {c17(sum(nis7))};")
        W(f"    public static readonly double[] Batch7Converged = {arr(xb)};")
        W(f"    public static readonly double[] Batch7ConvergedCov = {arr(flat(Pb))};")
        W(f"    public const int Batch7Iterations = {len(hist)};")
        W("")
        W("    // 통계 경계 (카이제곱 정확 분위수, 양쪽 0.27%)")
        W(f"    public const double NisSumLower = {NISlo:.6f}, NisSumUpper = {NIShi:.6f};")
        W(f"    public const int MonteCarloRuns = {NMC};")
        W(f"    public const double Nees7MeanLower = {N7lo:.6f}, Nees7MeanUpper = {N7hi:.6f}, Nees6MeanUpper = {N6hi:.6f};")
        W(f"    public const double NisMeanLower = {NMClo:.8f}, NisMeanUpper = {NMChi:.8f};")
        W("}")
        open(sys.argv[2], "w", encoding="utf-8-sig", newline="\r\n").write("\n".join(L) + "\n")


def m5_steps():
    """M4·M5 관측 스텝 (항력 없는 참값)"""
    _, epochs, _ = m4.run_truth(m4.J2, True)
    return [e[0] for e in epochs]


if __name__ == "__main__":
    main()
