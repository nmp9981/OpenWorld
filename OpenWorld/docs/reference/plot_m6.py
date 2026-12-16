# M6 채점 그림 (계획서 5.4절): 테스트가 남긴 M6_<시각>_series.csv 를 읽어 PNG 를 만들고 보고서용 통계를 출력한다.
# 실행: python plot_m6.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M6_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M6_<시각>_fig1~4.png
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # 창 없이 파일로만 그림
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]   # 한글은 맑은 고딕, 그리스 문자는 DejaVu Sans
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.normpath(os.path.join(HERE, "..", "results"))

# 정답지 표 5 (카이제곱 정확 분위수)
NIS_MEAN_LOWER, NIS_MEAN_UPPER = 2.936444, 3.064364
NIS_SUM_LOWER, NIS_SUM_UPPER = 316.8784, 485.7810
NEES7_LOWER, NEES7_UPPER = 5.930637, 8.175989
NEES6_UPPER = 7.092733
NIS3_9973 = 14.156         # 자유도 3 카이제곱 99.73% 분위수
NEES6_9973 = 20.062
NEES7_9973 = 21.846
B_TRUE = 0.011
B_PRIOR = 0.011 * 1.02     # 결정적 시험의 사전 B (+1σ)


def exp_label(value, _pos):
    # 로그 축 눈금을 "1e-1" 같은 일반 문자로 쓴다 (맑은 고딕에 U+2212 가 없음)
    if value <= 0: return ""
    exponent = math.log10(value)
    if abs(exponent - round(exponent)) > 1e-9: return ""
    return "1e%d" % round(exponent)


def load(path):
    data = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = (row["series"], row["case"])
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def chi2_pdf(x, k):
    return x ** (k / 2 - 1) * math.exp(-x / 2) / (2 ** (k / 2) * math.gamma(k / 2))


def chi2_cdf(x, k):
    # 정규화 하위 불완전 감마 P(k/2, x/2) 를 급수로: z^a e^(−z) Σ zⁿ / Γ(a + n + 1)
    a, z = k / 2, x / 2
    if z <= 0: return 0.0
    term = 1.0 / math.gamma(a + 1)
    total = term
    for n in range(1, 400):
        term *= z / (a + n)
        total += term
        if term < 1e-17 * total: break
    return z ** a * math.exp(-z) * total


def ks_statistic(values, cdf):
    """콜모고로프-스미르노프 D = max |경험 분포 − 이론 분포|"""
    xs = sorted(values)
    n = len(xs)
    d = 0.0
    for i, x in enumerate(xs):
        f = cdf(x)
        d = max(d, abs((i + 1) / n - f), abs(f - i / n))
    return d


def pass_groups(times, gap=10.0):
    groups, start = [], 0
    for i in range(1, len(times) + 1):
        if i == len(times) or times[i] - times[i - 1] > gap + 1e-9:
            groups.append((start, i - 1)); start = i
    return groups


def fig_nis(data, stamp, out):
    fig, ax = plt.subplots(figsize=(12, 4.8))
    cases = (("F0 잡음0", "F0 (항력 없음, Q = 0), 잡음 0", "tab:red"),
             ("F1 k0", "F1 (항력 없음, SNC), k = 0", "tab:blue"),
             ("F2 k0", "F2 (항력 7상태), k = 0", "tab:green"))
    ts = None
    for case, label, color in cases:
        ts, nis = data[("M6 nis", case)]
        ax.plot(range(len(nis)), nis, ".-", ms=3, lw=0.6, color=color, label=f"{label}: 합 {sum(nis):.1f}")
    for g, (a, _) in enumerate(pass_groups(ts)):
        if g > 0: ax.axvline(a - 0.5, color="gray", lw=0.6)
    ax.axhline(3, color="gray", ls=":", lw=1, label="기대 3")
    ax.axhline(NIS3_9973, color="black", ls="--", lw=0.8, label=f"χ²(3) 99.73% 분위수 {NIS3_9973}")
    ax.set_yscale("log"); ax.set_ylim(1e-3, 3e4)
    ax.yaxis.set_major_formatter(FuncFormatter(exp_label))
    ax.set_xlabel("갱신 번호 (세로선 = 통과 경계)"); ax.set_ylabel("NIS (로그 축)")
    ax.set_title("M6-03·05·08 갱신별 NIS: 항력을 모르는 F0 만 통과 2부터 크게 벗어난다")
    ax.grid(True, alpha=0.3, which="both"); ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    path = os.path.join(out, f"M6_{stamp}_fig1_nis.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_nees(data, stamp, out):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.8))
    for case, color in (("F0", "tab:red"), ("F1", "tab:blue"), ("F2", "tab:green")):
        ks, nees = data[("M6 mc nees", case)]
        mean = sum(nees) / len(nees)
        ax1.plot(ks, nees, ".", ms=4, color=color, label=f"{case}: 평균 {mean:.4g}")
    ax1.axhspan(NEES7_LOWER, NEES7_UPPER, color="green", alpha=0.12, label="F2 평균 판정 구간 [5.93, 8.18]")
    ax1.axhline(NEES6_UPPER, color="tab:blue", ls="--", lw=0.8, label=f"F1 평균 상한 {NEES6_UPPER:.3f}")
    ax1.set_yscale("log"); ax1.set_ylim(1e-2, 1e9)
    ax1.yaxis.set_major_formatter(FuncFormatter(exp_label))
    ax1.set_xlabel("실행 번호 k (시드 20261217 + k)"); ax1.set_ylabel("t_f 의 NEES (로그 축)")
    ax1.set_title("몬테카를로 100회, 세 필터 같은 자료"); ax1.grid(True, alpha=0.3, which="both"); ax1.legend(fontsize=8, loc="center right")

    _, nees = data[("M6 mc nees", "F2")]
    ax2.hist(nees, bins=[i * 1.0 for i in range(0, 26)], density=True, alpha=0.5, color="tab:green", label="F2 NEES 100개")
    xs = [i * 0.1 for i in range(1, 251)]
    ax2.plot(xs, [chi2_pdf(x, 7) for x in xs], "r-", lw=1.5, label="χ²(7) 밀도")
    _, f1 = data[("M6 mc nees", "F1")]
    ax2.hist(f1, bins=[i * 1.0 for i in range(0, 26)], density=True, alpha=0.35, color="tab:blue", label="F1 NEES 100개")
    ax2.plot(xs, [chi2_pdf(x, 6) for x in xs], "b:", lw=1.2, label="χ²(6) 밀도 (F1 이 일관하다면)")
    ax2.set_xlabel("NEES"); ax2.set_ylabel("밀도")
    ax2.set_title("F2 는 χ²(7) 를 따르고, F1 은 왼쪽으로 몰린다 (공분산 과대)"); ax2.grid(True, alpha=0.3); ax2.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(out, f"M6_{stamp}_fig2_nees.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_tuning(data, stamp, out):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.6))
    qs, nis = data[("M6 o2 nis_mean", "q")]
    _, nees = data[("M6 o2 nees_mean", "q")]
    ax1.plot(qs, nis, "o-", color="tab:blue", label="평균 NIS (기대 3)")
    ax1.axhspan(NIS_MEAN_LOWER, NIS_MEAN_UPPER, color="tab:blue", alpha=0.12, label="NIS 평균 판정 구간")
    ax1.set_xscale("log"); ax1.set_xlabel("q [km²/s³] (로그 축)")
    ax1.set_xticks(qs); ax1.set_xticklabels([f"{q:.0e}" for q in qs]); ax1.xaxis.set_minor_formatter(FuncFormatter(lambda v, p: ""))  # 기본 눈금 글자가 U+2212 를 써서 직접 정한다; ax1.set_ylabel("평균 NIS", color="tab:blue")
    ax1.set_ylim(2.85, 3.15)
    ax1b = ax1.twinx()
    ax1b.plot(qs, nees, "s--", color="tab:orange", label="평균 NEES (기대 6)")
    ax1b.axhline(6, color="tab:orange", ls=":", lw=1)
    ax1b.set_ylabel("평균 NEES", color="tab:orange"); ax1b.set_ylim(0, 7)
    ax1.axvline(2e-14, color="gray", lw=0.8)
    ax1.text(2e-14, 3.13, " 판정 q = 2e-14", fontsize=8, va="top")
    lines = ax1.get_legend_handles_labels(); lines2 = ax1b.get_legend_handles_labels()
    ax1.legend(lines[0] + lines2[0], lines[1] + lines2[1], fontsize=8, loc="lower left")
    ax1.set_title("관찰 O-2: q 를 키우면 NIS 는 3 근처, NEES 는 6 아래로")
    ax1.grid(True, alpha=0.3, which="both")

    fr, means = data[("M6 o1 nees_mean", "fraction")]
    order = sorted(range(len(fr)), key=lambda i: fr[i])   # 2% 점이 맨 뒤에 기록돼 있어 정렬한다
    fr = [fr[i] * 100 for i in order]; means = [means[i] for i in order]
    ax2.plot(fr, means, "o-", color="tab:green")
    for x, y in zip(fr, means):
        ax2.text(x, y * 1.4, f"{y:.3g}", ha="center", fontsize=8)
    ax2.axhspan(NEES7_LOWER, NEES7_UPPER, color="green", alpha=0.12, label="평균 NEES 판정 구간 (2% 조건)")
    ax2.set_xscale("log"); ax2.set_yscale("log"); ax2.set_ylim(1, 1e5)
    ax2.yaxis.set_major_formatter(FuncFormatter(exp_label))
    ax2.set_xticks(fr); ax2.set_xticklabels([f"{x:g}%" for x in fr])
    ax2.xaxis.set_minor_formatter(FuncFormatter(lambda v, p: ""))   # 로그 축 보조 눈금 글자 지움 (U+2212 경고 방지)
    ax1.yaxis.set_minor_formatter(FuncFormatter(lambda v, p: ""))
    ax2.set_xlabel("B 사전 σ (B 의 %)"); ax2.set_ylabel("F2 평균 NEES (로그 축)")
    ax2.set_title("관찰 O-1: B 사전 불확도가 크면 F2 가 과신한다 (NIS 는 정상)")
    ax2.grid(True, alpha=0.3, which="both"); ax2.legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    path = os.path.join(out, f"M6_{stamp}_fig3_tuning.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_b(data, stamp, out):
    ts, bs = data[("M6 o5 b", "잡음0")]
    _, sb = data[("M6 o5 sigma_b", "잡음0")]
    groups = pass_groups(ts)
    fig, ax = plt.subplots(figsize=(12, 4.5))
    idx = list(range(len(bs)))
    ax.fill_between(idx, [b - 3 * s for b, s in zip(bs, sb)], [b + 3 * s for b, s in zip(bs, sb)], color="tab:green", alpha=0.15, label="B̂ ± 3σ_B")
    ax.plot(idx, bs, ".-", ms=3, lw=0.8, color="tab:green", label="갱신 직후 B̂")
    ax.axhline(B_TRUE, color="black", ls="--", lw=1, label=f"참값 {B_TRUE}")
    ax.axhline(B_PRIOR, color="gray", ls=":", lw=1, label=f"사전값 {B_PRIOR:.5f} (+1σ)")
    for g, (a, b) in enumerate(groups):
        if g > 0: ax.axvline(a - 0.5, color="gray", lw=0.6)
        ax.text((a + b) / 2, 0.0118, f"통과 {g + 1}\n{ts[a] / 3600:.1f}~{ts[b] / 3600:.1f} h\nσ_B 끝 {sb[b] / B_TRUE * 100:.2f}%", ha="center", fontsize=8)
    ax.set_ylim(0.0100, 0.0122)
    ax.set_xlabel("갱신 번호 (세로선 = 통과 경계)"); ax.set_ylabel("B [m²/kg]")
    ax.set_title("관찰 O-5: 잡음 0 F2 의 탄도계수 추정 과정")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8, loc="lower left")
    fig.tight_layout()
    path = os.path.join(out, f"M6_{stamp}_fig4_b_estimate.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def stats(data):
    for case, dof in (("F0", 6), ("F1", 6), ("F2", 7)):
        _, nees = data[("M6 mc nees", case)]
        _, sums = data[("M6 mc nis_sum", case)]
        n = len(nees)
        m = sum(nees) / n
        var = sum((v - m) ** 2 for v in nees) / (n - 1)
        srt = sorted(nees)
        ms = sum(sums) / n
        vs = sum((v - ms) ** 2 for v in sums) / (n - 1)
        single = NEES7_9973 if dof == 7 else NEES6_9973
        print(f"[{case}] NEES 평균 {m:.5g}, 표본 분산 {var:.4g} (기대 {2 * dof}), 중앙값 {(srt[49] + srt[50]) / 2:.4g}, "
              f"최소 {srt[0]:.4g}, 최대 {srt[-1]:.4g} (k = {nees.index(srt[-1])}), {single} 초과 {sum(1 for v in nees if v > single)}회, "
              f"KS D (χ²({dof})) {ks_statistic(nees, lambda x: chi2_cdf(x, dof)):.4f} (5% 임계 0.136)")
        print(f"[{case}] 실행별 NIS 합 평균 {ms:.4g} (기대 396), 표본 분산 {vs:.4g} (기대 792), "
              f"구간 [316.88, 485.78] 밖 {sum(1 for v in sums if v < NIS_SUM_LOWER or v > NIS_SUM_UPPER)}회")
        if case == "F2":
            se = math.sqrt(2 * dof / n)
            print(f"[{case}] (평균 − 7)/표준오차 = {(m - dof) / se:.3f}, 최댓값 뺀 평균 {(sum(nees) - srt[-1]) / (n - 1):.4f}")
    for case in ("F0 잡음0", "F1 k0", "F2 k0"):
        ts, nis = data[("M6 nis", case)]
        parts = []
        for a, b in pass_groups(ts):
            parts.append(f"{sum(nis[a:b + 1]) / (b - a + 1):.4g}")
        print(f"[{case} NIS] 합 {sum(nis):.4f}, 최대 {max(nis):.4g} (t = {ts[nis.index(max(nis))]:.0f} s), {NIS3_9973} 초과 {sum(1 for v in nis if v > NIS3_9973)}개, 통과별 평균 {', '.join(parts)}")
    ts, bs = data[("M6 o5 b", "잡음0")]
    _, sb = data[("M6 o5 sigma_b", "잡음0")]
    for a, b in pass_groups(ts):
        print(f"[O-5] 통과 {ts[a]:.0f}~{ts[b]:.0f} s: 처음 B {bs[a]:.8f} σ {sb[a]:.3e}, 끝 B {bs[b]:.8f} σ {sb[b]:.3e}, (끝 B − 참값)/σ {(bs[b] - B_TRUE) / sb[b]:.3f}")


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M6_*_series.csv")))
        if not found: sys.exit("M6_*_series.csv 가 없음. M6 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M6_"):-len("_series.csv")]
    out = os.path.join(RESULTS, "figures")
    os.makedirs(out, exist_ok=True)
    data = load(src)
    for make in (fig_nis, fig_nees, fig_tuning, fig_b):
        print(make(data, stamp, out))
    stats(data)


if __name__ == "__main__":
    main()
